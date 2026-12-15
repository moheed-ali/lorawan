/*
 * SPDX-License-Identifier: GPL-2.0-only
 */

/*
 * Battery lifetime experiment: does network-side duty-cycle control keep end devices alive until
 * their scheduled battery replacement?
 *
 * Every end device runs the same periodic application. Three control modes are compared on the
 * same deployment (same --RngRun):
 *   - none:     no control, devices transmit at the base period until the battery is empty;
 *   - fixed:    all devices use one longer period chosen at deployment so that a worst-case
 *               (SF12) device lasts until the target lifetime;
 *   - adaptive: every device starts with a conservative MaxDutyCycle set at deployment
 *               (--initialMaxDutyCycle, by default derived so that an SF12 device lasts until
 *               the target). The network server's BatteryManagementComponent (target-lifetime
 *               controller) then polls each device's battery (DevStatusReq, every
 *               --statusInterval hours), measures its drain rate and tightens or relaxes its
 *               maximum duty cycle (DutyCycleReq) so that the battery lasts until the target.
 *               Because the limit is a fraction of airtime, the same default throttles far
 *               (SF12) devices but not near (SF7) ones.
 *
 * Spreading factors are assigned from the link budget (SetSpreadingFactorsUp), so energy per
 * packet differs between devices. One CSV row per end device is written to --outFile.
 */

#include "ns3/basic-energy-source-helper.h"
#include "ns3/core-module.h"
#include "ns3/lorawan-module.h"
#include "ns3/mobility-helper.h"
#include "ns3/point-to-point-helper.h"

#include <fstream>
#include <map>

using namespace ns3;
using namespace lorawan;

NS_LOG_COMPONENT_DEFINE("BatteryLifetimeExample");

/** Per-device bookkeeping filled by trace callbacks. */
struct DeviceRecord
{
    uint32_t nodeId{0};       ///< Node id
    uint32_t devAddr{0};      ///< LoRaWAN device address
    uint32_t sent{0};         ///< Uplink transmissions started by the device
    Time death{Time::Max()};  ///< Time the battery reached the low-battery threshold
    std::vector<Time> rxTimes; ///< Times of unique uplinks received by the network server
    int32_t lastFCnt{-1};      ///< Last received frame counter (de-duplication)
};

std::map<uint32_t, DeviceRecord> g_byNode;     //!< Records by node id
std::map<uint32_t, uint32_t> g_nodeByDevAddr;  //!< Device address -> node id
uint32_t g_gwTransmissions = 0;                //!< Downlinks sent by all gateways

/**
 * Record the depletion time and switch the radio off (default helper behavior).
 *
 * @param nodeId Node id of the device.
 * @param phy The device PHY.
 */
void
OnEnergyDepleted(uint32_t nodeId, Ptr<EndDeviceLoraPhy> phy)
{
    g_byNode[nodeId].death = Simulator::Now();
    NS_LOG_INFO("Node " << nodeId << " battery depleted at " << Simulator::Now().As(Time::D));
    phy->SetOffMode();
}

/**
 * Count uplink transmissions of an end device.
 *
 * @param nodeId Node id of the device.
 * @param packet Transmitted packet.
 * @param channel Channel index.
 */
void
OnDeviceStartSending(uint32_t nodeId, Ptr<const Packet> packet, uint32_t channel)
{
    g_byNode[nodeId].sent++;
}

/**
 * Count downlink transmissions of gateways.
 *
 * @param packet Transmitted packet.
 * @param channel Channel index.
 */
void
OnGatewayStartSending(Ptr<const Packet> packet, uint32_t channel)
{
    g_gwTransmissions++;
}

/**
 * Record unique uplinks received by the network server.
 *
 * @param packet Received packet (MAC and frame headers included).
 */
void
OnServerReceived(Ptr<const Packet> packet)
{
    auto copy = packet->Copy();
    LorawanMacHeader mHdr;
    copy->RemoveHeader(mHdr);
    LoraFrameHeader fHdr;
    fHdr.SetAsUplink();
    copy->RemoveHeader(fHdr);
    auto it = g_nodeByDevAddr.find(fHdr.GetAddress().Get());
    if (it == g_nodeByDevAddr.end())
    {
        return;
    }
    auto& rec = g_byNode[it->second];
    if (rec.lastFCnt == fHdr.GetFCnt())
    {
        return; // duplicate from another gateway
    }
    rec.lastFCnt = fHdr.GetFCnt();
    rec.rxTimes.push_back(Simulator::Now());
}

/**
 * Create a matrix propagation loss model for static log-distance shadowing (static nodes only).
 *
 * @param nodes Nodes exposed on the radio interface.
 * @param shadowingStdDevDb Std. dev. of the static gaussian shadowing.
 * @return Static shadowing model.
 */
Ptr<MatrixPropagationLossModel>
CreateStaticShadowing(NodeContainer nodes, double shadowingStdDevDb)
{
    auto shadowing = CreateObject<NormalRandomVariable>();
    shadowing->SetAttribute("Mean", DoubleValue(0.0));
    shadowing->SetAttribute("Variance", DoubleValue(pow(shadowingStdDevDb, 2)));
    auto lossMatrix = CreateObject<MatrixPropagationLossModel>();
    for (auto itA = nodes.Begin(); itA != nodes.End(); ++itA)
    {
        auto mobilityA = (*itA)->GetObject<MobilityModel>();
        for (auto itB = nodes.Begin(); itB != nodes.End(); ++itB)
        {
            auto mobilityB = (*itB)->GetObject<MobilityModel>();
            lossMatrix->SetLoss(mobilityA, mobilityB, shadowing->GetValue(), true);
        }
    }
    return lossMatrix;
}

int
main(int argc, char* argv[])
{
    std::string mode = "adaptive";
    double targetDays = 30;
    double simDays = 0; // 0 = 1.25 * targetDays
    uint32_t endDevNum = 50;
    uint32_t gwNum = 1;
    double areaSideMeters = 9200;
    double batteryJ = 118.8; // 10 mAh at 3.3 V
    double basePeriodMin = 20;
    double fixedPeriodMin = 0;   // 0 = derived from target and worstPacketJ
    double worstPacketJ = 0.30;  // measured SF12 energy per uplink (battery-control-example)
    bool sfFromLink = true;
    double statusIntervalH = 6; // adaptive: time between battery requests
    int32_t initialMaxDutyCycle = -1; // adaptive: limit set at deployment (0 = none, -1 = auto)
    std::string outFile = "battery-lifetime.csv";

    CommandLine cmd(__FILE__);
    cmd.AddValue("mode", "Control mode: none, fixed or adaptive", mode);
    cmd.AddValue("targetDays", "Target lifetime (scheduled battery replacement) in days", targetDays);
    cmd.AddValue("simDays", "Simulated days (0 = 1.25 x targetDays)", simDays);
    cmd.AddValue("devNum", "Number of end devices", endDevNum);
    cmd.AddValue("gwNum", "Number of gateways", gwNum);
    cmd.AddValue("sideLength", "Side length (m) of the placement square", areaSideMeters);
    cmd.AddValue("batteryJ", "Initial battery energy (J)", batteryJ);
    cmd.AddValue("basePeriod", "Base application period (minutes)", basePeriodMin);
    cmd.AddValue("fixedPeriod", "Period for mode=fixed (minutes, 0 = derive from target)",
                 fixedPeriodMin);
    cmd.AddValue("worstPacketJ", "Worst-case energy per uplink (J) used to derive fixedPeriod",
                 worstPacketJ);
    cmd.AddValue("sfFromLink", "Assign SF from link budget (true) or SF12 for all (false)",
                 sfFromLink);
    cmd.AddValue("statusInterval",
                 "Adaptive mode: minimum hours between battery requests to a device "
                 "(0 = with every reply)",
                 statusIntervalH);
    cmd.AddValue("initialMaxDutyCycle",
                 "Adaptive mode: MaxDutyCycle exponent N (limit 1/2^N) configured in every "
                 "device at deployment, then adjusted by the controller (0 = no limit, "
                 "-1 = derived like the fixed period: an SF12 device lasts until the target)",
                 initialMaxDutyCycle);
    cmd.AddValue("outFile", "Per-device results CSV", outFile);
    cmd.Parse(argc, argv);

    NS_ABORT_MSG_IF(mode != "none" && mode != "fixed" && mode != "adaptive",
                    "mode must be none, fixed or adaptive");
    NS_ABORT_MSG_IF(targetDays <= 0 || endDevNum == 0 || gwNum == 0, "invalid parameters");
    NS_ABORT_MSG_IF(initialMaxDutyCycle < -1 || initialMaxDutyCycle > 15,
                    "initialMaxDutyCycle must be -1 (auto) or 0-15");
    if (simDays <= 0)
    {
        simDays = 1.25 * targetDays;
    }
    const double lowBatteryFraction = 0.01;

    // Application period for this mode
    auto period = Minutes(basePeriodMin);
    if (mode == "fixed")
    {
        if (fixedPeriodMin <= 0)
        {
            // Packets a worst-case device can afford until the target
            double packets = batteryJ * (1 - lowBatteryFraction) / worstPacketJ;
            fixedPeriodMin = std::max(basePeriodMin, targetDays * 24 * 60 / packets);
        }
        period = Minutes(fixedPeriodMin);
    }

    if (mode == "adaptive" && initialMaxDutyCycle == -1)
    {
        // Limit 1/2^N at most the duty cycle of an SF12 device sending at the fixed-mode period
        double packets = batteryJ * (1 - lowBatteryFraction) / worstPacketJ;
        double periodS = std::max(basePeriodMin * 60, targetDays * 86400 / packets);
        LoraTxParameters sf12;
        sf12.spreadingFactor = 12;
        sf12.lowDataRateOptimize = true;
        const uint32_t phyPayload = 43 + 1 + 8 + 4; // app + MHDR + FHDR/FPort + MIC
        double airtimeS = LoraPhy::GetTimeOnAir(phyPayload, sf12).GetSeconds();
        initialMaxDutyCycle =
            static_cast<int32_t>(std::clamp(std::ceil(-std::log2(airtimeS / periodS)), 0.0, 15.0));
    }

    Config::SetDefault("ns3::EndDeviceLorawanMac::ADR", BooleanValue(false));

    /* Mobility */
    MobilityHelper mobilityGw;
    MobilityHelper mobilityEd;
    {
        ObjectFactory sideRV("ns3::UniformRandomVariable", "Max", DoubleValue(areaSideMeters));
        ObjectFactory heightRV("ns3::UniformRandomVariable");
        mobilityGw.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        heightRV.Set("Min", DoubleValue(5), "Max", DoubleValue(30));
        mobilityGw.SetPositionAllocator("ns3::RandomBoxPositionAllocator",
                                        "X",
                                        PointerValue(sideRV.Create()),
                                        "Y",
                                        PointerValue(sideRV.Create()),
                                        "Z",
                                        PointerValue(heightRV.Create()));
        mobilityEd.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        heightRV.Set("Min", DoubleValue(2), "Max", DoubleValue(5));
        mobilityEd.SetPositionAllocator("ns3::RandomBoxPositionAllocator",
                                        "X",
                                        PointerValue(sideRV.Create()),
                                        "Y",
                                        PointerValue(sideRV.Create()),
                                        "Z",
                                        PointerValue(heightRV.Create()));
    }

    /* Nodes */
    NodeContainer endDeviceNodes;
    NodeContainer gatewayNodes;
    endDeviceNodes.Create(endDevNum);
    mobilityEd.Install(endDeviceNodes);
    gatewayNodes.Create(gwNum);
    mobilityGw.Install(gatewayNodes);
    auto networkServerNode = CreateObject<Node>();

    /* Channel (same model as battery-control-example) */
    Ptr<LoraChannel> channel;
    {
        auto delay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto loss = CreateObject<LogDistancePropagationLossModel>();
        loss->SetPathLossExponent(1.58);
        loss->SetReference(1, 85.01);
        auto shadowing = CreateStaticShadowing(NodeContainer(endDeviceNodes, gatewayNodes), 9.9);
        loss->SetNext(shadowing);
        auto rayleigh = CreateObject<NakagamiPropagationLossModel>();
        rayleigh->SetAttribute("m0", DoubleValue(1.0));
        rayleigh->SetAttribute("m1", DoubleValue(1.0));
        rayleigh->SetAttribute("m2", DoubleValue(1.0));
        shadowing->SetNext(rayleigh);
        channel = CreateObject<LoraChannel>(loss, delay);
    }

    /* Net devices */
    NetDeviceContainer endDeviceLoraNetDevices;
    NetDeviceContainer gatewayLoraNetDevices;
    P2PGwRegistration_t gwRegistration;
    {
        LoraHelper helper;
        LoraPhyHelper phyHelper;
        phyHelper.SetChannel(channel);
        LorawanMacHelper macHelper;
        macHelper.SetRegion(LorawanMacHelper::EU);
        macHelper.SetAddressGenerator(CreateObject<LoraDeviceAddressGenerator>());

        phyHelper.SetDeviceType(LoraPhyHelper::DeviceType::ED);
        macHelper.SetDeviceType(LorawanMacHelper::DeviceType::ED_A);
        endDeviceLoraNetDevices = helper.Install(phyHelper, macHelper, endDeviceNodes);

        phyHelper.SetDeviceType(LoraPhyHelper::DeviceType::GW);
        macHelper.SetDeviceType(LorawanMacHelper::DeviceType::GW);
        gatewayLoraNetDevices = helper.Install(phyHelper, macHelper, gatewayNodes);

        if (sfFromLink)
        {
            LorawanMacHelper::SetSpreadingFactorsUp(endDeviceNodes, gatewayNodes, channel);
        }

        PointToPointHelper p2p;
        p2p.SetDeviceAttribute("DataRate", StringValue("5Mbps"));
        p2p.SetChannelAttribute("Delay", StringValue("2ms"));
        for (auto gw = gatewayNodes.Begin(); gw != gatewayNodes.End(); ++gw)
        {
            auto p2pNDevs = p2p.Install(networkServerNode, *gw);
            gwRegistration.emplace_back(DynamicCast<PointToPointNetDevice>(p2pNDevs.Get(0)), *gw);
        }
    }

    /* Applications */
    Ptr<NetworkServer> nsApp;
    {
        PeriodicSenderHelper appHelper;
        appHelper.SetPacketSize(43);
        appHelper.SetPeriod(period);
        appHelper.Install(endDeviceNodes);

        ForwarderHelper forHelper;
        forHelper.Install(gatewayNodes);

        NetworkServerHelper nsHelper;
        nsHelper.SetGatewaysP2P(gwRegistration);
        nsHelper.SetEndDevices(endDeviceNodes);
        nsApp = DynamicCast<NetworkServer>(nsHelper.Install(networkServerNode).Get(0));
    }

    /* Energy model, with a per-device depletion callback */
    {
        BasicEnergySourceHelper basicSourceHelper;
        basicSourceHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(batteryJ));
        basicSourceHelper.Set("BasicEnergySupplyVoltageV", DoubleValue(3.3));
        basicSourceHelper.Set("BasicEnergyLowBatteryThreshold", DoubleValue(lowBatteryFraction));
        basicSourceHelper.Set("PeriodicEnergyUpdateInterval", TimeValue(Time::Max()));
        auto sources = basicSourceHelper.Install(endDeviceNodes);

        for (uint32_t i = 0; i < endDeviceLoraNetDevices.GetN(); ++i)
        {
            auto dev = DynamicCast<LoraNetDevice>(endDeviceLoraNetDevices.Get(i));
            auto phy = DynamicCast<EndDeviceLoraPhy>(dev->GetPhy());
            auto nodeId = dev->GetNode()->GetId();
            LoraRadioEnergyModelHelper radioEnergyHelper;
            radioEnergyHelper.SetTxCurrentModel("ns3::LinearLoraTxCurrentModel");
            radioEnergyHelper.SetDepletionCallback(
                MakeBoundCallback(&OnEnergyDepleted, nodeId, phy));
            radioEnergyHelper.Install(dev, sources.Get(i));
        }
    }

    /* Battery management and bookkeeping */
    Ptr<BatteryManagementComponent> bmc;
    if (mode == "adaptive")
    {
        bmc = CreateObject<BatteryManagementComponent>();
        bmc->SetAttribute("TargetLifetime", TimeValue(Days(targetDays)));
        bmc->SetAttribute("StatusRequestInterval", TimeValue(Hours(statusIntervalH)));
        bmc->SetAttribute("MinUsableLevel", DoubleValue(lowBatteryFraction));
        nsApp->AddComponent(bmc);
    }
    for (uint32_t i = 0; i < endDeviceLoraNetDevices.GetN(); ++i)
    {
        auto dev = DynamicCast<LoraNetDevice>(endDeviceLoraNetDevices.Get(i));
        auto mac = DynamicCast<EndDeviceLorawanMac>(dev->GetMac());
        auto nodeId = dev->GetNode()->GetId();
        auto devAddr = mac->GetDeviceAddress().Get();
        g_byNode[nodeId].nodeId = nodeId;
        g_byNode[nodeId].devAddr = devAddr;
        g_nodeByDevAddr[devAddr] = nodeId;
        if (bmc)
        {
            bmc->m_managedDevices.emplace(devAddr);
            if (initialMaxDutyCycle > 0)
            {
                mac->SetMaxDutyCycle(initialMaxDutyCycle);
            }
        }
        dev->GetPhy()->TraceConnectWithoutContext("StartSending",
                                                  MakeBoundCallback(&OnDeviceStartSending, nodeId));
    }
    for (uint32_t i = 0; i < gatewayLoraNetDevices.GetN(); ++i)
    {
        auto dev = DynamicCast<LoraNetDevice>(gatewayLoraNetDevices.Get(i));
        dev->GetPhy()->TraceConnectWithoutContext("StartSending",
                                                  MakeCallback(&OnGatewayStartSending));
    }
    nsApp->TraceConnectWithoutContext("ReceivedPacket", MakeCallback(&OnServerReceived));

    NS_LOG_INFO("mode=" << mode << " initialMaxDutyCycle=" << initialMaxDutyCycle
                        << " period=" << period.As(Time::MIN) << " target=" << targetDays
                        << "d sim=" << simDays << "d devices=" << endDevNum);

    Simulator::Stop(Days(simDays));
    Simulator::Run();

    /* Per-device results */
    const auto target = Days(targetDays);
    const auto simEnd = Days(simDays);
    const auto horizon = std::min(target, simEnd);
    std::ofstream of(outFile);
    of << "run,mode,target_days,sim_days,period_min,node_id,devaddr,sf,distance_m,battery_j,"
          "final_battery_frac,death_day,alive_at_target,sent,received,rx_until_target,"
          "max_gap_h_until_target,initial_max_duty_cycle,final_max_duty_cycle,gw_downlinks\n";
    for (uint32_t i = 0; i < endDeviceLoraNetDevices.GetN(); ++i)
    {
        auto dev = DynamicCast<LoraNetDevice>(endDeviceLoraNetDevices.Get(i));
        auto node = dev->GetNode();
        auto mac = DynamicCast<EndDeviceLorawanMac>(dev->GetMac());
        const auto& rec = g_byNode[node->GetId()];

        double distance = std::numeric_limits<double>::max();
        auto edPos = node->GetObject<MobilityModel>()->GetPosition();
        for (auto gw = gatewayNodes.Begin(); gw != gatewayNodes.End(); ++gw)
        {
            distance = std::min(
                distance,
                CalculateDistance(edPos, (*gw)->GetObject<MobilityModel>()->GetPosition()));
        }

        // Largest interval without data before the target (includes the tail after death)
        uint32_t rxUntilTarget = 0;
        Time last(0);
        Time maxGap(0);
        for (const auto& t : rec.rxTimes)
        {
            if (t > horizon)
            {
                break;
            }
            rxUntilTarget++;
            maxGap = std::max(maxGap, t - last);
            last = t;
        }
        maxGap = std::max(maxGap, horizon - last);

        auto source = node->GetObject<energy::EnergySourceContainer>()->Get(0);
        bool dead = rec.death != Time::Max();
        of << RngSeedManager::GetRun() << "," << mode << "," << targetDays << "," << simDays << ","
           << period.GetMinutes() << "," << node->GetId() << "," << rec.devAddr << ","
           << 12 - unsigned(mac->GetDataRate()) << "," << distance << "," << batteryJ << ","
           << source->GetEnergyFraction() << ","
           << (dead ? std::to_string(rec.death.GetDays()) : "") << ","
           << (rec.death > target ? 1 : 0) << "," << rec.sent << "," << rec.rxTimes.size()
           << "," << rxUntilTarget << "," << maxGap.GetHours() << ","
           << (mode == "adaptive" ? initialMaxDutyCycle : 0) << ","
           << -std::log2(mac->GetAggregatedDutyCycle()) << "," << g_gwTransmissions << "\n";
    }
    of.close();

    Simulator::Destroy();
    return 0;
}
