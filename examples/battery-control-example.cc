/*
 * Copyright (c) 2026 University of Bologna
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Alessandro Aimi <alessandro.aimi@unibo.it>
 */

#include "ns3/basic-energy-source-helper.h"
#include "ns3/core-module.h"
#include "ns3/custom-tracker.h"
#include "ns3/lorawan-module.h"
#include "ns3/mobility-helper.h"
#include "ns3/point-to-point-helper.h"

using namespace ns3;
using namespace lorawan;

NS_LOG_COMPONENT_DEFINE("BatteryControlExample");

/**
 * Create a matrix propagation loss model for the static shadowing associated to a log distance path
 * loss model. This is only valid for static nodes!
 *
 * @param nodes nodes exposed on the radio interface
 * @param shadowingStdDevDb std. dev. of the static gaussian shadowing
 * @return static log distance shadowing model
 */
Ptr<MatrixPropagationLossModel>
CreateStaticLogDistanceShadowing(NodeContainer nodes, double shadowingStdDevDb)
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

/**
 * Print initial configuration.
 *
 * \param nDevs Number of end devices.
 * \param nGws Number of gateways.
 * \param areaKm2 Simulation area [km^2].
 * \param allocation Parameter allocation to devices.
 * \param filename A string containing the path to the output file.
 */
void
PrintConfigSetup(uint32_t nDevs, uint32_t nGws, double areaKm2)

{
    auto startmsg = "All configurations terminated. Starting simulation...";

    std::stringstream ss;
    ss << "Area: " << areaKm2 << " km^2, Density: " << nDevs / areaKm2 << " devs/km^2, "
       << nGws / areaKm2 << " gws/km^2";
    auto stats = ss.str();

    std::string sep(std::max(sizeof(startmsg), stats.size()), '-');

    NS_LOG_INFO(sep);
    NS_LOG_INFO(stats);
    NS_LOG_INFO(std::endl << startmsg);
    NS_LOG_INFO(sep);
}

time_t m_lastTimePrint = std::time(nullptr); //!< Timestamp of last simulation time print

/**
 * Periodically prints the simulation time to the standard output.
 *
 * \param interval The time period of the interval.
 */
void
EnableSimulationTimePrinting(Time interval)
{
    time_t oldTime = m_lastTimePrint;
    m_lastTimePrint = std::time(nullptr);
    NS_LOG_INFO("Simulated time: " << Now().GetHours() << " hours (" << m_lastTimePrint - oldTime
                                   << "s real time from last call)");
    Simulator::Schedule(interval, &EnableSimulationTimePrinting, interval);
}

int
main(int argc, char* argv[])
{
    /***************************
     *  Simulation parameters  *
     ***************************/

    uint32_t simHours = 24 * 30;
    double areaSideMeters = 9200;
    uint32_t endDevNum = 2;
    uint32_t gwNum = 1;
    uint32_t traceSecs = (simHours * 60 * 60) / 15;

    /* Expose parameters to command line */
    {
        CommandLine cmd(__FILE__);
        cmd.AddValue("hoursNum", "Number of hours to simulate", simHours);
        cmd.AddValue("sideLength", "Side length (meters) of the placement square", areaSideMeters);
        cmd.AddValue("devNum", "Number of devices to simulate", endDevNum);
        cmd.AddValue("gwNum", "Number of gateways to simulate", gwNum);
        cmd.AddValue("trace", "Trace interval in seconds (0 = disable)", traceSecs);
        cmd.Parse(argc, argv);
        NS_ASSERT((simHours > 0) && (endDevNum > 0));
        NS_ASSERT((gwNum > 0) && (areaSideMeters > 0));
    }

    /* Logging options */
    {
        //!> Requirement: build ns3 with debug option
        LogComponentEnableAll(LOG_PREFIX_ALL);
        LogComponentEnable("BatteryControlExample", LOG_LEVEL_INFO);
        LogComponentDisable("BatteryControlExample", LOG_PREFIX_ALL);
        // LogComponentDisable("CustomTracker", LOG_PREFIX_ALL);
        // LogComponentEnable("LoraRadioEnergyModel", LOG_LEVEL_ALL);
        LogComponentEnable("BatteryManagementComponent", LOG_LEVEL_ALL);
    }

    /* Global options */
    {
        Config::SetDefault("ns3::EndDeviceLorawanMac::ADR", BooleanValue(false));
    }

    /**************
     *  Mobility  *
     **************/

    MobilityHelper mobilityGw;
    MobilityHelper mobilityEd;
    {
        ObjectFactory sideRV("ns3::UniformRandomVariable", "Max", DoubleValue(areaSideMeters));
        ObjectFactory hightRV("ns3::UniformRandomVariable");

        // Gateway mobility
        mobilityGw.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        hightRV.Set("Min", DoubleValue(5), "Max", DoubleValue(30));
        mobilityGw.SetPositionAllocator("ns3::RandomBoxPositionAllocator",
                                        "X",
                                        PointerValue(sideRV.Create()),
                                        "Y",
                                        PointerValue(sideRV.Create()),
                                        "Z",
                                        PointerValue(hightRV.Create()));

        // End Device mobility
        mobilityEd.SetMobilityModel("ns3::ConstantPositionMobilityModel");
        hightRV.Set("Min", DoubleValue(2), "Max", DoubleValue(5));
        mobilityEd.SetPositionAllocator("ns3::RandomBoxPositionAllocator",
                                        "X",
                                        PointerValue(sideRV.Create()),
                                        "Y",
                                        PointerValue(sideRV.Create()),
                                        "Z",
                                        PointerValue(hightRV.Create()));
    }

    /******************
     *  Create Nodes  *
     ******************/

    NodeContainer endDeviceNodes;
    NodeContainer gatewayNodes;
    Ptr<Node> networkServerNode;
    {
        endDeviceNodes.Create(endDevNum);
        mobilityEd.Install(endDeviceNodes);

        gatewayNodes.Create(gwNum);
        mobilityGw.Install(gatewayNodes);

        networkServerNode = CreateObject<Node>();
    }

    /******************
     *  Radio Channel *
     ******************/

    Ptr<LoraChannel> channel;
    {
        // Delay obtained from distance and speed of light in vacuum (constant)
        auto delay = CreateObject<ConstantSpeedPropagationDelayModel>();

        // Path loss taken from experimental results in
        // https://doi.org/10.1109/VTC2021-Fall52928.2021.9625531
        double e = 1.58;
        double l0 = 85.01;
        double s = 9.9;

        // Large-scale path loss
        auto loss = CreateObject<LogDistancePropagationLossModel>();
        loss->SetPathLossExponent(e);
        loss->SetReference(1, l0);

        // Large-scale static shadowing
        auto nodes = NodeContainer(endDeviceNodes, gatewayNodes);
        auto shadowing = CreateStaticLogDistanceShadowing(nodes, s);
        loss->SetNext(shadowing);

        // Small-scale Rayleigh fast fading
        auto rayleigh = CreateObject<NakagamiPropagationLossModel>();
        rayleigh->SetAttribute("m0", DoubleValue(1.0));
        rayleigh->SetAttribute("m1", DoubleValue(1.0));
        rayleigh->SetAttribute("m2", DoubleValue(1.0));
        shadowing->SetNext(rayleigh);

        channel = CreateObject<LoraChannel>(loss, delay);
    }

    /************************
     *  Create Net Devices  *
     ************************/

    NetDeviceContainer endDeviceLoraNetDevices;
    NetDeviceContainer gatewayLoraNetDevices;
    P2PGwRegistration_t gwRegistration;
    {
        /* LoRaWAN stack */
        LoraHelper helper;

        // Physical layer settings
        LoraPhyHelper phyHelper;
        phyHelper.SetChannel(channel);

        // Mac layer settings
        LorawanMacHelper macHelper;
        macHelper.SetRegion(LorawanMacHelper::EU);
        auto addrGen = CreateObject<LoraDeviceAddressGenerator>();
        macHelper.SetAddressGenerator(addrGen);

        // Create the LoraNetDevices of the end devices
        phyHelper.SetDeviceType(LoraPhyHelper::DeviceType::ED);
        macHelper.SetDeviceType(LorawanMacHelper::DeviceType::ED_A);
        endDeviceLoraNetDevices = helper.Install(phyHelper, macHelper, endDeviceNodes);
        // Install two additional disabled channels
        for (auto it = endDeviceLoraNetDevices.Begin(); it != endDeviceLoraNetDevices.End(); it++)
        {
            const auto dev = DynamicCast<LoraNetDevice>(*it);
            const auto mac = DynamicCast<EndDeviceLorawanMac>(dev->GetMac());
            auto channelHelper = mac->GetLogicalLoraChannelHelper();
            auto lc4 = Create<LogicalLoraChannel>(867100000, 0, 5);
            auto lc5 = Create<LogicalLoraChannel>(867300000, 0, 5);
            lc4->DisableForUplink();
            lc5->DisableForUplink();
            channelHelper->SetChannel(3, lc4);
            channelHelper->SetChannel(4, lc5);
        }

        // Create the LoraNetDevices of the gateways
        phyHelper.SetDeviceType(LoraPhyHelper::DeviceType::GW);
        macHelper.SetDeviceType(LorawanMacHelper::DeviceType::GW);
        gatewayLoraNetDevices = helper.Install(phyHelper, macHelper, gatewayNodes);
        // Set gateways to listen for two additional channels
        for (auto it = gatewayLoraNetDevices.Begin(); it != gatewayLoraNetDevices.End(); it++)
        {
            const auto dev = DynamicCast<LoraNetDevice>(*it);
            const auto phy = DynamicCast<GatewayLoraPhy>(dev->GetPhy());
            phy->AddFrequency(867'100'000);
            phy->AddFrequency(867'300'000);
        }

        /* PointToPoint links between gateways and server */
        PointToPointHelper p2p;
        p2p.SetDeviceAttribute("DataRate", StringValue("5Mbps"));
        p2p.SetChannelAttribute("Delay", StringValue("2ms"));

        // Store network server app registration details for later
        for (auto gw = gatewayNodes.Begin(); gw != gatewayNodes.End(); ++gw)
        {
            auto p2pNDevs = p2p.Install(networkServerNode, *gw);
            gwRegistration.emplace_back(DynamicCast<PointToPointNetDevice>(p2pNDevs.Get(0)), *gw);
        }
    }

    /*************************
     *  Create Applications  *
     *************************/

    {
        // Install ED applications
        PeriodicSenderHelper appHelper;
        appHelper.SetPacketSize(43);
        appHelper.SetPeriod(Minutes(20));
        appHelper.Install(endDeviceNodes);

        // Install GW applications
        ForwarderHelper forHelper;
        forHelper.Install(gatewayNodes);

        // Install NS application
        NetworkServerHelper nsHelper;
        nsHelper.SetGatewaysP2P(gwRegistration);
        nsHelper.SetEndDevices(endDeviceNodes);
        auto nsAppContainer = nsHelper.Install(networkServerNode);
        auto nsApp = DynamicCast<NetworkServer>(nsAppContainer.Get(0));

        // Add battery management component
        auto bmc = CreateObject<BatteryManagementComponent>();
        bmc->m_managedDevices.emplace(0);
        nsApp->AddComponent(bmc);
    }

    /************************
     * Install Energy Model *
     ************************/

    {
        // Configure and install energy source model on devices
        BasicEnergySourceHelper basicSourceHelper;
        basicSourceHelper.Set("BasicEnergySourceInitialEnergyJ",
                              DoubleValue(118.8)); // Energy in J of 10 mAH battery
        basicSourceHelper.Set("BasicEnergySupplyVoltageV", DoubleValue(3.3));
        basicSourceHelper.Set("BasicEnergyLowBatteryThreshold", DoubleValue(0.01));
        basicSourceHelper.Set("PeriodicEnergyUpdateInterval",
                              TimeValue(Time::Max())); // Only update on demand
        auto sources = basicSourceHelper.Install(endDeviceNodes);

        // Configure and install energy consumption model on devices
        LoraRadioEnergyModelHelper radioEnergyHelper;
        radioEnergyHelper.SetTxCurrentModel("ns3::LinearLoraTxCurrentModel");
        radioEnergyHelper.Install(endDeviceLoraNetDevices, sources);
    }

    /*************************************************
     *  Parameter allocation, metrics and simulation *
     *************************************************/

    CustomTracker tracker;
    if (auto traceInterval = Seconds(traceSecs); traceInterval > Time(0))
    {
        auto traceFilename = "lorawan-trace.csv";
        tracker.ConnectUplinkPhyTraces(
            NetDeviceContainer(endDeviceLoraNetDevices, gatewayLoraNetDevices));
        tracker.EnablePeriodicPrintingOfDeviceMetrics(endDeviceNodes, traceFilename, traceInterval);
        tracker.EnableOldDataCleanup(traceInterval);
    }

    auto totalSimTime = Hours(simHours);
    Simulator::Stop(totalSimTime + Seconds(10));

    PrintConfigSetup(endDevNum, gatewayNodes.GetN(), std::pow(areaSideMeters / 1000, 2));
    EnableSimulationTimePrinting(totalSimTime / 10);

    // Start simulation
    Simulator::Run();

    Simulator::Destroy();

    return 0;
}
