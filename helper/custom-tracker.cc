/*
 * Copyright (c) 2026 University of Bologna
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Alessandro Aimi <alessandro.aimi@unibo.it>
 */

#include "custom-tracker.h"

#include "ns3/class-a-end-device-lorawan-mac.h"
#include "ns3/energy-source-container.h"
#include "ns3/lora-net-device.h"
#include "ns3/simple-end-device-lora-phy.h"
#include "ns3/simple-gateway-lora-phy.h"
#include "ns3/simulator.h"

#include <bitset>
#include <fstream>
#include <iomanip>

namespace ns3
{
namespace lorawan
{

NS_LOG_COMPONENT_DEFINE("CustomTracker");

CustomTracker::OutcomeCounter&
CustomTracker::OutcomeCounter::operator+=(const OutcomeCounter& oc)
{
    sent += oc.sent;
    received += oc.received;
    interfered += oc.interfered;
    lostBecauseTx = oc.lostBecauseTx;
    noFreeReceiver += oc.noFreeReceiver;
    underSensitivity += oc.underSensitivity;
    return *this;
}

std::string
CustomTracker::OutcomeCounter::to_csv_line() const
{
    std::stringstream ss;
    ss << sent << "," << received << "," << interfered << "," << lostBecauseTx << ","
       << noFreeReceiver << "," << underSensitivity << "\n";
    return ss.str();
}

CustomTracker::PacketDuplication&
CustomTracker::PacketDuplication::operator+=(const PacketDuplication& pd)
{
    totalRecv += pd.totalRecv;
    uniqueRecv += pd.uniqueRecv;
    return *this;
}

double
CustomTracker::PacketDuplication::avg() const
{
    return (double)totalRecv / (double)uniqueRecv;
}

CustomTracker::TrafficStats&
CustomTracker::TrafficStats::operator+=(const TrafficStats& ts)
{
    totalTxBytes += ts.totalTxBytes;
    totalToA += ts.totalToA;
    return *this;
}

CustomTracker::CustomTracker()
    : m_lastTimePrint(std::time(nullptr))
{
}

CustomTracker::~CustomTracker()
{
}

void
CustomTracker::ConnectUplinkPhyTraces(NetDeviceContainer c)
{
    Ptr<LoraNetDevice> nd;
    Ptr<LoraPhy> phy;
    TypeId tid;
    for (auto i = c.Begin(); i != c.End(); ++i)
    {
        nd = DynamicCast<LoraNetDevice>(*i);
        NS_ASSERT(nd);
        phy = nd->GetPhy();
        NS_ASSERT(phy);
        if (DynamicCast<SimpleEndDeviceLoraPhy>(phy))
        {
            tid = TypeId::LookupByName("ns3::SimpleEndDeviceLoraPhy");
            phy->TraceConnectWithoutContext(
                "StartSending",
                MakeCallback(&CustomTracker::TransmissionStartCallback, this));
            phy->TraceConnectWithoutContext(
                "StopSending",
                MakeCallback(&CustomTracker::TransmissionStopCallback, this));
        }
        else if (DynamicCast<SimpleGatewayLoraPhy>(phy))
        {
            tid = TypeId::LookupByName("ns3::SimpleGatewayLoraPhy");
            phy->TraceConnectWithoutContext(
                "ReceivedPacket",
                MakeCallback(&CustomTracker::PacketReceptionCallback, this));
            phy->TraceConnectWithoutContext(
                "LostPacketBecauseInterference",
                MakeCallback(&CustomTracker::InterferenceCallback, this));
            phy->TraceConnectWithoutContext(
                "NoReceptionBecauseTransmitting",
                MakeCallback(&CustomTracker::LostBecauseTxCallback, this));
            phy->TraceConnectWithoutContext(
                "LostPacketBecauseNoMoreReceivers",
                MakeCallback(&CustomTracker::NoMoreReceiversCallback, this));
            phy->TraceConnectWithoutContext(
                "LostPacketBecauseUnderSensitivity",
                MakeCallback(&CustomTracker::UnderSensitivityCallback, this));
        }
        else
        {
            NS_ABORT_MSG("Unsupported Phy type");
        }
        NS_LOG_DEBUG("Connected uplink traces for " << tid << " of node " << nd->GetNode()->GetId()
                                                    << ".");
    }
}

////////////////////////
// Printing Functions //
////////////////////////

void
CustomTracker::EnablePeriodicPrintingOfDeviceMetrics(NodeContainer endDevices,
                                                     const std::string& filename,
                                                     Time interval)
{
    auto now = Now();
    std::ofstream of;
    if (now.IsZero())
    {
        // Delete contents of the file as it is opened
        of.open(filename, std::ofstream::out | std::ofstream::trunc);
        // Initialize header of CSV data
        of << "timestamp,node_id,pos_x,pos_y,pos_z,battery_capacity_j,battery_level,"
           << "sf,tp_dbm,ch_mask,agg_duty_cycle,total_bytes_tx,offered_traffic,avg_rx_duplication,"
           << "sent,received,interfered,lost_because_tx,no_free_receivers,under_sensitivity"
           << std::endl;
    }
    else
    {
        // Only append to the file
        of.open(filename, std::ofstream::out | std::ofstream::app);
    }

    /// compute gauge-type metrics
    auto end = now - Seconds(3); // allow gw reception process to conclude
    auto traffic_stats = CountDeviceTrafficStats(end - interval, end);
    auto rx_duplication = CountDeviceDuplicationStats(end - interval, end);
    auto rx_outcomes = CountDevicePacketOutcomes(end - interval, end);

    for (auto it = endDevices.Begin(); it != endDevices.End(); ++it)
    {
        auto node = *it;
        of << now.GetSeconds() << "," << node->GetId() << ",";

        auto position = node->GetObject<MobilityModel>()->GetPosition();
        of << position.x << "," << position.y << "," << position.z << ",";

        if (auto esc = node->GetObject<energy::EnergySourceContainer>(); esc)
        {
            auto battery = esc->Get(0);
            of << battery->GetInitialEnergy() << "," << battery->GetEnergyFraction() << ",";
        }

        auto netdev = DynamicCast<LoraNetDevice>(node->GetDevice(0));
        auto mac = DynamicCast<ClassAEndDeviceLorawanMac>(netdev->GetMac());
        auto sf = mac->GetSfFromDataRate(mac->GetDataRate());
        auto tp = mac->GetTransmissionPowerDbm();
        uint16_t ch_mask = 0;
        const auto& channels = mac->GetLogicalLoraChannelHelper()->GetRawChannelArray();
        for (size_t i = 0; i < 16; ++i)
        {
            if (const auto& c = channels.at(i); c)
            {
                ch_mask |= c->IsEnabledForUplink() << i;
            }
        }
        auto agg_duty_cycle = mac->GetAggregatedDutyCycle();
        of << (unsigned)sf << "," << (unsigned)tp << "," << std::bitset<16>(ch_mask) << ","
           << agg_duty_cycle << ",";

        auto id = node->GetId();
        of << traffic_stats[id].totalTxBytes << ","
           << (traffic_stats[id].totalToA / interval).GetDouble() << "," << rx_duplication[id].avg()
           << "," << rx_outcomes[id].to_csv_line();
    }
    of.close();

    // Schedule periodic printing
    Simulator::Schedule(interval,
                        &CustomTracker::EnablePeriodicPrintingOfDeviceMetrics,
                        this,
                        endDevices,
                        filename,
                        interval);
}

void
CustomTracker::PrintTotalPacketOutcomes(std::string&& filename)
{
    m_metrics.outcomes += CountPacketOutcomes();
    auto oc = m_metrics.outcomes;

    std::ofstream outputFile;
    outputFile.open(filename.c_str(), std::ofstream::out | std::ofstream::trunc);
    outputFile << "Sent,Received,Interfered,LostBecauseTx,NoFreeReceivers,UnderSensitivity\n";
    outputFile << oc.to_csv_line();
    outputFile.close();

    auto s = oc.sent;
    std::cout << "• Sent: " << s << ", " << double(oc.received) / s * 100 << "% PDR, "
              << double(oc.interfered) / s * 100 << "% Interfered, "
              << double(oc.lostBecauseTx) / s * 100 << "% LostBecauseTx, "
              << double(oc.noFreeReceiver) / s * 100 << "% NoFreeReceivers, "
              << double(oc.underSensitivity) / s * 100 << "% UnderSensitivity\n"
              << std::endl;
}

void
CustomTracker::PrintTotalDuplicationStatistics(std::string&& filename)
{
    m_metrics.duplication += GetDuplicationStats();
    auto dupl = m_metrics.duplication.avg();

    std::ofstream outputFile;
    outputFile.open(filename.c_str(), std::ofstream::out | std::ofstream::trunc);
    outputFile << "Duplications\n" << std::setprecision(10) << dupl << std::endl;
    outputFile.close();

    std::cout << "• Duplications: " << dupl << "\n" << std::endl;
}

void
CustomTracker::PrintTotalDeviceEnergyConsumption(std::string&& filename, const NodeContainer& c)
{
    auto totalEnergyJ = GetTotalDeviceEnergyConsumption(c);

    std::ofstream outputFile;
    outputFile.open(filename.c_str(), std::ofstream::out | std::ofstream::trunc);
    outputFile << "TotalEnergyJ\n" << std::setprecision(10) << totalEnergyJ << std::endl;
    outputFile.close();

    std::cout << "• TotalEnergy: " << totalEnergyJ << "J\n" << std::endl;
}

void
CustomTracker::PrintTxParamAllocationShares(const Allocation_t& allocation,
                                            std::string filename,
                                            std::stringstream& ss)
{
    ss << "\n|- # params:    ";
    std::ofstream outputFile;
    outputFile.open(filename.c_str(), std::ofstream::out | std::ofstream::trunc);
    outputFile << "SF,TP_dBm,share\n";
    for (const auto& [sf, subMap] : allocation)
    {
        for (const auto& [tp, num] : subMap)
        {
            ss << "SF" << (unsigned)sf << "_" << (unsigned)tp << "dBm:" << num << " ";
            outputFile << (unsigned)sf << "," << (unsigned)tp << "," << num << "\n";
        }
        ss << "\n                ";
    }
    outputFile.close();
}

void
CustomTracker::EnableSimulationTimePrinting(Time interval)
{
    time_t oldTime = m_lastTimePrint;
    m_lastTimePrint = std::time(nullptr);
    std::cout << "Simulated time: " << Now().GetHours() << " hours (" << m_lastTimePrint - oldTime
              << "s real time from last call)\n"
              << std::endl;
    Simulator::Schedule(interval, &CustomTracker::EnableSimulationTimePrinting, this, interval);
}

void
CustomTracker::EnableOldDataCleanup(Time oldPacketThreshold)
{
    m_oldPacketThreshold = oldPacketThreshold;
}

////////////////////////
// Counting Functions //
////////////////////////

CustomTracker::OutcomeCounter
CustomTracker::CountPacketOutcomes() const
{
    OutcomeCounter oc;
    auto threshold = Now() - Seconds(3);
    for (const auto& [packet, data] : m_phyData)
    {
        if (data.sendTime > threshold)
        {
            continue;
        }
        oc.sent++;
        PhyPktOutcome best = UNDER_SENSITIVITY;
        for (const auto& [_, o] : data.outcomes)
        {
            best = (o < best) ? o : best;
        }
        switch (best)
        {
        case RECEIVED:
            oc.received++;
            break;
        case INTERFERED:
            oc.interfered++;
            break;
        case LOST_BECAUSE_TX:
            oc.lostBecauseTx++;
            break;
        case NO_FREE_RECEIVERS:
            oc.noFreeReceiver++;
            break;
        case UNDER_SENSITIVITY:
            oc.underSensitivity++;
            break;
        }
    }
    return oc;
}

CustomTracker::DevOutCount_t
CustomTracker::CountDevicePacketOutcomes(Time startTime, Time stopTime) const
{
    DevOutCount_t doc;
    for (const auto& [_, data] : m_phyData)
    {
        if (data.sendTime < startTime || data.sendTime > stopTime)
        {
            continue;
        }
        auto& oc = doc[data.senderId];
        oc.sent++;
        PhyPktOutcome best = UNDER_SENSITIVITY;
        for (const auto& [_, o] : data.outcomes)
        {
            best = (o < best) ? o : best;
        }
        switch (best)
        {
        case RECEIVED:
            oc.received++;
            break;
        case INTERFERED:
            oc.interfered++;
            break;
        case LOST_BECAUSE_TX:
            oc.lostBecauseTx++;
            break;
        case NO_FREE_RECEIVERS:
            oc.noFreeReceiver++;
            break;
        case UNDER_SENSITIVITY:
            oc.underSensitivity++;
            break;
        }
    }
    return doc;
}

CustomTracker::PacketDuplication
CustomTracker::GetDuplicationStats() const
{
    PacketDuplication pd;
    auto threshold = Now() - Seconds(3);
    for (const auto& [packet, data] : m_phyData)
    {
        if (data.sendTime > threshold)
        {
            continue;
        }
        bool rec = false;
        for (const auto& [gw, o] : data.outcomes)
        {
            if (o == RECEIVED)
            {
                if (!rec)
                {
                    pd.uniqueRecv++;
                    rec = true;
                }
                pd.totalRecv++;
            }
        }
    }
    return pd;
}

CustomTracker::DevDupStats_t
CustomTracker::CountDeviceDuplicationStats(Time startTime, Time stopTime) const
{
    DevDupStats_t dds;
    for (const auto& [_, data] : m_phyData)
    {
        if (data.sendTime < startTime || data.sendTime > stopTime)
        {
            continue;
        }
        bool rec = false;
        for (const auto& [_, o] : data.outcomes)
        {
            if (o == RECEIVED)
            {
                auto& pd = dds[data.senderId];
                if (!rec)
                {
                    pd.uniqueRecv++;
                    rec = true;
                }
                pd.totalRecv++;
            }
        }
    }
    return dds;
}

CustomTracker::DevTrafStats_t
CustomTracker::CountDeviceTrafficStats(Time startTime, Time stopTime) const
{
    DevTrafStats_t dts;
    for (const auto& [packet, data] : m_phyData)
    {
        if (data.sendTime < startTime || data.sendTime > stopTime)
        {
            continue;
        }
        auto& ts = dts[data.senderId];
        ts.totalTxBytes += packet->GetSize();
        ts.totalToA += data.timeOnAir;
    }
    return dts;
}

double
CustomTracker::GetTotalDeviceEnergyConsumption(const NodeContainer& c)
{
    double totalEnergyJ = 0;
    for (auto it = c.Begin(); it < c.End(); it++)
    {
        if (auto esc = (*it)->GetObject<energy::EnergySourceContainer>(); esc)
        {
            auto demc = esc->Get(0)->FindDeviceEnergyModels("ns3::LoraRadioEnergyModel");
            if (demc.GetN() > 0)
            {
                totalEnergyJ += demc.Get(0)->GetTotalEnergyConsumption();
            }
        }
    }
    if (totalEnergyJ == 0)
    {
        NS_LOG_WARN("totalEnergyJ == 0, did you install LoraRadioEnergyModel on devices?");
    }
    return totalEnergyJ;
}

////////////////////////////
// Trace system callbacks //
////////////////////////////

void
CustomTracker::TransmissionStartCallback(Ptr<const Packet> p, uint32_t id)
{
    NS_LOG_DEBUG("PHY packet " << p << " was transmitted by device " << id);
    PhyPktStatus status = {.sendTime = Now(), .senderId = id};
    m_phyData.emplace(p, status);
    CleanupOldPackets();
}

void
CustomTracker::TransmissionStopCallback(Ptr<const Packet> p)
{
    auto& pps = m_phyData.at(p);
    pps.timeOnAir = Now() - pps.sendTime;
}

void
CustomTracker::PacketReceptionCallback(Ptr<const Packet> p, uint32_t id)
{
    NS_LOG_DEBUG("PHY packet " << p << " was successfully received at gateway " << id);
    m_phyData.at(p).outcomes.emplace(id, RECEIVED);
}

void
CustomTracker::InterferenceCallback(Ptr<const Packet> p, uint32_t id)
{
    NS_LOG_DEBUG("PHY packet " << p << " was interfered at gateway " << id);
    m_phyData.at(p).outcomes.emplace(id, INTERFERED);
}

void
CustomTracker::LostBecauseTxCallback(Ptr<const Packet> p, uint32_t id)
{
    NS_LOG_DEBUG("PHY packet " << p << " lost to concurrent transmission at gateway " << id);
    m_phyData.at(p).outcomes.emplace(id, LOST_BECAUSE_TX);
}

void
CustomTracker::NoMoreReceiversCallback(Ptr<const Packet> p, uint32_t id)
{
    NS_LOG_DEBUG("PHY packet " << p << " was lost because no more receivers at gateway " << id);
    m_phyData.at(p).outcomes.emplace(id, NO_FREE_RECEIVERS);
}

void
CustomTracker::UnderSensitivityCallback(Ptr<const Packet> p, uint32_t id)
{
    NS_LOG_DEBUG("PHY packet " << p << " was lost because under sensitivity at gateway " << id);
    m_phyData.at(p).outcomes.emplace(id, UNDER_SENSITIVITY);
}

////////////////
// Management //
////////////////

void
CustomTracker::CleanupOldPackets()
{
    if (m_oldPacketThreshold.IsStrictlyPositive() &&
        Now() >= m_lastPacketCleanup + m_oldPacketThreshold)
    {
        auto t = Now() - m_oldPacketThreshold;
        std::erase_if(m_phyData, [&t](const auto& p) { return p.second.sendTime <= t; });
        m_lastPacketCleanup = Now();
    }
}

} // namespace lorawan
} // namespace ns3
