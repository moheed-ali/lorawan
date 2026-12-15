/*
 * Copyright (c) 2026 University of Bologna
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Alessandro Aimi <alessandro.aimi@unibo.it>
 */

#include "battery-management-component.h"

#include "ns3/end-device-lorawan-mac.h"
#include "ns3/end-device-status.h"
#include "ns3/log.h"
#include "ns3/lora-phy.h"
#include "ns3/simulator.h"

namespace ns3
{
namespace lorawan
{

////////////////////////////////////////
// LinkAdrRequest commands management //
////////////////////////////////////////

NS_LOG_COMPONENT_DEFINE("BatteryManagementComponent");

NS_OBJECT_ENSURE_REGISTERED(BatteryManagementComponent);

TypeId
BatteryManagementComponent::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::BatteryManagementComponent")
            .SetGroupName("lorawan")
            .AddConstructor<BatteryManagementComponent>()
            .SetParent<NetworkControllerComponent>()
            .AddAttribute("LowBatteryThreshold",
                          "Threshold for lowering the duty cycle, evaluated on "
                          "estimated remaining time with current discharge rate",
                          TimeValue(Days(7)),
                          MakeTimeAccessor(&BatteryManagementComponent::m_lowBatteryThreshold),
                          MakeTimeChecker(Seconds(10)))
            .AddAttribute("InitialMaxDutyCycle",
                          "Initial value of the LoRaWAN MaxDutyCycle parameter, "
                          "used as starting point for battery optimization (first sent)",
                          UintegerValue(7), // EU: 7 is first val < 1%
                          MakeUintegerAccessor(&BatteryManagementComponent::m_initialMaxDutyCycle),
                          MakeUintegerChecker<uint8_t>(1, 15))
            .AddAttribute("TargetLifetime",
                          "Target battery lifetime, counted from the start of the simulation (e.g., "
                          "the scheduled battery replacement). If non-zero, the target-lifetime "
                          "controller is used instead of LowBatteryThreshold/InitialMaxDutyCycle",
                          TimeValue(Seconds(0)),
                          MakeTimeAccessor(&BatteryManagementComponent::m_targetLifetime),
                          MakeTimeChecker(Seconds(0)))
            .AddAttribute("StatusRequestInterval",
                          "Time after a battery report (DevStatusAns) before the next DevStatusReq "
                          "to the same device; until a report arrives, every reply carries a "
                          "DevStatusReq (0 = request with every reply)",
                          TimeValue(Seconds(0)),
                          MakeTimeAccessor(&BatteryManagementComponent::m_statusRequestInterval),
                          MakeTimeChecker(Seconds(0)))
            .AddAttribute("MinLevelDrop",
                          "Target-lifetime controller: battery steps (1/253 each) the level must "
                          "drop since the last duty-cycle change before the drain rate is used",
                          UintegerValue(3),
                          MakeUintegerAccessor(&BatteryManagementComponent::m_minLevelDrop),
                          MakeUintegerChecker<uint32_t>(1))
            .AddAttribute("SafetyMargin",
                          "Target-lifetime controller: relative margin added to the measured "
                          "drain rate when sizing the duty cycle",
                          DoubleValue(0.1),
                          MakeDoubleAccessor(&BatteryManagementComponent::m_safetyMargin),
                          MakeDoubleChecker<double>(0))
            .AddAttribute("RelaxThreshold",
                          "Target-lifetime controller: the limit is relaxed when the device "
                          "drains slower than this fraction of the sustainable rate",
                          DoubleValue(0.5),
                          MakeDoubleAccessor(&BatteryManagementComponent::m_relaxThreshold),
                          MakeDoubleChecker<double>(0, 1))
            .AddAttribute("MinUsableLevel",
                          "Target-lifetime controller: battery level (fraction) at which the "
                          "device is assumed to stop working",
                          DoubleValue(0.01),
                          MakeDoubleAccessor(&BatteryManagementComponent::m_minUsableLevel),
                          MakeDoubleChecker<double>(0, 1));
    return tid;
}

BatteryManagementComponent::BatteryManagementComponent()
{
}

BatteryManagementComponent::~BatteryManagementComponent()
{
}

void
BatteryManagementComponent::OnReceivedPacket(Ptr<const Packet> packet,
                                             Ptr<EndDeviceStatus> status,
                                             Ptr<NetworkStatus> networkStatus)
{
}

void
BatteryManagementComponent::BeforeSendingReply(Ptr<EndDeviceStatus> status,
                                               Ptr<NetworkStatus> networkStatus)
{
    auto devaddr = status->m_endDeviceAddress.Get();
    if (!m_managedDevices.count(devaddr))
    {
        return;
    }
    if (m_targetLifetime.IsStrictlyPositive())
    {
        TargetLifetimeControl(status);
        return;
    }
    RequestStatusIfDue(status);
    // Evaluate battery saving
    auto fresh = UpdateBatteryInformation(status);
    if (fresh && m_dischargeRate.count(devaddr) && m_dischargeRate[devaddr] > 0)
    {
        auto level = m_batteryLevel[devaddr];
        auto rate = m_dischargeRate[devaddr];
        auto offEstimate = Seconds(level / rate);
        NS_LOG_DEBUG("devaddr=" << devaddr << ", batteryLevel=" << m_batteryLevel[devaddr]
                                << "%, dischargeRate=" << m_dischargeRate[devaddr]
                                << "Hz, offEstimate=" << offEstimate.As(Time::D));
        if (offEstimate < m_lowBatteryThreshold && m_maxDutyCycle[devaddr] < 15)
        {
            m_maxDutyCycle[devaddr] += (m_maxDutyCycle[devaddr]) ? 1 : m_initialMaxDutyCycle;
            auto dcr = Create<DutyCycleReq>(m_maxDutyCycle[devaddr]);
            NS_LOG_DEBUG("Scheduling " << *dcr);
            status->AddMACCommand(dcr);
        }
    }
}

void
BatteryManagementComponent::OnFailedReply(Ptr<EndDeviceStatus> status,
                                          Ptr<NetworkStatus> networkStatus)
{
}

void
BatteryManagementComponent::RequestStatusIfDue(Ptr<EndDeviceStatus> status)
{
    auto devaddr = status->m_endDeviceAddress.Get();
    auto now = Simulator::Now();
    if (auto it = m_lastStatusAnswer.find(devaddr);
        it != m_lastStatusAnswer.end() && now - it->second < m_statusRequestInterval)
    {
        return;
    }
    status->m_reply.needsReply = true;
    status->AddMACCommand(Create<DevStatusReq>());
}

void
BatteryManagementComponent::TargetLifetimeControl(Ptr<EndDeviceStatus> status)
{
    auto devaddr = status->m_endDeviceAddress.Get();
    auto now = Simulator::Now();

    // Read the answers carried by the uplink this reply is for
    auto packet = status->GetLastPacketReceivedFromDevice()->Copy();
    const auto phyPayloadSize = packet->GetSize();
    LorawanMacHeader mHdr;
    packet->RemoveHeader(mHdr);
    LoraFrameHeader fHdr;
    fHdr.SetAsUplink();
    packet->RemoveHeader(fHdr);
    bool fresh = false;
    double level = 0;
    for (const auto& c : fHdr.GetCommands())
    {
        if (c->GetCommandType() == MacCommandType::DUTY_CYCLE_ANS && m_dutyCyclePending[devaddr])
        {
            // New regime starts now: restart the drain measurement from the next report
            m_dutyCyclePending[devaddr] = false;
            m_reference[devaddr].valid = false;
            NS_LOG_DEBUG("devaddr=" << devaddr << " acknowledged MaxDutyCycle="
                                    << unsigned(m_maxDutyCycle[devaddr]));
        }
        else if (c->GetCommandType() == MacCommandType::DEV_STATUS_ANS)
        {
            auto battery = DynamicCast<DevStatusAns>(c)->GetBattery();
            if (battery != 0 && battery != 255) // 0: external power, 255: cannot measure
            {
                fresh = true;
                level = (battery - 1.0) / 253.0;
                m_lastStatusAnswer[devaddr] = now;
            }
        }
    }

    RequestStatusIfDue(status);

    // Keep sending an unacknowledged limit (the downlink may have been lost)
    if (m_dutyCyclePending[devaddr])
    {
        status->m_reply.needsReply = true;
        status->AddMACCommand(Create<DutyCycleReq>(m_maxDutyCycle[devaddr]));
        return;
    }

    auto remaining = m_targetLifetime - now;
    if (!fresh || !remaining.IsStrictlyPositive())
    {
        return;
    }

    auto& ref = m_reference[devaddr];
    if (!ref.valid)
    {
        ref = {true, now, level, fHdr.GetFCnt()};
        return;
    }
    const double drop = ref.level - level;
    const uint16_t uplinks = fHdr.GetFCnt() - ref.fCnt; // modulo 2^16
    if (drop < m_minLevelDrop / 253.0 - 1e-9 || uplinks == 0)
    {
        return; // not enough information yet
    }

    // Measured drain rate vs the rate that empties the battery exactly at the target
    const double elapsedS = (now - ref.time).GetSeconds();
    const double rate = drop / elapsedS;
    const double sustainableRate = std::max(level - m_minUsableLevel, 0.0) / remaining.GetSeconds();
    const double factor =
        sustainableRate > 0 ? rate * (1 + m_safetyMargin) / sustainableRate : 1e9;

    // Duty cycle the device currently uses, from its airtime and uplink interval
    LoraTxParameters txParams;
    txParams.spreadingFactor = status->GetFirstReceiveWindowSpreadingFactor();
    txParams.lowDataRateOptimize = txParams.spreadingFactor >= 11;
    const double airtimeS = LoraPhy::GetTimeOnAir(phyPayloadSize, txParams).GetSeconds();
    const double dutyCycle = airtimeS / (elapsedS / uplinks);

    NS_LOG_DEBUG("devaddr=" << devaddr << ", level=" << level * 100 << "%, rate="
                            << rate * 100 * 86400 << "%/d, sustainable="
                            << sustainableRate * 100 * 86400 << "%/d, factor=" << factor
                            << ", dutyCycle=" << dutyCycle);

    if (factor > 1 || factor < m_relaxThreshold)
    {
        // Smallest MaxDutyCycle exponent N whose limit 1/2^N is at most dutyCycle/factor
        const double wanted = std::min(dutyCycle / factor, 1.0);
        const auto n = static_cast<uint8_t>(std::clamp(std::ceil(-std::log2(wanted)), 0.0, 15.0));
        if (n != m_maxDutyCycle[devaddr])
        {
            m_maxDutyCycle[devaddr] = n;
            m_dutyCyclePending[devaddr] = true;
            status->m_reply.needsReply = true;
            auto dcr = Create<DutyCycleReq>(n);
            NS_LOG_DEBUG("Scheduling " << *dcr << " for devaddr=" << devaddr);
            status->AddMACCommand(dcr);
        }
        else
        {
            // Limit already right: measure the next interval from here
            ref = {true, now, level, fHdr.GetFCnt()};
        }
    }
}

bool
BatteryManagementComponent::UpdateBatteryInformation(const Ptr<const EndDeviceStatus>& status)
{
    auto packet = status->GetLastPacketReceivedFromDevice()->Copy();
    LorawanMacHeader mHdr;
    packet->RemoveHeader(mHdr);
    LoraFrameHeader fHdr;
    fHdr.SetAsUplink();
    packet->RemoveHeader(fHdr);
    for (const auto& c : fHdr.GetCommands())
    {
        if (c->GetCommandType() == MacCommandType::DEV_STATUS_ANS)
        {
            auto now = Simulator::Now();
            auto devaddr = fHdr.GetAddress().Get();
            double level = DynamicCast<DevStatusAns>(c)->GetBattery();
            NS_ABORT_MSG_IF(!level || level == 255, "Battery couldn't be measured");
            level = (level - 1.0) / 253.0;
            if (m_lastUpdate.count(devaddr))
            {
                auto levelDelta = m_batteryLevel[devaddr] - level;
                auto timeDelta = (now - m_lastUpdate[devaddr]).GetSeconds();
                m_dischargeRate[devaddr] = levelDelta / timeDelta;
            }
            m_batteryLevel[devaddr] = level;
            m_lastUpdate[devaddr] = now;
            return true;
        }
    }
    return false;
}

} // namespace lorawan
} // namespace ns3
