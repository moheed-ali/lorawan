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
                          "the scheduled battery replacement). If non-zero, the duty cycle is "
                          "lowered whenever the estimated remaining time is shorter than the time "
                          "left until the target, instead of using LowBatteryThreshold",
                          TimeValue(Seconds(0)),
                          MakeTimeAccessor(&BatteryManagementComponent::m_targetLifetime),
                          MakeTimeChecker(Seconds(0)));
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
    // Always ask for battery level
    status->m_reply.needsReply = true;
    status->AddMACCommand(Create<DevStatusReq>());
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
        auto threshold = m_lowBatteryThreshold;
        if (m_targetLifetime.IsStrictlyPositive())
        {
            threshold = m_targetLifetime - Simulator::Now();
        }
        if (offEstimate < threshold && m_maxDutyCycle[devaddr] < 15)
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
