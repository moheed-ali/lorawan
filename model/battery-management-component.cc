/*
 * Copyright (c) 2026 University of Bologna
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Alessandro Aimi <alessandro.aimi@unibo.it>
 */

#include "battery-management-component.h"

#include "ns3/log.h"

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
    static TypeId tid = TypeId("ns3::BatteryManagementComponent")
                            .SetGroupName("lorawan")
                            .AddConstructor<BatteryManagementComponent>()
                            .SetParent<NetworkControllerComponent>();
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
}

void
BatteryManagementComponent::OnFailedReply(Ptr<EndDeviceStatus> status,
                                          Ptr<NetworkStatus> networkStatus)
{
}

} // namespace lorawan
} // namespace ns3
