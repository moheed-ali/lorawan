/*
 * Copyright (c) 2026 University of Bologna
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Alessandro Aimi <alessandro.aimi@unibo.it>
 */

#ifndef BATTERY_MANAGEMENT_COMPONENT_H
#define BATTERY_MANAGEMENT_COMPONENT_H

#include "ns3/network-controller-components.h"

namespace ns3
{
namespace lorawan
{

/**
 * @ingroup lorawan
 *
 * End device battery management
 */
class BatteryManagementComponent : public NetworkControllerComponent
{
  public:
    /**
     *  Register this type.
     *  @return The object TypeId.
     */
    static TypeId GetTypeId();

    BatteryManagementComponent();           //!< Default constructor
    ~BatteryManagementComponent() override; //!< Destructor

    void OnReceivedPacket(Ptr<const Packet> packet,
                          Ptr<EndDeviceStatus> status,
                          Ptr<NetworkStatus> networkStatus) override;

    void BeforeSendingReply(Ptr<EndDeviceStatus> status, Ptr<NetworkStatus> networkStatus) override;

    void OnFailedReply(Ptr<EndDeviceStatus> status, Ptr<NetworkStatus> networkStatus) override;

  private:
};

} // namespace lorawan
} // namespace ns3

#endif /* BATTERY_MANAGEMENT_COMPONENT_H */
