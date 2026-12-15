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

#include <unordered_set>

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

    std::unordered_set<uint32_t> m_managedDevices;

  private:
    bool UpdateBatteryInformation(const Ptr<const EndDeviceStatus>& status);

    /**
     * Battery management used when a target lifetime is set: periodic battery polling, drain
     * rate measured since the last applied duty-cycle change, and a duty-cycle limit computed
     * from the device's measured airtime so that the battery lasts until the target. The limit
     * can be both tightened and relaxed.
     *
     * @param status The status of the end device the reply is for.
     */
    void TargetLifetimeControl(Ptr<EndDeviceStatus> status);

    /**
     * Add a DevStatusReq to the reply unless a battery report was received less than
     * m_statusRequestInterval ago.
     *
     * @param status The status of the end device the reply is for.
     */
    void RequestStatusIfDue(Ptr<EndDeviceStatus> status);

    /** Measurement reference: state when the current duty-cycle regime started. */
    struct Reference
    {
        bool valid{false}; //!< Whether the reference has been taken
        Time time;         //!< Time of the battery report
        double level{0};   //!< Battery level (fraction) reported
        uint16_t fCnt{0};  //!< Frame counter of the uplink carrying the report
    };

    std::unordered_map<uint32_t, Time> m_lastUpdate;
    std::unordered_map<uint32_t, double> m_batteryLevel;
    std::unordered_map<uint32_t, double> m_dischargeRate;
    std::unordered_map<uint32_t, uint8_t> m_maxDutyCycle;

    std::unordered_map<uint32_t, Time> m_lastStatusAnswer; //!< Last battery report received
    std::unordered_map<uint32_t, Reference> m_reference;   //!< Measurement reference
    std::unordered_map<uint32_t, bool> m_dutyCyclePending; //!< DutyCycleReq not yet acknowledged

    Time m_lowBatteryThreshold;
    uint8_t m_initialMaxDutyCycle;
    Time m_targetLifetime;        //!< Target lifetime (0 = use m_lowBatteryThreshold)
    Time m_statusRequestInterval; //!< Time after a report before the next DevStatusReq
    uint32_t m_minLevelDrop;      //!< Battery steps (1/253) needed before deciding
    double m_safetyMargin;        //!< Extra drain-rate margin when sizing the duty cycle
    double m_relaxThreshold;      //!< Relax the limit when the needed reduction is below this
    double m_minUsableLevel;      //!< Battery level at which the device stops working
};

} // namespace lorawan
} // namespace ns3

#endif /* BATTERY_MANAGEMENT_COMPONENT_H */
