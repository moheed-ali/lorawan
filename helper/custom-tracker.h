/*
 * Copyright (c) 2026 University of Bologna
 *
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * Author: Alessandro Aimi <alessandro.aimi@unibo.it>
 */

#ifndef CUSTOM_TRACKER_H
#define CUSTOM_TRACKER_H

#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/nstime.h"
#include "ns3/packet.h"

#include <ctime>
#include <map>

namespace ns3
{
namespace lorawan
{

/**
 * \ingroup lorawan
 *
 * Tracks and stores packets sent in the simulation and provides aggregation functionality
 */
class CustomTracker
{
    enum PhyPktOutcome
    {
        RECEIVED = 1,
        INTERFERED,
        LOST_BECAUSE_TX,
        NO_FREE_RECEIVERS,
        UNDER_SENSITIVITY,
    };

    using PhyPktRxs_t = std::unordered_map<uint32_t, PhyPktOutcome>;

    /**
     * \ingroup lorawan
     *
     * Stores PHY-layer uplink packet metrics of sender/receivers.
     */
    struct PhyPktStatus
    {
        Time sendTime;        //!< Timestamp of pkt radio tx start
        uint32_t senderId;    //!< Node id of the packet sender
        Time timeOnAir;       //!< Packet transmission duration
        PhyPktRxs_t outcomes; //!< Reception outcome of this pkt at the end
                              //!< of the tx, mapped by gateway's node id
    };

    /**
     * \ingroup lorawan
     *
     * Stores counters for packet outcomes.
     */
    struct OutcomeCounter
    {
        uint32_t sent = 0;             //!< Total packets sent
        uint32_t received = 0;         //!< Total packets received
        uint32_t interfered = 0;       //!< Total packets lost to interference
        uint32_t lostBecauseTx = 0;    //!< Total packets lost to downlink transmission
        uint32_t noFreeReceiver = 0;   //!< Total packets lost to lack of free receivers
        uint32_t underSensitivity = 0; //!< Total packets lost for being out of range

        OutcomeCounter& operator+=(const OutcomeCounter& oc);
        std::string to_csv_line() const;
    };

    /**
     * \ingroup lorawan
     *
     * Stores total counters for packet duplication metric.
     */
    struct PacketDuplication
    {
        uint64_t totalRecv = 0;  //!< Total packet receptions by gateways
        uint64_t uniqueRecv = 0; //!< Total unique packets received

        PacketDuplication& operator+=(const PacketDuplication& pd);
        double avg() const;
    };

    /**
     * \ingroup lorawan
     *
     * Stores total counters for traffic statistics.
     */
    struct TrafficStats
    {
        uint64_t totalTxBytes = 0; //!< Total bytes transmitted
        Time totalToA = Time(0);   //!< Total time spent transmitting

        TrafficStats& operator+=(const TrafficStats& ts);
    };

    /**
     * \ingroup lorawan
     *
     * Stores total counters for all metrics traced over time.
     */
    struct TracedMetrics
    {
        OutcomeCounter outcomes;       //!< Track all simulation outcomes over time
        PacketDuplication duplication; //!< Track all packet duplications over time
    };

    using Allocation_t = std::map<uint8_t, std::map<uint8_t, double>>;

  public:
    CustomTracker();  //!< Default constructor
    ~CustomTracker(); //!< Destructor

    /**
     * Connect PHY layer trace sources for uplink packet reception.
     *
     * \param c Container of LoraNetDevice objects to connect.
     */
    void ConnectUplinkPhyTraces(NetDeviceContainer c);

    ////////////////////////
    // Printing functions //
    ////////////////////////

    void EnablePeriodicPrintingOfDeviceMetrics(NodeContainer endDevices,
                                               const std::string& filename,
                                               Time interval);

    /**
     * Print network's total packet reception outcomes to a file.
     *
     * \see CountTotalPacketOutcomes for more details.
     *
     * \param filename A string containing the path to the output file.
     */
    void PrintTotalPacketOutcomes(std::string&& filename);

    /**
     * Print network's packet duplication statistics to a file.
     *
     * \see CountDuplicationStatistics for more details.
     *
     * \param filename A string containing the path to the output file.
     */
    void PrintTotalDuplicationStatistics(std::string&& filename);

    /**
     * Print total energy consumed by end devices up to now.
     *
     * \see GetTotalDeviceEnergyConsumption for more details.
     *
     * \param filename A string containing the path to the output file.
     * \param c Container for the end device nodes to be considered.
     */
    static void PrintTotalDeviceEnergyConsumption(std::string&& filename, const NodeContainer& c);

    /**
     * Print SF and transmission power allocation of devices.
     *
     * \param allocation Parameter allocation to devices.
     * \param filename A string containing the path to the output file.
     * \param ss A string stream for printing to standard output.
     */
    static void PrintTxParamAllocationShares(const Allocation_t& allocation,
                                             std::string filename,
                                             std::stringstream& ss);

    /**
     * Periodically prints the simulation time to the standard output.
     *
     * \param interval The time period of the interval.
     */
    void EnableSimulationTimePrinting(Time interval);

    /**
     * Manage memory usage by discarding old packets crossing a certain age threshold.
     *
     * \param oldPacketThreshold The time threshold to flag a packet for deletion.
     */
    void EnableOldDataCleanup(Time oldPacketThreshold);

  private:
    using DevOutCount_t = std::unordered_map<uint32_t, OutcomeCounter>;
    using DevDupStats_t = std::unordered_map<uint32_t, PacketDuplication>;
    using DevTrafStats_t = std::unordered_map<uint32_t, TrafficStats>;

    ///////////////////////////////
    // Packet counting functions //
    ///////////////////////////////

    /**
     * Count packet reception outcomes of the network to evaluate PHY layer performance and returns
     * them as a fixed-size array. For each packet stored in this class, we select one outcome over
     * all receivers and add it to the respective counter. Packets sent less than 2 seconds from the
     * current simulation time are not considered because they may have an incomplete set of
     * outcomes.
     *
     * Outcome priority at receiver gw (i.e., if outcome matches, subsequent checks are skipped):
     * - UNDER_SENSITIVITY: gw was set to listen to the right freq and polarity, but the incoming Tx
     * was under sensitivity for the receiver,
     * - NO_MORE_RECEIVERS: gw was in-range of the incoming Tx, but at the time all its reception
     * paths were already locked on different rxs,
     * - LOST_BECAUSE_TX: gw could have locked a reception path to the incoming Tx but at the time
     * was itself in tx mode,
     * - INTERFERED: gw was able to lock onto the incoming Tx, but collisions caused pkt to be lost
     * due to corrupted reception,
     * - RECEIVED
     *
     * Multi-gw packet-loss-cause aggregation criteria/priority:
     * - UNDER_SENSITIVITY: all gws were out of range
     * - NO_FREE_RECEIVERS: there was at least 1 gw in range and listening on the right freq. and
     * polarity. All such gws were busy on other Rxs
     * - LOST_BECAUSE_TX: there was at least 1 gw that could have locked to the incoming Tx. All of
     * such gws were transmitting.
     * - INTERFERED: there was at least 1 gw that locked onto the incoming Tx. All such gws lost the
     * pkt to collisions.
     * - RECEIVED
     *
     * \return The array of counters for each possible outcome.
     */
    OutcomeCounter CountPacketOutcomes() const;

    /**
     * Collect per-device packet reception outcomes over a time frame.
     *
     * @see CountPacketOutcomes
     *
     * @param startTime Beginning of the time window
     * @param stopTime End of the time window
     * @return Map by NodeId of device OutcomeCounters
     */
    DevOutCount_t CountDevicePacketOutcomes(Time startTime, Time stopTime) const;

    /**
     * Collect counters for computing the packet duplication index: total number packet receptions
     * divided by the number of unique packets sent (Each packet will contribute by the amount of
     * its RECEIVED outcomes. \see PrintTotalPacketOutcomes.) Packets sent less than 2 seconds from
     * the current simulation time are not considered because they may have an incomplete set of
     * outcomes.
     *
     * \return A struct with the necessary counters to compute the metric.
     */
    PacketDuplication GetDuplicationStats() const;

    /**
     * Collect per-device packet duplication index counters over a time frame.
     *
     * @see GetDuplicationStats
     *
     * @param startTime TBeginning of the time window
     * @param stopTime End of the time window
     * @return Map by NodeId of device PacketDuplication
     */
    DevDupStats_t CountDeviceDuplicationStats(Time startTime, Time stopTime) const;

    /**
     * Collect per-device traffic stats counters over a time frame,
     * namely total transmitted bytes and total time-on-air.
     *
     * @param startTime TBeginning of the time window
     * @param stopTime End of the time window
     * @return Map by NodeId of device TrafficStats
     */
    DevTrafStats_t CountDeviceTrafficStats(Time startTime, Time stopTime) const;

    /**
     *  Compute total energy [J] consumed by end devices up to now.
     *
     * \param c Container for the end device nodes to be considered.
     * \return Total energy consumption in Joules
     */
    static double GetTotalDeviceEnergyConsumption(const NodeContainer& c);

    ///////////////////////////
    // PHY layer trace sinks //
    ///////////////////////////

    // Packet transmission by end devices

    /**
     * Trace a packet TX start by the PHY layer of an end device.
     *
     * \param p The packet being transmitted.
     * \param id Id of end device transmitting the packet.
     */
    void TransmissionStartCallback(Ptr<const Packet> p, uint32_t id);

    /**
     * Trace a packet TX conclusion by the PHY layer of an end device.
     *
     * \param p The packet being transmitted.
     * \param id Id of end device transmitting the packet.
     */
    void TransmissionStopCallback(Ptr<const Packet> p);

    // Packet reception outcome at gateways

    /**
     * Trace a correct packet RX by the PHY layer of a gateway.
     *
     * \param p The packet being received.
     * \param id Id of the gateway receiving the packet.
     */
    void PacketReceptionCallback(Ptr<const Packet> p, uint32_t id);
    /**
     * Trace a gateway packet loss caused by interference.
     *
     * \param p The packet being lost.
     * \param id Id of the gateway losing the packet.
     */
    void InterferenceCallback(Ptr<const Packet> p, uint32_t id);
    /**
     * Trace a gateway packet loss caused by concurrent downlink transmission.
     *
     * \param p The packet being lost.
     * \param id Id of the gateway losing the packet.
     */
    void LostBecauseTxCallback(Ptr<const Packet> p, uint32_t id);
    /**
     * Trace a gateway packet loss caused by lack of free reception paths.
     *
     * \param p The packet being lost.
     * \param id Id of the gateway losing the packet.
     */
    void NoMoreReceiversCallback(Ptr<const Packet> p, uint32_t id);
    /**
     * Trace a gateway packet loss caused by signal strength under sensitivity.
     *
     * \param p The packet being lost.
     * \param id Id of the gateway losing the packet.
     */
    void UnderSensitivityCallback(Ptr<const Packet> p, uint32_t id);

    ////////////////
    // Management //
    ////////////////

    /**
     * If the class threshold has expired since last cleanup, drop older packets.
     */
    void CleanupOldPackets();

    std::unordered_map<Ptr<const Packet>, PhyPktStatus>
        m_phyData; //!< Packet map of PHY layer metrics

    TracedMetrics m_metrics; //!< Counters for metrics traced over time

    Time m_oldPacketThreshold; //!< Threshold for old packet deletion flagging and periodicity

    Time m_lastPacketCleanup; //!< Store Time of last call to CleanupOldPackets
    time_t m_lastTimePrint;   //!< Store timestamp of last simulation time print to stdout
};

} // namespace lorawan
} // namespace ns3

#endif /* CUSTOM_TRACKER_H */
