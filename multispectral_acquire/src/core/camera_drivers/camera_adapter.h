/**
 * Header for for camera_adapter.cpp that merges both basler_adapter.cpp and flir_adapter.cpp into a compatible object
 */
#ifndef CAMERA_ADAPTER_H
#define CAMERA_ADAPTER_H

#include <string>
#include <iostream>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "core/utils/logging_utils.h"
#include "core/utils/image_metadata.h"

/**
 * Logger of the adapter functions (initCamera(), acquireImage(), ...): the
 * node's logger once CameraAdapter::setLogger() has been called (ROS: errors
 * and warnings reach /rosout at their level), stderr before that.
 */
Logger& adapterLog();
void setAdapterLogger(std::shared_ptr<Logger> logger);

void setNodeName(const std::string& name);
std::string getName();
std::string getModelName();
std::string getType();

// External variables to control PTP behavior (set before initCamera)
extern bool force_disable_ptp;

/**
 * Time domain of the timestamps a driver publishes (header.stamp ==
 * metadata.camera_timestamp). Decided during init/beginAcquisition and fixed
 * for the lifetime of the process; the ROS node publishes it latched on
 * ~time_domain so recorders can store it next to the data.
 *   ptp_utc           camera clock PTP-locked and already on UTC; used as is.
 *   ptp_tai_corrected camera clock PTP-locked on TAI; -37 s applied.
 *   sw_calibrated     camera clock mapped to the host CLOCK_REALTIME by the
 *                     software TimestampCalibration.
 *   uncalibrated      stamps not tied to the host clock by any of the above
 *                     (dummy adapter, or no valid calibration yet).
 */
namespace time_domain {
constexpr const char* kPtpUtc          = "ptp_utc";
constexpr const char* kPtpTaiCorrected = "ptp_tai_corrected";
constexpr const char* kSwCalibrated    = "sw_calibrated";
constexpr const char* kUncalibrated    = "uncalibrated";
}
std::string getTimeDomain();

/**
 * Identity of the opened camera, for dataset traceability: the node publishes
 * it as ~device/{model,serial,firmware,sdk} and session_metadata copies it into
 * session_info.yaml (`devices`). Valid after initCamera(); empty = unknown.
 */
struct DeviceInfo {
    std::string model;     // vendor and model, as getModelName()
    std::string serial;
    std::string firmware;  // DeviceFirmwareVersion, else the device version string
    std::string sdk;       // SDK name and version of the library in use, e.g. "pylon 6.2.0.21487"
};
DeviceInfo getDeviceInfo();

/**
 * Driver options set by the node before init(). Each adapter uses the options
 * that apply to its camera and ignores the rest.
 */
struct CameraOptions {
    // Basler: acquire one frame per software trigger (pylon
    // CSoftwareTriggerConfiguration). false keeps pylon's default configuration,
    // which puts the camera in free-run (continuous) acquisition on every Open()
    // and makes ExecuteSoftwareTrigger() a no-op.
    bool software_trigger = true;

    // GigE Vision stream channel tuning, applied in initCamera() (Basler and
    // FLIR). Negative values keep what the camera/SDK negotiated.
    int64_t gev_packet_size = -1;          // GevSCPSPacketSize [bytes]
    double  gev_max_throughput_mbps = -1;  // peak stream rate; GevSCPD derived from the effective packet size
    int64_t gev_packet_delay = -1;         // raw GevSCPD [camera ticks]; overrides gev_max_throughput_mbps

    // FLIR only (Spinnaker TL stream nodemap)
    int     stream_packet_resend = -1;     // StreamPacketResendEnable: 1 on, 0 off, -1 keep
    int64_t stream_buffer_count = -1;      // StreamBufferCountManual (sets StreamBufferCountMode=Manual)
};
extern CameraOptions camera_options;

/**
 * GigE Vision stream pacing arithmetic (SDK independent).
 *
 * GevSCPSPacketSize counts the IP datagram: 20 B IP + 8 B UDP + 8 B GVSP
 * headers + payload. On the wire each packet adds 38 B (14 B Ethernet header,
 * 4 B FCS, 8 B preamble/SFD, 12 B inter-frame gap); at 1 Gbit/s a byte takes
 * 8 ns. GevSCPD is the gap inserted between consecutive packets, in camera
 * timestamp ticks (GevTimestampTickFrequency). Capping a stream at T Mbit/s:
 *     period = (P + 38) * 8 / T  [us]      gap = period - (P + 38) * 8 / 1000
 *
 * Husky: Basler and FLIR share one 1 GbE port (enp1s0) through a switch.
 *   Basler acA1600-60gc 1600x1200 YUV422Packed (2 B/px): 3 840 000 B per frame, 1 Hz
 *   FLIR A68 640x480 Mono8: 307 200 B per frame, 30 Hz (73.7 Mbit/s average)
 *   Average load with the Basler triggered: 3.84 + 9.2 = ~13 MB/s (~11 % of the
 *   link), so nothing needs capping; the only problem is burstiness.
 *   1500 B packets: 1464 B payload, 12.30 us on the wire -> Basler frame = 2623 packets
 *   8192 B jumbo:   8156 B payload, 65.84 us on the wire -> Basler frame =  471 packets
 * Unpaced, each camera sends a frame back to back at line rate: the Basler
 * holds the link for ~31-32 ms once per second and the FLIR for ~2.6 ms every
 * 33 ms, so about one FLIR frame per second collides with the Basler burst.
 * During the overlap the switch port towards the host is offered 2 Gbit/s and
 * up to a whole FLIR frame (~0.3 MB) must wait in the switch buffer; what does
 * not fit is tail-dropped -> "Image incomplete ... status 3" (missing packets).
 * The delay spreads each burst so that the two together stay below the link
 * rate. Budget used by the launch file: Basler <= 450 Mbit/s + FLIR <= 250 Mbit/s,
 * i.e. at most 70 % of the link even when both bursts overlap (no queue build-up):
 *   Basler @450, 1500 B: period 27.34 us, gap 15.04 us = 1880 ticks @125 MHz, frame 71.7 ms
 *   Basler @450, 8192 B: period 146.3 us, gap 80.47 us = 10059 ticks @125 MHz, frame 68.9 ms
 *   FLIR   @250, 1500 B: period 49.22 us, gap 36.91 us, frame 10.3 ms (31 % of 33 ms)
 *   FLIR   @250, 8192 B: period 263.4 us, gap 197.5 us, frame 10.0 ms
 * A 1 Hz Basler frame (<= 100 ms exposure + ~70 ms transfer) still completes
 * far inside its 1 s period and the 1 s RetrieveResult timeout.
 */
namespace gige {
constexpr double  kLinkMbps = 1000.0;
constexpr int64_t kWireOverheadBytes = 38;
constexpr int64_t kPacketHeaderBytes = 36;

/** Wire time of one packet at line rate [ns] */
inline double packetWireNs(int64_t packet_size)
{
    return (packet_size + kWireOverheadBytes) * 8000.0 / kLinkMbps;
}

/** GevSCPD [ticks] that caps the stream at max_mbps (0 if line rate is allowed) */
inline int64_t packetDelayTicks(int64_t packet_size, double max_mbps, int64_t tick_frequency)
{
    if (packet_size <= 0 || max_mbps <= 0 || tick_frequency <= 0 || max_mbps >= kLinkMbps) return 0;
    const double gap_ns = (packet_size + kWireOverheadBytes) * 8000.0 / max_mbps - packetWireNs(packet_size);
    return static_cast<int64_t>(gap_ns * tick_frequency / 1e9 + 0.5);
}

/** Gap between packets [ns] for a GevSCPD value */
inline double packetGapNs(int64_t delay_ticks, int64_t tick_frequency)
{
    return tick_frequency > 0 ? delay_ticks * 1e9 / tick_frequency : 0.0;
}

/** Peak stream rate on the wire [Mbit/s] for a packet size and GevSCPD */
inline double peakThroughputMbps(int64_t packet_size, int64_t delay_ticks, int64_t tick_frequency)
{
    const double period_ns = packetWireNs(packet_size) + packetGapNs(delay_ticks, tick_frequency);
    return period_ns > 0 ? (packet_size + kWireOverheadBytes) * 8000.0 / period_ns : 0.0;
}

/** Time to send one frame of payload_bytes [ms] */
inline double frameTransferMs(int64_t payload_bytes, int64_t packet_size, int64_t delay_ticks, int64_t tick_frequency)
{
    if (packet_size <= kPacketHeaderBytes || payload_bytes <= 0) return 0.0;
    const int64_t packets = (payload_bytes + packet_size - kPacketHeaderBytes - 1) / (packet_size - kPacketHeaderBytes);
    return packets * (packetWireNs(packet_size) + packetGapNs(delay_ticks, tick_frequency)) / 1e6;
}
}

bool initCamera(int frame_rate, std::string camera_ip);
bool beginAcquisition();
bool endAcquisition();
bool acquireImage(cv::Mat& image, ImageMetadata& metadata);
bool closeCamera();

class CameraAdapter {
protected:
    std::shared_ptr<Logger> logger_;

    long captured_images = 0;
    double frame_rate = 1.0;

    std::string img_path = "";
    std::mutex camera_mutex; // Avoid deinitialization while grabbing image

    std::string camera_ip;
    std::string camera_info_cfg;

    std::string dataset_name;

public:
    ~CameraAdapter(void);
    bool init(int frame_rate);
    bool init_store_folder(std::string output_dataset_path);
    bool grabImage(cv::Mat& curr_image, ImageMetadata& metadata);
    bool changeFrameRate(int frame_rate);
    
    int getFrameRate() const { return frame_rate; }

    void setLogger(std::shared_ptr<Logger> logger) { logger_ = logger; setAdapterLogger(logger); }

};

#endif //CAMERA_ADAPTER_H