/**
 * This file is a wrapper of Basler API for GeniCam camera acA 1600-60gc, exposes a common API to be wrapped into a
 * ROS node.
 */
#include <memory>
#include <thread>
#include <chrono>
#include <cmath>
#include <deque>
#include <algorithm>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>

// Basler API
#include <pylon/PylonIncludes.h>
#include <pylon/BaslerUniversalInstantCamera.h>
#include <pylon/PylonVersionInfo.h>

#include "camera_adapter.h"
#include "core/utils/image_metadata.h"
#include "core/utils/timestamp_calibration.h"

// Check if available and readable and writable; and combinations of them
// These macros FAIL the function if the node is not available (for CRITICAL settings)
#define CHECK_A(node){if (!IsAvailable(node)) \
{ \
    std::cout << "[BaslerAdapter::"<<getName()<<"::"<< __func__ << "] " << #node << " is not available." << std::endl; \
    return false; \
}}
#define CHECK_R(node){if (!IsReadable(node)) \
{ \
    std::cout << "[BaslerAdapter::"<<getName()<<"::"<< __func__ << "] " << #node << " is not readable." << std::endl; \
    return false; \
}}
#define CHECK_W(node){if (!IsWritable(node)) \
{ \
    std::cout << "[BaslerAdapter::"<<getName()<<"::"<< __func__ << "] " << #node << " is not writable." << std::endl; \
    return false; \
}}
#define CHECK_AR(node) {CHECK_A(node); CHECK_R(node); }
#define CHECK_AW(node) {CHECK_A(node); CHECK_W(node); }
#define CHECK_ARW(node) {CHECK_A(node); CHECK_R(node); CHECK_W(node); }

// Optional checks - just warn and continue (for NON-CRITICAL settings)
#define TRY_CONFIG(node) \
    if (!IsAvailable(node)) { \
        std::cout << "[BaslerAdapter::"<<getName()<<"::"<< __func__ << "] " << #node << " not available (skipping)." << std::endl; \
    } else if (!IsWritable(node)) { \
        std::cout << "[BaslerAdapter::"<<getName()<<"::"<< __func__ << "] " << #node << " not writable (skipping)." << std::endl; \
    } else

#define CHECK_POINTER(pointer){if (!pointer) \
{ \
    std::cout << "[BaslerAdapter::"<<getName()<<"::"<< __func__ << "] " << #pointer << " is not available." << std::endl; \
    return false; \
}}

// Reference to basler camera to be handled
std::unique_ptr<Pylon::CBaslerUniversalInstantCamera> pBasler;
std::string camera_name = "Default:acA1600-60gc";  // Display name (usually ROS node name)
std::string model_name = "Unknown";  // Camera model name
int64_t tick_frequency = 1000000; // ticks per second default 1 MHz
bool ptp_supported = false;
bool force_disable_ptp = false;  // Set true to force manual calibration even if PTP available
int64_t max_exposure_time = 100000; // in microseconds (100 ms cap to limit motion blur; docs/camera_drivers.md)
// Ceiling of the auto gain, in the camera's raw units of GainSelector All
// (acA1600-60gc: 0..95, analog + digital). 95 = no ceiling: at night a lower one
// only darkens what is lit, the unlit areas hold no signal (docs/camera_drivers.md).
int64_t max_gain_raw = 95;
bool pylon_initialized = false;      // PylonInitialize() called and not yet terminated

// Driver-side grab counters for [STREAM-STATS]
uint64_t g_frames_ok = 0, g_grab_timeouts = 0, g_grab_failed = 0, g_grab_errors = 0;

// PTP (cameras with GevIEEE1588 only; the acA1600-60gc has none): the camera
// clock is used only if a probe frame agrees with the host clock (UTC, or TAI
// = UTC + 37 s, corrected) within kPtpMaxResidualNs, see probePtpTimescale().
std::string g_time_domain = time_domain::kUncalibrated;
int64_t g_ptp_correction_ns = 0;
constexpr int64_t kUtcTaiOffsetNs = 37LL * 1000000000LL;
constexpr int64_t kPtpMaxResidualNs = 500LL * 1000000LL;  // well inside the handler's 1 s stamp guard

// Global variable to store calibration
TimestampCalibration g_calibration;

/**
 * @brief Set the display name for the camera (typically the ROS node name)
 */
void setNodeName(const std::string& name)
{
    camera_name = name;
}

/**
 * @brief Get name of the camera for logging purposes (returns node name if set, model otherwise)
 */
std::string getName()
{
    // Update model name if camera available
    model_name = getModelName();
    
    // Return node name if set, otherwise model name
    if(camera_name == "Default:acA1600-60gc" && model_name != "Unknown")
    {
        return std::string("Basler ") + model_name;
    }
    return camera_name;
}

/**
 * @brief Get the camera model name
 */
std::string getModelName()
{
    if(pBasler)
    {
        model_name = std::string("Basler ") + std::string(pBasler->GetDeviceInfo().GetModelName());
    }
    return model_name;
}

/**
 * @brief Return image type to store it correctly
 */
std::string getType()
{
    return "visible";
}

/**
 * @brief Time domain of the published stamps (see camera_adapter.h)
 */
std::string getTimeDomain()
{
    if (ptp_supported) return g_time_domain;  // set by probePtpTimescale()
    return g_calibration.initialized ? time_domain::kSwCalibrated : time_domain::kUncalibrated;
}

/**
 * @brief Identity of the opened camera (see camera_adapter.h)
 */
DeviceInfo getDeviceInfo()
{
    DeviceInfo info;
    try
    {
        const Pylon::VersionInfo pylon;  // version of the pylon runtime in use
        info.sdk = "pylon " + std::to_string(pylon.getMajor()) + "." + std::to_string(pylon.getMinor()) + "."
                 + std::to_string(pylon.getSubminor()) + "." + std::to_string(pylon.getBuild());
        if (pBasler)
        {
            const Pylon::CDeviceInfo& device = pBasler->GetDeviceInfo();
            info.model = getModelName();
            info.serial = std::string(device.GetSerialNumber());
            info.firmware = std::string(Pylon::CStringParameter(pBasler->GetNodeMap(), "DeviceFirmwareVersion")
                                            .GetValueOrDefault(device.GetDeviceVersion()));
        }
    }
    catch (const Pylon::GenericException& e)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::getDeviceInfo] Pylon exception: " << e.GetDescription();
    }
    return info;
}

/**
 * @brief Log TriggerMode/TriggerSource for every trigger selector and the
 *        acquisition mode, i.e. what the camera will really do on a trigger.
 * @return true if FrameStart (or the legacy AcquisitionStart) is in software trigger mode
 */
static bool logTriggerConfiguration()
{
    bool software_triggered = false;
    Pylon::CEnumParameter selector(pBasler->GetNodeMap(), "TriggerSelector");
    Pylon::String_t selected;
    try
    {
        GenApi::INodeMap& nodemap = pBasler->GetNodeMap();
        Pylon::CEnumParameter mode(nodemap, "TriggerMode");
        Pylon::CEnumParameter source(nodemap, "TriggerSource");
        selected = selector.GetValue();
        Pylon::StringList_t selectors;
        selector.GetSettableValues(selectors);
        for (const auto& name : selectors)
        {
            selector.SetValue(name);
            const Pylon::String_t mode_value = mode.ToStringOrDefault("n/a");
            const Pylon::String_t source_value = source.ToStringOrDefault("n/a");
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] TriggerSelector=" << name
                      << ": TriggerMode=" << mode_value << ", TriggerSource=" << source_value << std::endl;
            if (name == selected && mode_value == "On" && source_value == "Software")
                software_triggered = true;
        }
        selector.SetValue(selected);
        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Active TriggerSelector=" << selected
                  << ", AcquisitionMode=" << Pylon::CEnumParameter(nodemap, "AcquisitionMode").ToStringOrDefault("n/a") << std::endl;
    }
    catch (const Pylon::GenericException &e)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::initCamera] Could not read back the trigger configuration: " << e.GetDescription();
        // ExecuteSoftwareTrigger() acts on the selected trigger: never leave
        // another selector (e.g. AcquisitionStart) selected.
        if (!selected.empty()) selector.TrySetValue(selected);
    }
    return software_triggered;
}

/**
 * @brief Issue one software trigger and wait for the frame it produces.
 *
 * Each frame answers exactly one trigger. A frame that only arrives after its
 * RetrieveResult() timed out would otherwise be handed out for the NEXT
 * trigger, and from then on every trigger would get the previous trigger's
 * frame: a permanent one-frame lag between the host reference and the
 * exposure. Results already waiting in the output queue are therefore
 * discarded before triggering. In free-run mode (software_trigger=false) the
 * queue holds the newest frame by design and is left alone.
 *
 * @param result receives the grab result
 * @param timeout_ms RetrieveResult timeout; 1000 ms covers the longest
 *        exposure (100 ms auto exposure cap) plus the paced transfer (~70 ms)
 * @param timeout_handling throw or return on timeout
 * @param pc_trigger receives the host time right before the trigger
 * @return true if a result was retrieved (check GrabSucceeded())
 */
static bool triggerAndRetrieve(Pylon::CGrabResultPtr& result, unsigned int timeout_ms,
                               Pylon::ETimeoutHandling timeout_handling,
                               std::chrono::system_clock::time_point& pc_trigger)
{
    if (camera_options.software_trigger)
    {
        Pylon::CGrabResultPtr stale;
        int discarded = 0;
        while (discarded < 16 && pBasler->RetrieveResult(0, stale, Pylon::TimeoutHandling_Return))
            ++discarded;
        if (discarded > 0)
            adapterLog().warn_stream() << "[BaslerAdapter::"<<getName()<<"::triggerAndRetrieve] Discarded " << discarded
                      << " late frame(s) of a previous trigger.";
    }
    pc_trigger = std::chrono::system_clock::now();
    pBasler->ExecuteSoftwareTrigger();
    return pBasler->RetrieveResult(timeout_ms, result, timeout_handling);
}

TimestampCalibration calibrateTimestamps(int num_samples = 30) {
    std::vector<int64_t> camera_times, pc_times;

    // On failure return an UNINITIALIZED calibration (initialized=false) so the
    // caller can retry or abort init. The previous fallback (slope=1, offset=0,
    // initialized=true) made the node publish camera-boot-relative timestamps;
    // the Basler is the main sync trigger, so that poisoned every buffer
    // handler until the adaptive clock-step correction converged. An exception
    // escaping from here also used to abort the process (uncaught in init).

    std::cout << "[BaslerAdapter::"<<getName()<<"::calibrateTimestamps] Waiting for camera stabilization (2 seconds)..." << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(2));

    std::cout << "[BaslerAdapter::"<<getName()<<"::calibrateTimestamps] Capturing " << num_samples << " samples for calibration..." << std::endl;

    for(int i = 0; i < num_samples; i++) {
        try {
            // Trigger + capture. A timeout only skips this sample; other errors abort (below).
            std::chrono::system_clock::time_point pc_start;
            Pylon::CGrabResultPtr ptrGrabResult;
            triggerAndRetrieve(ptrGrabResult, 1000, Pylon::TimeoutHandling_Return, pc_start);

            if(ptrGrabResult && ptrGrabResult->GrabSucceeded()) {
                int64_t cam_ticks = ptrGrabResult->GetTimeStamp();
                // With the software trigger the camera latches its timestamp at
                // exposure START (FrameStart), right after ExecuteSoftwareTrigger().
                // pc_start is therefore the right estimator. The old midpoint
                // (pc_start+pc_end)/2 was biased late by half of
                // exposure+readout+transfer: up to ~100 ms with auto-exposure at its
                // limit, and variable with scene brightness. (In free-run mode,
                // software_trigger=false, no host reference is meaningful: the
                // frame was exposed before the "trigger".)
                int64_t pc_ns = pc_start.time_since_epoch().count();
                camera_times.push_back(cam_ticks);
                pc_times.push_back(pc_ns);
            }
        }
        catch (const Pylon::GenericException &e) {
            adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::calibrateTimestamps] Pylon exception on sample "
                      << i << ": " << e.GetDescription() << ". Aborting calibration.";
            return TimestampCalibration();
        }
        catch (...) {
            adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::calibrateTimestamps] Unknown exception on sample "
                      << i << ". Aborting calibration.";
            return TimestampCalibration();
        }

        if(i < num_samples - 1) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
        }
    }

    if(camera_times.size() < 3) {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::calibrateTimestamps] ERROR: Not enough valid samples ("
                  << camera_times.size() << ").";
        return TimestampCalibration();
    }

    return performInitialCalibration(camera_times, pc_times, tick_frequency, getName());
}

/**
 * @brief Log the effective stream channel settings and the stream rate they imply.
 * @param where caller name for the log prefix
 * @param frame_rate trigger rate, to warn if a frame cannot be sent within its period
 */
static void logStreamChannel(const char* where, double frame_rate)
{
    const int64_t packet_size = pBasler->GevSCPSPacketSize.GetValueOrDefault(-1);
    const int64_t delay = pBasler->GevSCPD.GetValueOrDefault(-1);
    const int64_t payload = pBasler->PayloadSize.GetValueOrDefault(-1);
    std::cout << "[BaslerAdapter::"<<getName()<<"::"<<where<<"] Stream channel: GevSCPSPacketSize=" << packet_size
              << " B, GevSCPD=" << delay << " ticks";
    double transfer_ms = 0.0;
    if (packet_size > 0 && delay >= 0)
    {
        transfer_ms = gige::frameTransferMs(payload, packet_size, delay, tick_frequency);
        std::cout << " (" << gige::packetGapNs(delay, tick_frequency) / 1e3 << " us @" << tick_frequency / 1e6 << " MHz)"
                  << " -> peak " << gige::peakThroughputMbps(packet_size, delay, tick_frequency) << " Mbit/s, PayloadSize="
                  << payload << " B -> " << transfer_ms << " ms per frame";
    }
    std::cout << " [camera reports GevSCDMT=" << pBasler->GevSCDMT.ToStringOrDefault("n/a")
              << " B/s, GevSCDCT=" << pBasler->GevSCDCT.ToStringOrDefault("n/a") << " B/s]" << std::endl;
    if (frame_rate > 0 && transfer_ms > 500.0 / frame_rate)
    {
        adapterLog().warn_stream() << "[BaslerAdapter::"<<getName()<<"::"<<where<<"] WARNING: frame transfer (" << transfer_ms
                  << " ms) exceeds half of the trigger period; lower the packet delay.";
    }
}

/**
 * @brief Apply the GigE stream channel tuning from camera_options. Optional
 *        settings: a node that is missing or not writable is logged and skipped.
 * @param frame_rate trigger rate (only for the read-back sanity check)
 */
static void configureStreamChannel(double frame_rate)
{
    try
    {
        if (camera_options.gev_packet_size > 0)
        {
            // An explicit packet size must not be renegotiated when grabbing starts.
            Pylon::CBooleanParameter auto_packet_size(pBasler->GetStreamGrabberNodeMap(), "AutoPacketSize");
            if (auto_packet_size.TrySetValue(false))
                std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Stream grabber AutoPacketSize disabled (explicit packet size)." << std::endl;
            TRY_CONFIG(pBasler->GevSCPSPacketSize)
            {
                pBasler->GevSCPSPacketSize.SetValue(camera_options.gev_packet_size, Pylon::IntegerValueCorrection_Nearest);
                std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] GevSCPSPacketSize requested " << camera_options.gev_packet_size
                          << " B, set " << pBasler->GevSCPSPacketSize.GetValue() << " B." << std::endl;
            }
        }
        else
        {
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] GevSCPSPacketSize kept at " << pBasler->GevSCPSPacketSize.ToStringOrDefault("n/a")
                      << " B (pylon ProbePacketSize at Open; AutoPacketSize may renegotiate it at StartGrabbing)." << std::endl;
        }

        int64_t delay = -1;
        const int64_t packet_size = pBasler->GevSCPSPacketSize.GetValueOrDefault(-1);
        if (camera_options.gev_packet_delay >= 0)
        {
            delay = camera_options.gev_packet_delay;
        }
        else if (camera_options.gev_max_throughput_mbps > 0 && packet_size > 0)
        {
            delay = gige::packetDelayTicks(packet_size, camera_options.gev_max_throughput_mbps, tick_frequency);
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] gev_max_throughput_mbps=" << camera_options.gev_max_throughput_mbps
                      << " with " << packet_size << " B packets -> GevSCPD " << delay << " ticks." << std::endl;
        }
        if (delay >= 0)
        {
            TRY_CONFIG(pBasler->GevSCPD)
            {
                pBasler->GevSCPD.SetValue(delay, Pylon::IntegerValueCorrection_Nearest);
            }
        }
    }
    catch (const Pylon::GenericException &e)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::initCamera] Could not apply stream channel tuning: " << e.GetDescription() << " (continuing)";
    }
    logStreamChannel("initCamera", frame_rate);
}

/**
 * @brief Log the pylon stream grabber statistics (cumulative since StartGrabbing).
 */
static void logStreamStatistics(const char* where)
{
    try
    {
        GenApi::INodeMap& sg = pBasler->GetStreamGrabberNodeMap();
        // Counters are >= 0; -1 means the node is missing/unreadable on this
        // camera or transport (e.g. Statistic_Missed_Frame_Count on the acA1600).
        auto stat = [&sg](const char* name) {
            const int64_t value = Pylon::CIntegerParameter(sg, name).GetValueOrDefault(-1);
            return value < 0 ? std::string("n/a") : std::to_string(value);
        };
        std::cout << "[BaslerAdapter::"<<getName()<<"::"<<where<<"][STREAM-STATS] driver: ok=" << g_frames_ok
                  << " timeouts=" << g_grab_timeouts << " failed=" << g_grab_failed << " errors=" << g_grab_errors
                  << "; pylon: buffers=" << stat("Statistic_Total_Buffer_Count")
                  << " failed_buffers=" << stat("Statistic_Failed_Buffer_Count")
                  << " underruns=" << stat("Statistic_Buffer_Underrun_Count")
                  << " missed_frames=" << stat("Statistic_Missed_Frame_Count")
                  << " packets=" << stat("Statistic_Total_Packet_Count")
                  << " failed_packets=" << stat("Statistic_Failed_Packet_Count")
                  << " resend_requests=" << stat("Statistic_Resend_Request_Count")
                  << " resent_packets=" << stat("Statistic_Resend_Packet_Count") << std::endl;
    }
    catch (...)
    {
        // Statistics are diagnostics only
    }
}

/**
 * @brief Function that handle all Pylon and Camera initializacion and configuration.
 * @param frame_rate frames per second to capture with camera
 * @return true or false depending on image acquisition
 */
bool initCamera(int frame_rate, std::string camera_ip)
{
    try
    {
        // Before using any pylon methods, the pylon runtime must be initialized. 
        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Initialize Pylon runtime for basler camera (frame_rate " << frame_rate << "; camera_ip " << camera_ip << ")." << std::endl;
        if (!pylon_initialized)
        {
            Pylon::PylonInitialize();
            pylon_initialized = true;
        }
        
        // Enumerate devices and find the one with the configured IP. Retry: the
        // camera may not have answered the GigE Vision discovery yet (still
        // booting, or resetting after the previous control-channel owner died).
        // Other cameras share the NIC, so retry until THIS one shows up rather
        // than until the list is non-empty.
        Pylon::CTlFactory& tl_factory = Pylon::CTlFactory::GetInstance();
        Pylon::DeviceInfoList_t device_list;
        Pylon::DeviceInfoList_t::const_iterator target_dev = device_list.end();
        const int kEnumRetries = 5;
        const int kEnumRetryMs = 3000;
        for (int attempt = 0; attempt <= kEnumRetries; ++attempt)
        {
            device_list.clear();
            tl_factory.EnumerateDevices(device_list);
            target_dev = device_list.end();
            for (auto it = device_list.begin(); it != device_list.end(); ++it)
            {
                if (camera_ip == std::string(it->GetIpAddress()))
                {
                    target_dev = it;
                    break;
                }
            }
            if (target_dev != device_list.end()) break;
            if (attempt < kEnumRetries)
            {
                std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Camera " << camera_ip << " not found among "
                          << device_list.size() << " device(s), waiting " << kEnumRetryMs/1000 << " s before retry ("
                          << attempt+1 << "/" << kEnumRetries << ")..." << std::endl;
                std::this_thread::sleep_for(std::chrono::milliseconds(kEnumRetryMs));
            }
        }
        if (target_dev == device_list.end())
        {
            adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::initCamera] Could not find camera with configured IP: " << camera_ip
                      << " after " << kEnumRetries << " retries.";
            return false;
        }
        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Found camera device:"
                  << " Device Model: " << target_dev->GetModelName() << ";"
                  << " Device User Id: " << target_dev->GetUserDefinedName() << std::endl;

        // CreateDevice + constructor may download and parse the camera's GenICam
        // XML, and Open() takes the control channel. Both fail if the camera just
        // power-cycled or a crashed predecessor still holds the channel (released
        // after its heartbeat timeout). Retry up to 5x with 3 s gaps.
        const int kOpenRetries = 5;
        const int kOpenRetryMs = 3000;
        for (int attempt = 0; attempt <= kOpenRetries; ++attempt)
        {
            try
            {
                pBasler.reset(new Pylon::CBaslerUniversalInstantCamera(tl_factory.CreateDevice(*target_dev)));

                // Trigger configuration. pylon registers CAcquireContinuousConfiguration
                // by default, which on every Open() turns all triggers off and starts
                // free-run acquisition: the acA1600-60gc then streams ~27 fps on the link
                // it shares with the FLIR and ExecuteSoftwareTrigger() is a no-op.
                // CSoftwareTriggerConfiguration (applied in Open()): TriggerMode Off for
                // every selector (AcquisitionStart, ...) except FrameStart, FrameStart
                // TriggerMode On with TriggerSource Software, AcquisitionMode Continuous
                // (what StartGrabbing needs); it probes the packet size like the default.
                if (camera_options.software_trigger)
                {
                    pBasler->RegisterConfiguration(new Pylon::CSoftwareTriggerConfiguration,
                                                   Pylon::RegistrationMode_ReplaceAll, Pylon::Cleanup_Delete);
                }

                pBasler->Open();
                break;  // success: XML parsed, device open, configuration applied
            }
            catch (const Pylon::GenericException& e)
            {
                pBasler.reset();  // release before retrying
                if (attempt < kOpenRetries)
                {
                    adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::initCamera] CreateDevice/Open failed ("
                              << e.GetDescription() << "), waiting " << kOpenRetryMs/1000 << " s before retry ("
                              << attempt+1 << "/" << kOpenRetries << ")...";
                    std::this_thread::sleep_for(std::chrono::milliseconds(kOpenRetryMs));
                }
                else
                {
                    adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::initCamera] CreateDevice/Open failed after "
                              << kOpenRetries << " retries: " << e.GetDescription();
                    return false;
                }
            }
        }
        CHECK_POINTER(pBasler);
        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Opened camera:" << std::endl;
        std::cout << "\t\t· Model Name " << pBasler->GetDeviceInfo().GetModelName() << std::endl;
        std::cout << "\t\t· Friendly Name: " << pBasler->GetDeviceInfo().GetFriendlyName() << std::endl;
        std::cout << "\t\t· Current IP Addr: " << pBasler->GevCurrentIPAddress.ToStringOrDefault("<not readable>") << std::endl;
        std::cout << "\t\t· Requested IP: " << camera_ip << std::endl;

        // Heartbeat timeout 10 s (pylon's TL parameter, which also programs the
        // camera). After a crash the camera frees its control channel at most
        // 10 s later; the launch file respawns the node after 15 s, so the new
        // process always finds a free channel. 3 s proved too tight under
        // start-up CPU load. Do NOT raise it above respawn_delay (15 s) or the
        // respawned process collides with the old GVCP session (0xE1018006).
        {
            Pylon::CIntegerParameter tl_heartbeat(pBasler->GetTLNodeMap(), "HeartbeatTimeout");
            if (tl_heartbeat.TrySetValue(10000, Pylon::IntegerValueCorrection_Nearest))
            {
                std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Heartbeat timeout set to " << tl_heartbeat.GetValue()
                          << " ms (camera GevHeartbeatTimeout=" << pBasler->GevHeartbeatTimeout.ToStringOrDefault("n/a") << " ms)." << std::endl;
            }
            else TRY_CONFIG(pBasler->GevHeartbeatTimeout)
            {
                pBasler->GevHeartbeatTimeout.SetValue(10000, Pylon::IntegerValueCorrection_Nearest);
                std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Heartbeat timeout set to "
                          << pBasler->GevHeartbeatTimeout.GetValue() << " ms (camera GevHeartbeatTimeout)." << std::endl;
            }
        }
        
        // Store model name for logging
        model_name = std::string(pBasler->GetDeviceInfo().GetModelName());

        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Acquisition: "
                  << (camera_options.software_trigger ? "software trigger, one frame per timer tick"
                                                      : "free-run (pylon default configuration, software_trigger=false)")
                  << std::endl;
        const bool software_triggered = logTriggerConfiguration();
        if (camera_options.software_trigger && !software_triggered)
        {
            adapterLog().warn_stream() << "[BaslerAdapter::"<<getName()<<"::initCamera] WARNING: software trigger requested but the camera "
                      << "does not report TriggerMode=On/TriggerSource=Software on the active selector.";
        }

        // Enable Auto Exposure (set to Continuous mode) with upper limit to avoid movement blurr
        TRY_CONFIG(pBasler->AutoExposureTimeAbsUpperLimit)
        {
            pBasler->AutoExposureTimeAbsUpperLimit.SetValue(max_exposure_time);
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Auto exposure max limit set to: " << max_exposure_time << " microseconds." << std::endl;
        }

        CHECK_ARW(pBasler->ExposureAuto)
        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Autoexposure enabled in continuous mode." << std::endl;
        pBasler->ExposureAuto.SetValue(Basler_UniversalCameraParams::ExposureAuto_Continuous);
        
        // Try to configure auto exposure target value (optional - not all cameras have this)
        TRY_CONFIG(pBasler->AutoTargetValue) {
            pBasler->AutoTargetValue.SetValue(70);
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Autoexposure target value set to: " << pBasler->AutoTargetValue.GetValue() << std::endl;
        }
        
        // Try to configure auto balance white (optional)
        TRY_CONFIG(pBasler->BalanceWhiteAuto) {
            pBasler->BalanceWhiteAuto.SetValue(Basler_UniversalCameraParams::BalanceWhiteAuto_Continuous);
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Auto Balance White enabled in continuous mode." << std::endl;
        }

        TRY_CONFIG(pBasler->AutoGainRawUpperLimit)
        {
            const int64_t roof = std::min(max_gain_raw, pBasler->AutoGainRawUpperLimit.GetMax());
            pBasler->AutoGainRawUpperLimit.SetValue(roof);
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Auto gain max limit set to: " << roof << " (raw, GainSelector All)." << std::endl;
        }

        TRY_CONFIG(pBasler->GainAuto)
        {
            pBasler->GainAuto.SetValue(Basler_UniversalCameraParams::GainAuto_Continuous);
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Auto gain enabled in continuous mode." << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }

        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Frame rate is set by the node timer that issues the software triggers." << std::endl;
        
        // Check if PTP is supported and enable it automatically
        try {
            if (force_disable_ptp) {
                std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] PTP force disabled by parameter. Will use manual timestamp calibration." << std::endl;
                ptp_supported = false;
            } else {
                // Check if PTP is supported (manual check with proper else handling)
                if (IsAvailable(pBasler->GevSupportedIEEE1588) && IsReadable(pBasler->GevSupportedIEEE1588))
                {
                    ptp_supported = pBasler->GevSupportedIEEE1588.GetValue();
                    std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Is PTP supported by " << getName() << "? " << (ptp_supported ? "Yes" : "No") << std::endl;
                
                    if (ptp_supported)
                    {
                        // Try to enable PTP for automatic synchronization
                        if (IsAvailable(pBasler->GevIEEE1588) && IsWritable(pBasler->GevIEEE1588))
                        {
                            pBasler->GevIEEE1588.SetValue(true);
                            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] PTP synchronization ENABLED. Camera will sync with PTP master automatically." << std::endl;
                            
                            // Give PTP some time to synchronize
                            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Waiting for PTP synchronization (2 seconds)..." << std::endl;
                            std::this_thread::sleep_for(std::chrono::seconds(2));
                        }
                        else
                        {
                            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] PTP feature not writable. Will use manual timestamp calibration." << std::endl;
                            ptp_supported = false;
                        }
                    }
                    else
                    {
                        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] PTP not supported by camera. Will use manual timestamp calibration." << std::endl;
                    }
                }
                else
                {
                    std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Could not check PTP support (feature not available). Will use manual timestamp calibration." << std::endl;
                    ptp_supported = false;
                }
            }
        }
        catch (...) {
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Exception checking PTP support. Will use manual timestamp calibration." << std::endl;
            ptp_supported = false;
        }

        GenApi::CIntegerPtr tsFreqNode(pBasler->GetNodeMap().GetNode("GevTimestampTickFrequency"));
        CHECK_AR(tsFreqNode)
        tick_frequency = tsFreqNode->GetValue();
        std::cout << "[" << getName() << "] Camera model: " << model_name << std::endl;
        std::cout << "[" << getName() << "] Timestamp Tick Frequency: " << tick_frequency << " ticks/s" << std::endl;
        std::cout << "[" << getName() << "] PTP support: " << (ptp_supported ? "YES (hardware synchronized)" : "NO (using manual calibration)") << std::endl;

        configureStreamChannel(frame_rate);
        
        ////////////////////////////////////
        //  Metadata extraction enabling  //
        ////////////////////////////////////

        if (IsAvailable(pBasler->ChunkModeActive) && IsWritable(pBasler->ChunkModeActive))
        {
            pBasler->ChunkModeActive.SetValue(true);
            std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera] Chunk mode enabled for metadata extraction." << std::endl;
            
            std::vector<std::string> chunk_names = {"Gain", "GainAll", "ExposureTime", "Framecounter"};
            for (const auto& name : chunk_names)
            {
                try {
                    pBasler->ChunkSelector.SetValue(name.c_str());
                    pBasler->ChunkEnable.SetValue(true);
                    if (pBasler->ChunkEnable.IsReadable() && pBasler->ChunkEnable.GetValue()) {
                        std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera]  ✓ Chunk '" << name << "' habilitado" << std::endl;
                    }
                } catch (...) {
                    std::cout << "[BaslerAdapter::"<<getName()<<"::initCamera]  ✗ Chunk '" << name << "' no disponible" << std::endl;
                }
            }
        }
        
        return true;
    }
    catch (const Pylon::GenericException &e)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::initCamera] Pylon exception: " << e.GetDescription();
        return false;
    }
}

/**
 * @brief With GevIEEE1588 enabled, check the camera clock with one probe frame
 *        before trusting it: UTC is used as is, TAI (+37 s) is corrected,
 *        anything further than kPtpMaxResidualNs from the host clock is not
 *        trusted (unlocked camera clock). Mirrors the FLIR adapter.
 * @return true if PTP stamps can be used (g_time_domain/g_ptp_correction_ns set)
 */
static bool probePtpTimescale()
{
    try
    {
        Pylon::CGrabResultPtr probe;
        std::chrono::system_clock::time_point pc_trigger;
        if (triggerAndRetrieve(probe, 1000, Pylon::TimeoutHandling_Return, pc_trigger) && probe->GrabSucceeded())
        {
            const int64_t cam_ns = cameraTicksToNs(probe->GetTimeStamp(), tick_frequency);
            const int64_t diff_ns = cam_ns - pc_trigger.time_since_epoch().count();
            std::cout << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] PTP probe: camera - host = " << diff_ns / 1e6 << " ms." << std::endl;
            if (std::llabs(diff_ns) < kPtpMaxResidualNs)
            {
                g_ptp_correction_ns = 0;
                g_time_domain = time_domain::kPtpUtc;
                return true;
            }
            if (std::llabs(diff_ns - kUtcTaiOffsetNs) < kPtpMaxResidualNs)
            {
                g_ptp_correction_ns = -kUtcTaiOffsetNs;
                g_time_domain = time_domain::kPtpTaiCorrected;
                return true;
            }
            std::cout << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] PTP camera clock is neither UTC nor TAI; not trusted." << std::endl;
            return false;
        }
    }
    catch (const Pylon::GenericException &e)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] PTP probe failed: " << e.GetDescription();
        return false;
    }
    adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] PTP probe frame failed.";
    return false;
}

/**
 * @brief Function that handle acquisition init. Note that it has to start after all configuration is set.
 * @return true or false depending on image acquisition result
 */
bool beginAcquisition()
{
    CHECK_POINTER(pBasler);
    try
    {
        if (!pBasler->IsGrabbing())
        {
            std::cout << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] Begin acquisition." << std::endl;
            const int64_t packet_size_before = pBasler->GevSCPSPacketSize.GetValueOrDefault(-1);
            // LatestImageOnly: with the software trigger one trigger yields one frame,
            // so OneByOne and LatestImageOnly return the same frame in steady state.
            // LatestImageOnly bounds the output queue to one result, so a late frame
            // can never build a backlog, and triggerAndRetrieve() discards it before
            // the next trigger. It also remains the right choice in free-run mode.
            pBasler->StartGrabbing(Pylon::GrabStrategy_LatestImageOnly);
            // The stream grabber may renegotiate the packet size when grabbing
            // starts (pylon AutoPacketSize); report the values actually in use.
            const int64_t packet_size_after = pBasler->GevSCPSPacketSize.GetValueOrDefault(-1);
            if (packet_size_after != packet_size_before)
            {
                std::cout << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] Packet size changed from "
                          << packet_size_before << " to " << packet_size_after << " B at StartGrabbing (pylon AutoPacketSize)." << std::endl;
                if (camera_options.gev_packet_delay < 0 && camera_options.gev_max_throughput_mbps > 0 && packet_size_after > 0)
                {
                    const int64_t delay = gige::packetDelayTicks(packet_size_after, camera_options.gev_max_throughput_mbps, tick_frequency);
                    if (!pBasler->GevSCPD.TrySetValue(delay, Pylon::IntegerValueCorrection_Nearest))
                        adapterLog().warn_stream() << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] WARNING: GevSCPD not writable while grabbing; "
                                  << "the packet delay still matches the old packet size.";
                }
                logStreamChannel("beginAcquisition", 0.0);
            }
        }
        else
        {
            std::cout << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] Acquisition already started." << std::endl;
        }
    }
    catch (const Pylon::GenericException &e)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] Pylon exception: " << e.GetDescription();
        return false;
    }
    catch (...)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] Unknown exception starting grab.";
        return false;
    }

    g_ptp_correction_ns = 0;
    if (ptp_supported && !probePtpTimescale())
    {
        std::cout << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] Falling back to software timestamp calibration." << std::endl;
        ptp_supported = false;
    }

    // Software timestamp calibration if PTP not available.
    // Retry in-process a few times (the camera may still be settling after a
    // reboot/respawn). If it never succeeds, FAIL init so the node restarts
    // cleanly instead of publishing garbage timestamps as the main trigger.
    if (!ptp_supported)
    {
        const int kCalibAttempts = 3;
        for (int attempt = 1; attempt <= kCalibAttempts; ++attempt)
        {
            g_calibration = calibrateTimestamps(30);
            if (g_calibration.initialized) break;
            adapterLog().warn_stream() << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] Timestamp calibration failed (attempt "
                      << attempt << "/" << kCalibAttempts << ").";
            if (attempt < kCalibAttempts)
                std::this_thread::sleep_for(std::chrono::seconds(5));
        }
        if (!g_calibration.initialized)
        {
            adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] Timestamp calibration failed after "
                      << kCalibAttempts << " attempts -- failing init.";
            return false;
        }
    }
    std::cout << "[BaslerAdapter::"<<getName()<<"::beginAcquisition] TIME DOMAIN = " << getTimeDomain() << "." << std::endl;
    return true;
}

/**
 * @brief Function that handle acquisition end.
 */
bool endAcquisition()
{
    CHECK_POINTER(pBasler);
    try
    {
        if (pBasler->IsGrabbing())
        {
            std::cout << "[BaslerAdapter::"<<getName()<<"::endAcquisition] End acquisition." << std::endl;
            logStreamStatistics("endAcquisition");

            // Show final calibration statistics
            if (!ptp_supported && g_calibration.initialized) {
                g_calibration.printFinalStats();
            }

            pBasler->StopGrabbing();
        }
        else
        {
            std::cout << "[BaslerAdapter::"<<getName()<<"::endAcquisition] Acquisition is not running." << std::endl;
        }
    }
    catch (const Pylon::GenericException &e)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::endAcquisition] Pylon exception: " << e.GetDescription();
        return false;
    }
    catch (...)
    {
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::endAcquisition] Unknown exception stopping grab.";
        return false;
    }
    return true;
}

/**
 * @brief Function that handles image acquisition. Returns image in CV format.
 * @param image CV mat reference to be filled with image
 * @return true or false depending on image acquisition
 */
bool acquireImage(cv::Mat& image, ImageMetadata& metadata)
{
    CHECK_POINTER(pBasler);

    // Periodic stream statistics, to judge packet loss on the shared link
    static auto last_stats_log = std::chrono::steady_clock::now();
    if (std::chrono::steady_clock::now() - last_stats_log >= std::chrono::seconds(60))
    {
        last_stats_log = std::chrono::steady_clock::now();
        logStreamStatistics("acquireImage");
    }

    try
    {
        // This smart pointer will receive the grab result data.
        Pylon::CGrabResultPtr ptrGrabResult;
        cv::Mat openCvImage;
        
        Pylon::CImageFormatConverter formatConverter;
        formatConverter.OutputPixelFormat = Pylon::PixelType_BGR8packed;
        Pylon::CPylonImage pylonImage;

        // pylon stops grabbing whenever RetrieveResult() throws; restart it rather
        // than failing every following frame until the node respawns.
        if (!pBasler->IsGrabbing())
        {
            adapterLog().warn_stream() << "[BaslerAdapter::"<<getName()<<"::acquireImage] Grabbing had stopped; restarting it.";
            pBasler->StartGrabbing(Pylon::GrabStrategy_LatestImageOnly);
        }

        // Trigger and wait for the frame of THIS trigger (timeout 1000 ms, see
        // triggerAndRetrieve); pc_start = host time right before the trigger =
        // exposure start estimator (see calibrateTimestamps). A timeout returns
        // instead of throwing, so it does not stop the grabbing.
        std::chrono::system_clock::time_point pc_start;
        if (!triggerAndRetrieve(ptrGrabResult, 1000, Pylon::TimeoutHandling_Return, pc_start))
        {
            ++g_grab_timeouts;
            adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::acquireImage] No frame within 1000 ms of the software trigger.";
            return false;
        }
        
        // Image grabbed successfully?
        if (!ptrGrabResult)
        {
            std::cout << "[BaslerAdapter::"<<getName()<<"::acquireImage] No grab result reference." << std::endl;
            return false;
        }
        if (ptrGrabResult->GrabSucceeded())
        {
            // Access the image data.
            formatConverter.Convert(pylonImage, ptrGrabResult);
            // needs to be cloned so to not keep pointing to local raw data that will be destroyed after function finishes
            image = cv::Mat(ptrGrabResult->GetHeight(), ptrGrabResult->GetWidth(), CV_8UC3, (uint8_t *)pylonImage.GetBuffer()).clone();
            
            // Obtener timestamp de la cámara
            auto camera_timestamp_ticks = ptrGrabResult->GetTimeStamp();
            const int64_t cam_ns = cameraTicksToNs(camera_timestamp_ticks, tick_frequency);
             
            metadata.camera_timestamp = cam_ns + g_ptp_correction_ns;  // correction is 0 unless PTP on TAI
            metadata.updateTimetag();
                        
            // Apply software calibration if PTP not available
            if (!ptp_supported) {
                if (!g_calibration.initialized) {
                    // Should not happen (beginAcquisition fails without a valid
                    // calibration) -- refuse to publish uncalibrated timestamps.
                    adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::acquireImage] No valid timestamp calibration.";
                    return false;
                }
                int64_t pc_ns = pc_start.time_since_epoch().count();
                g_calibration.followHostClock();  // host clock stepped since the last frame?
                metadata.camera_timestamp = g_calibration.toHostNs(camera_timestamp_ticks, tick_frequency);
                g_calibration.updateWithSample(camera_timestamp_ticks, pc_ns, tick_frequency);
            }
            
            // std::cout << "[BaslerAdapter::"<<getName()<<"::acquireImage] Image acquired with timestamp (ns): " << metadata.camera_timestamp << std::endl;
            
            /*****************************************
            **   Extract metadata from chunk data   **
            ******************************************/
            metadata.width = ptrGrabResult->GetWidth();
            metadata.height = ptrGrabResult->GetHeight();
            
            GenApi::CEnumerationPtr pixelFormatNode(pBasler->GetNodeMap().GetNode("PixelFormat"));
            if (GenApi::IsReadable(pixelFormatNode))
            {
                std::string pixelFormatName = std::string(pixelFormatNode->GetCurrentEntry()->GetSymbolic());
                metadata.pixelFormat = pixelFormatName;
            }

            GenApi::INodeMap& chunkDataMap = ptrGrabResult->GetChunkDataNodeMap();
        
            // Framecounter (try chunk first, fallback to direct read)
            GenApi::CIntegerPtr chunkFrameCounter(chunkDataMap.GetNode("ChunkFramecounter"));
            if (GenApi::IsReadable(chunkFrameCounter))
            {
                int64_t frameCounter = chunkFrameCounter->GetValue();
                metadata.frameCounter = frameCounter;
            }
        
            // ExposureTime (try chunk first, fallback to direct parameter)
            bool exposure_read = false;
            GenApi::CFloatPtr chunkExposure(chunkDataMap.GetNode("ChunkExposureTime"));
            if (GenApi::IsReadable(chunkExposure))
            {
                double exposure_us = chunkExposure->GetValue();
                metadata.setExposure(static_cast<uint64_t>(exposure_us * 1000.0)); // store in nanoseconds
                exposure_read = true;
            }
            
            // Fallback: read ExposureTime directly from camera parameter
            if (!exposure_read)
            {
                GenApi::CFloatPtr exposureNode(pBasler->GetNodeMap().GetNode("ExposureTime"));
                if (GenApi::IsReadable(exposureNode))
                {
                    double exposure_us = exposureNode->GetValue();
                    metadata.setExposure(static_cast<uint64_t>(exposure_us * 1000.0)); // store in nanoseconds
                }
            }

            // 1. Try chunk data (only if ChunkData payload)
            bool gain_read = false;
            if (ptrGrabResult->GetPayloadType() == Pylon::PayloadType_ChunkData) {
                try {
                    GenApi::INodeMap& chunkDataMap = ptrGrabResult->GetChunkDataNodeMap();
                    
                    // ace GigE: ChunkGainAll is an integer in raw units (GainSelector All)
                    GenApi::CIntegerPtr chunkGainAll(chunkDataMap.GetNode("ChunkGainAll"));
                    GenApi::CFloatPtr chunkGain(chunkDataMap.GetNode("ChunkGain"));
                    if (GenApi::IsReadable(chunkGainAll)) {
                        metadata.gain = static_cast<double>(chunkGainAll->GetValue());
                        gain_read = true;
                    } else if (GenApi::IsReadable(chunkGain)) {
                        metadata.gain = chunkGain->GetValue();
                        gain_read = true;
                    }
                }
                catch (...) {
                    // Chunk access failed, continue to fallback
                }
            }

            // 2. Fallback: direct camera parameters (multiple names)
            if (!gain_read || metadata.gain < 0) {
                try {  // ace GigE: GainRaw is an integer node; newer models have a float Gain
                    GenApi::CIntegerPtr gainRaw(pBasler->GetNodeMap().GetNode("GainRaw"));
                    GenApi::CFloatPtr gainNode(pBasler->GetNodeMap().GetNode("Gain"));
                    if (GenApi::IsReadable(gainRaw)) {
                        metadata.gain = static_cast<double>(gainRaw->GetValue());
                        gain_read = true;
                    } else if (GenApi::IsReadable(gainNode)) {
                        metadata.gain = gainNode->GetValue();
                        gain_read = true;
                    }
                }
                catch (...) {
                    // gain stays unknown (-1)
                }
            }
        }
        else
        {
            ++g_grab_failed;
            std::cout << "[BaslerAdapter::"<<getName()<<"::acquireImage] Error: " << ptrGrabResult->GetErrorCode() << " " << ptrGrabResult->GetErrorDescription() << std::endl;
            return false;
        }
    }
    catch (const Pylon::GenericException &e)
    {
        ++g_grab_errors;
        adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::acquireImage] Pylon exception: " << e.GetDescription();
        return false;
    }
    ++g_frames_ok;
    return true;   
}

/**
 * @brief Function that handle all camera de-initialization, port closing and Pylon clean finishing.
 * @return true or false depending on image acquisition
 */
bool closeCamera()
{
    // Never throws: called from the CameraAdapter destructor, also after a
    // failed or partial init.
    std::cout << "[BaslerAdapter::"<<getName()<<"::closeCamera] Close camera requested." << std::endl;
    bool result = true;
    if (pBasler)
    {
        result = endAcquisition();
        try
        {
            pBasler->Close();
        }
        catch (const Pylon::GenericException &e)
        {
            adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::closeCamera] Pylon exception closing: " << e.GetDescription();
            result = false;
        }
        catch (...)
        {
            adapterLog().error_stream() << "[BaslerAdapter::"<<getName()<<"::closeCamera] Unknown exception closing camera.";
            result = false;
        }
        pBasler.reset();
    }

    // Releases all pylon resources.
    if (pylon_initialized)
    {
        try
        {
            Pylon::PylonTerminate();
        }
        catch (...)
        {
            adapterLog().error_stream() << "[BaslerAdapter::closeCamera] Exception during PylonTerminate.";
            result = false;
        }
        pylon_initialized = false;
    }

    return result;
}