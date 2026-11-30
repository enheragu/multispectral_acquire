/**
    * This file is a wrapper of Flir API for GeniCam camera acA 1600-60gc, exposes a common API to be wrapped into a
    * ROS node.
    */

#include <algorithm>
#include <thread>
#include <vector>
#include <iomanip>
#include <sstream>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>

// FLIR API
#include "Spinnaker.h"
#include "SpinGenApi/SpinnakerGenApi.h"

#include "camera_adapter.h"
#include "core/utils/image_metadata.h"
#include "core/utils/timestamp_calibration.h"


// Check if available and readable and writable; and combinations of them
#define CHECK_A(node){if (!IsAvailable(node)) \
{ \
    std::cout << "[FlirAdapter::" << __func__ << "] " << #node << " is not available." << std::endl; \
    return false; \
}}
#define CHECK_R(node){if (!IsReadable(node)) \
{ \
    std::cout << "[FlirAdapter::" << __func__ << "] " << #node << " is not readable." << std::endl; \
    return false; \
}}
#define CHECK_W(node){if (!IsWritable(node)) \
{ \
    std::cout << "[FlirAdapter::" << __func__ << "] " << #node << " is not writable." << std::endl; \
    return false; \
}}
#define CHECK_AR(node) {CHECK_A(node); CHECK_R(node); }
#define CHECK_AW(node) {CHECK_A(node); CHECK_W(node); }
#define CHECK_ARW(node) {CHECK_A(node); CHECK_R(node); CHECK_W(node); }

#define CHECK_POINTER(pointer){if (!pointer) \
{ \
    std::cout << "[FlirAdapter::" << __func__ << "] " << #pointer << " is not available." << std::endl; \
    return false; \
}}

// Reference to Flir camera to be handled
Spinnaker::CameraPtr pFlir = nullptr;
Spinnaker::CameraList flirCamList;
Spinnaker::SystemPtr flir_system;
std::string camera_name = "Default:FlirA68";  // Display name (usually ROS node name)
std::string model_name = "Unknown";  // Camera model name
double camera_exposure_time_ns = 33333333; // (30Hz in nanoseconds)
bool ptp_supported = false;
bool force_disable_ptp = false;  // Set true to force manual calibration even if PTP available

// Global variable to store calibration
TimestampCalibration g_calibration;

// Time domain of the published stamps (see camera_adapter.h), decided in
// initCamera()/beginAcquisition().
std::string g_time_domain = time_domain::kUncalibrated;
std::string g_ptp_status = "not checked";  // PTP lock evidence, for the time domain log line

// Correction added to camera timestamps when PTP is used. Decided from probe
// frames in beginAcquisition(): 0 if the camera clock is already UTC (the Husky
// ptp4l serves the NIC PHC, which phc2sys keeps on CLOCK_REALTIME), -37 s if it
// runs on the raw PTP/TAI timescale.
int64_t g_ptp_correction_ns = 0;
constexpr int64_t kNsPerSec = 1000000000LL;
constexpr int64_t kNsPerMs = 1000000LL;
constexpr int64_t kUtcTaiOffsetNs = 37LL * kNsPerSec;
constexpr int kPtpLockPolls = 10;                           // x kPtpLockPollIntervalS = 20 s max wait
constexpr int kPtpLockPollIntervalS = 2;
constexpr int kCalibAttempts = 3;                           // software calibration attempts before failing init

// PTP timescale check. The quantity is the frame latency
//     L = host time when GetNextImage() returned - (corrected) camera stamp,
// i.e. exactly the age of the stamps the node publishes: tens of ms for a
// camera clock on host time (readout, transfer, delivery, NewestOnly
// buffering), never negative beyond the PTP/host-clock jitter.
// Accepted window [-20 ms, +250 ms]: the lower bound leaves room for host
// clock slewing/phc2sys transients; the upper one is ~7 frame periods and far
// inside the handler's 1 s publish guard, so an accepted clock never makes the
// node drop frames. UTC: median L in the window; TAI: median L + 37 s in it.
// The median over several frames after a warm-up: the first frame after
// BeginAcquisition can arrive hundreds of ms late. Measurements and reasoning:
// docs/camera_drivers.md.
constexpr int64_t kPtpLatencyMinNs = -20 * kNsPerMs;
constexpr int64_t kPtpLatencyMaxNs = 250 * kNsPerMs;
constexpr int kPtpProbeWarmupFrames = 5;   // discarded after BeginAcquisition
constexpr int kPtpProbeFrames = 15;        // samples for the median (~0.5 s)
constexpr int kPtpProbeMinFrames = 10;     // fewer valid samples -> do not trust PTP
// Runtime re-verification: the same median over every kPtpCheckWindow frames
// (~1 s); kPtpCheckFailLimit failed windows in a row leave PTP for the
// software calibration (lock lost and clock drifting, or a clock step).
constexpr size_t kPtpCheckWindow = 30;
constexpr int kPtpCheckFailLimit = 2;
constexpr int kPtpServoLogEveryWindows = 10;  // re-read ptpServoStatus every ~10 s
std::vector<int64_t> g_ptp_latencies;         // current runtime window
int g_ptp_failed_windows = 0;
int g_ptp_windows = 0;
std::string g_ptp_last_servo_status;
bool g_ptp_leave_pending = false;
std::string g_ptp_leave_reason;

// Maximum time to wait for a frame after the software trigger. At 30 Hz a frame
// is due every ~33 ms, so 1 s is a generous margin (covers NUC/FFC pauses) while
// a lost frame no longer stalls the single-threaded node for 5 s.
constexpr uint64_t kGrabTimeoutMs = 1000;
bool g_flush_before_next_grab = false;  // set after a GetNextImage timeout

// Driver-side grab counters for [STREAM-STATS] (the GEV producer's own frame
// counters are not reliable, see logStreamStatistics())
uint64_t g_frames_ok = 0, g_frames_incomplete = 0, g_grab_timeouts = 0, g_grab_errors = 0;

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
    if(camera_name == "Default:FlirA68" && model_name != "Unknown")
    {
        return std::string("FLIR ") + model_name;
    }
    return camera_name;
}

/**
 * @brief Get the camera model name
 */
std::string getModelName()
{
    if(pFlir && pFlir->IsValid())
    {
        try {
            Spinnaker::GenApi::INodeMap& nodeMap = pFlir->GetTLDeviceNodeMap();
            Spinnaker::GenApi::CStringPtr ptrModelName = nodeMap.GetNode("DeviceModelName");
            if (IsAvailable(ptrModelName) && IsReadable(ptrModelName))
            {
                model_name = std::string("Flir ") + std::string(ptrModelName->GetValue());
            }
        } catch (...) {
            // Ignore errors
        }
    }
    return model_name;
}

/**
    * @brief Return image type to store it correctly
    */
std::string getType()
{
    return "lwir";
}

/**
 * @brief Time domain of the published stamps (see camera_adapter.h)
 */
std::string getTimeDomain()
{
    return g_time_domain;
}

/**
 * @brief Calibrate FLIR timestamps using linear regression
 */
TimestampCalibration calibrateTimestamps(int num_samples = 30) {
    std::vector<int64_t> camera_times, pc_times;
    
    std::cout << "[FlirAdapter::calibrateTimestamps] Waiting for camera stabilization (2 seconds)..." << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(2));
    
    std::cout << "[FlirAdapter::calibrateTimestamps] Capturing " << num_samples << " samples for calibration..." << std::endl;
    
    for(int i = 0; i < num_samples; i++) {
        try {
            auto pc_start = std::chrono::system_clock::now();
            
            // Trigger + capture
            pFlir->TriggerSoftware.Execute();
            Spinnaker::ImagePtr pResultImage = pFlir->GetNextImage(5000);

            if(pResultImage && !pResultImage->IsIncomplete()) {
                int64_t cam_ns = pResultImage->GetTimeStamp();
                auto pc_end = std::chrono::system_clock::now();
                
                // Average PC time (reduce jitter)
                int64_t pc_ns = (pc_start.time_since_epoch().count() + 
                               pc_end.time_since_epoch().count()) / 2;
                
                camera_times.push_back(cam_ns);
                pc_times.push_back(pc_ns);
            }
            
            if (pResultImage) pResultImage->Release();
        } catch (Spinnaker::Exception& e) {
            adapterLog().error_stream() << "[FlirAdapter::calibrateTimestamps] Capture failed at sample " << i << ": " << e.what();
        }
        
        // Space out samples (except the last one)
        if(i < num_samples - 1) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    
    // On failure return an UNINITIALIZED calibration so beginAcquisition() can
    // retry or fail init. The previous fallback (slope=1, offset=0,
    // initialized=true) published raw camera-uptime stamps as if they were
    // host time.
    if(camera_times.size() < 3) {
        adapterLog().error_stream() << "[FlirAdapter::calibrateTimestamps] ERROR: Not enough valid samples ("
                  << camera_times.size() << ").";
        return TimestampCalibration();
    }
    
    // Use performInitialCalibration from utils (FLIR timestamps are already in nanoseconds, so tick_freq = 1e9)
    return performInitialCalibration(camera_times, pc_times, 1000000000LL, getName());
}

/**
    * @brief Helper function to convert IP Address to dotted format
    *        extracted from Pylon examplaes
    */
std::string GetDottedAddress(int64_t value)
{
    unsigned int inputValue = static_cast<unsigned int>(value);
    std::ostringstream convertValue;
    convertValue << ((inputValue & 0xFF000000) >> 24);
    convertValue << ".";
    convertValue << ((inputValue & 0x00FF0000) >> 16);
    convertValue << ".";
    convertValue << ((inputValue & 0x0000FF00) >> 8);
    convertValue << ".";
    convertValue << (inputValue & 0x000000FF);
    return convertValue.str().c_str();
}



/**
    * @brief This function configures GigE cameras discovered to an IP configuration that will work with Spinnaker.
    *        Configures from specific interface and camera index.
    * @param interface_n Interface index to configure.
    */
bool AutoConfigureFlirCamera(int interface_n = 1, int camera_index = 0)
{
    Spinnaker::SystemPtr pSystem = Spinnaker::System::GetInstance();
    std::cout << "[FlirAdapter::AutoConfigure] Setting all GigE cameras discovered from interface " << interface_n << " to an IP configuration that will work with Spinnaker:" << std::endl;

    Spinnaker::InterfaceList interfaceList = pSystem->GetInterfaces();
    // unsigned int interfaceCount = interfaceList.GetSize();
    { // otro ambito para estas variables
        Spinnaker::InterfacePtr pInterface = interfaceList.GetByIndex(interface_n);
        Spinnaker::GenApi::INodeMap& nodeMapInterface = pInterface->GetTLNodeMap();
        Spinnaker::GenApi::CEnumerationPtr ptrInterfaceType = nodeMapInterface.GetNode("InterfaceType");
        CHECK_AR(ptrInterfaceType);

        if (ptrInterfaceType->GetIntValue() != Spinnaker::InterfaceType_GigEVision)
        {
            std::cout << "[FlirAdapter::AutoConfigure] Interface is not a GigE Vision interface. Only forces on GigE interfaces sorryn't." << std::endl;
            return false; // Only force IP on GEV interface
        }
        if(pInterface->GetCameras().GetSize() == 0) 
        {
            std::cout << "[FlirAdapter::AutoConfigure] Force IP node not available for this interface (e.g. No Gige Cameras are connected to this interface)." << std::endl;
            return false;
        }

        Spinnaker::GenApi::CStringPtr ptrInterfaceDisplayName = nodeMapInterface.GetNode("InterfaceDisplayName");
        Spinnaker::GenICam::gcstring interfaceDisplayName = "Unknown Interface (Display name not readable)";
        CHECK_AR(ptrInterfaceDisplayName);
        std::cout << "[FlirAdapter::AutoConfigure] *** " << ptrInterfaceDisplayName->GetValue() << " ***" << std::endl;


        CHECK_AR(nodeMapInterface.GetNode("GevDeviceAutoForceIP"));
        CHECK_AR(pInterface->TLInterface.DeviceSelector.GetAccessMode());
        pInterface->TLInterface.DeviceSelector.SetValue(camera_index);
        pInterface->TLInterface.GevDeviceAutoForceIP.Execute();
        std::cout << "[FlirAdapter::AutoConfigure] AutoForceIP executed for camera at index " << camera_index << ", serial number: " << pInterface->TLInterface.DeviceSerialNumber.GetValue() << std::endl;
    }
    interfaceList.Clear();
    pSystem->ReleaseInstance();

    std::cout << "[FlirAdapter::AutoConfigure] Auto-configuration complete. Waiting for camera to be available again." << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(3));
    return true;
}


/**
 * @brief Make sure the GVCP heartbeat is enabled with a short timeout.
 *
 * Spinnaker debug mode can disable the heartbeat, which leaves the camera locked
 * after a crash until it is power-cycled. With a 3 s timeout the camera releases
 * its control channel within seconds of this process dying, well before the
 * launch file respawns the node (respawn_delay 10 s).
 * The nodes live in the camera nodemap (Camera.h: GevGVCPHeartbeatDisable,
 * GevHeartbeatTimeout); the TL device nodemap is checked as a fallback.
 */
static void configureHeartbeat()
{
    const int64_t kHeartbeatTimeoutMs = 3000;
    bool heartbeat_enabled = false;
    bool timeout_set = false;
    for (Spinnaker::GenApi::INodeMap* map : {&pFlir->GetNodeMap(), &pFlir->GetTLDeviceNodeMap()})
    {
        try {
            for (const char* name : {"GevGVCPHeartbeatDisable", "GevHeartbeatDisable"}) {
                if (heartbeat_enabled) break;
                Spinnaker::GenApi::CBooleanPtr disable = map->GetNode(name);
                if (Spinnaker::GenApi::IsWritable(disable)) {
                    disable->SetValue(false);
                    heartbeat_enabled = true;
                    std::cout << "[FlirAdapter::initCamera] Heartbeat enabled (" << name << " = false)." << std::endl;
                }
            }
            Spinnaker::GenApi::CIntegerPtr timeout = map->GetNode("GevHeartbeatTimeout");
            if (!timeout_set && Spinnaker::GenApi::IsWritable(timeout)) {
                timeout->SetValue(kHeartbeatTimeoutMs);
                timeout_set = true;
                std::cout << "[FlirAdapter::initCamera] Heartbeat timeout set to " << timeout->GetValue() << " ms." << std::endl;
            }
        } catch (const Spinnaker::Exception& e) {
            adapterLog().warn_stream() << "[FlirAdapter::initCamera] Warning: could not configure heartbeat: "
                      << e.what() << " (non-fatal)";
        }
    }
    if (!timeout_set) {
        std::cout << "[FlirAdapter::initCamera] GevHeartbeatTimeout not writable; keeping the camera default." << std::endl;
    }
}

/**
 * @brief Poll ptpServoStatus until the camera reports a PTP lock.
 * @param nodeMap camera nodemap
 * @param last_status filled with the last servo status read (for logging)
 * @return true only with evidence of an actual lock
 */
static bool waitForPtpLock(Spinnaker::GenApi::INodeMap& nodeMap, std::string& last_status)
{
    last_status = "unknown";
    for (int i = 0; i < kPtpLockPolls; ++i) {
        try {
            // ptpDataSetLatch refreshes the readable PTP registers.
            Spinnaker::GenApi::CCommandPtr latch = nodeMap.GetNode("ptpDataSetLatch");
            if (Spinnaker::GenApi::IsWritable(latch)) latch->Execute();

            Spinnaker::GenApi::CEnumerationPtr servo = nodeMap.GetNode("ptpServoStatus");
            if (!Spinnaker::GenApi::IsReadable(servo) || !servo->GetCurrentEntry()) {
                last_status = "unreadable";  // no way to verify a lock
                return false;
            }
            const std::string status(servo->GetCurrentEntry()->GetSymbolic());
            if (i == 0 || status != last_status || i == kPtpLockPolls - 1) {
                std::cout << "[FlirAdapter::initCamera] ptpServoStatus = " << status
                          << " (poll " << i + 1 << "/" << kPtpLockPolls << ")" << std::endl;
            }
            last_status = status;
            if (status == "Locked") return true;
        } catch (const Spinnaker::Exception& e) {
            last_status = std::string("error: ") + e.what();
            return false;
        }
        if (i < kPtpLockPolls - 1) std::this_thread::sleep_for(std::chrono::seconds(kPtpLockPollIntervalS));
    }
    return false;
}

/**
 * @brief Read-only dump of what the camera reports about its PTP state, so the
 *        logs show whether the A68 acts as slave/listening/master and what offset
 *        it believes it has. Runs regardless of use_ptp; absent nodes are skipped.
 */
static void dumpPtpDiagnostics(Spinnaker::GenApi::INodeMap& nodeMap)
{
    try {
        Spinnaker::GenApi::CCommandPtr latch = nodeMap.GetNode("ptpDataSetLatch");
        if (Spinnaker::GenApi::IsWritable(latch)) latch->Execute();
    } catch (...) {}
    // Names from the A68 GenICam XML (~/.config/spinnaker/xml/A68_M0000726_GenICam.xml)
    // plus generic ones for other models.
    const char* ptp_diag_nodes[] = {
        "ptpMode", "ptpStatus", "ptpServoStatus", "ptpTimescale", "ptpUtcAvailable",
        "ptpUtcLeapSeconds", "ptpMasterOffsetNs", "ptpClockAccuracy", "ptpClockDrift",
        "ptpServoOutlierCount", "ptpServoStepThreshold", "ptpClockId", "ptpMasterClockId",
        "ptpTransportProtocol", "ptpEnable", "PtpStatus", "PtpOffset", "PtpClockOperationMode"
    };
    for (const char* node_name : ptp_diag_nodes) {
        try {
            Spinnaker::GenApi::CValuePtr value = nodeMap.GetNode(node_name);
            if (Spinnaker::GenApi::IsReadable(value)) {
                std::cout << "[FlirAdapter::initCamera][PTP-DIAG] " << node_name
                          << " = " << value->ToString() << std::endl;
            }
        } catch (...) { /* node absent on this model -- ignore */ }
    }
}

/**
 * @brief Trigger and grab one frame, returning its raw stamp and the host time
 *        at which it was received. The image is always released.
 * @return false on timeout, incomplete frame or SDK error
 */
static bool grabTimedFrame(int64_t& stamp_ns, int64_t& host_receive_ns, uint64_t timeout_ms)
{
    Spinnaker::ImagePtr image = nullptr;
    bool ok = false;
    try {
        pFlir->TriggerSoftware.Execute();
        image = pFlir->GetNextImage(timeout_ms);
        host_receive_ns = std::chrono::system_clock::now().time_since_epoch().count();
        if (image && !image->IsIncomplete()) {
            stamp_ns = static_cast<int64_t>(image->GetTimeStamp());
            ok = true;
        }
    } catch (const Spinnaker::Exception&) {
        ok = false;
    }
    if (image) {
        try { image->Release(); } catch (...) {}
    }
    return ok;
}

/**
 * @brief Median of a set of latencies (copy, the input stays in arrival order)
 */
static int64_t medianOf(std::vector<int64_t> values)
{
    std::sort(values.begin(), values.end());
    return values[values.size() / 2];
}

/**
 * @brief Diagnostic only: camera clock - host clock measured directly with
 *        TimestampLatch/TimestampLatchValue (GVCP round trip), independent of
 *        frame latency. Best (shortest round trip) of 5.
 */
static bool latchClockOffset(double& offset_ms, double& round_trip_ms)
{
    try {
        Spinnaker::GenApi::INodeMap& nodeMap = pFlir->GetNodeMap();
        Spinnaker::GenApi::CCommandPtr latch = nodeMap.GetNode("TimestampLatch");
        Spinnaker::GenApi::CIntegerPtr value = nodeMap.GetNode("TimestampLatchValue");
        if (!Spinnaker::GenApi::IsWritable(latch) || !Spinnaker::GenApi::IsReadable(value)) return false;
        int64_t best_rtt = -1;
        for (int i = 0; i < 5; ++i) {
            const int64_t t0 = std::chrono::system_clock::now().time_since_epoch().count();
            latch->Execute();
            const int64_t t1 = std::chrono::system_clock::now().time_since_epoch().count();
            const int64_t cam = value->GetValue();
            if (best_rtt < 0 || t1 - t0 < best_rtt) {
                best_rtt = t1 - t0;
                offset_ms = (cam - (t0 + (t1 - t0) / 2)) / 1e6;
            }
        }
        round_trip_ms = best_rtt / 1e6;
        return true;
    } catch (...) {
        return false;
    }
}

/**
 * @brief Classify a median latency (see kPtpLatencyMinNs)
 * @return "UTC", "TAI" or "" (not trusted)
 */
static std::string classifyPtpLatency(int64_t median_ns)
{
    if (median_ns >= kPtpLatencyMinNs && median_ns <= kPtpLatencyMaxNs) return "UTC";
    if (median_ns + kUtcTaiOffsetNs >= kPtpLatencyMinNs && median_ns + kUtcTaiOffsetNs <= kPtpLatencyMaxNs) return "TAI";
    return "";
}

/**
 * @brief Classify the camera clock once PTP reports a lock: warm-up frames
 *        are discarded, then the median frame latency (host receive - camera
 *        stamp) over kPtpProbeFrames frames is classified as UTC, TAI (+37 s)
 *        or not trusted (see kPtpLatencyMinNs for the window and its rationale).
 * @param reason filled with a human readable explanation of the decision
 * @return true if PTP timestamps can be used (g_ptp_correction_ns and
 *         g_time_domain set), false to fall back to software calibration
 */
static bool probePtpTimescale(std::string& reason)
{
    std::vector<int64_t> latencies;
    int grabbed = 0, failed = 0;
    for (int i = 0; i < kPtpProbeWarmupFrames + kPtpProbeFrames + 10
                    && static_cast<int>(latencies.size()) < kPtpProbeFrames; ++i) {
        int64_t stamp_ns = 0, host_ns = 0;
        if (!grabTimedFrame(stamp_ns, host_ns, kGrabTimeoutMs)) { ++failed; continue; }
        if (++grabbed <= kPtpProbeWarmupFrames) continue;  // warm-up: may be late or stale
        latencies.push_back(host_ns - stamp_ns);
    }

    double latch_offset_ms = 0.0, latch_rtt_ms = 0.0;
    std::ostringstream latch_txt;
    if (latchClockOffset(latch_offset_ms, latch_rtt_ms))
        latch_txt << "; TimestampLatch: camera - host = " << std::fixed << std::setprecision(3) << latch_offset_ms
                  << " ms (GVCP round trip " << latch_rtt_ms << " ms)";

    if (static_cast<int>(latencies.size()) < kPtpProbeMinFrames) {
        reason = "PTP locked (" + g_ptp_status + ") but only " + std::to_string(latencies.size()) + " of "
                 + std::to_string(kPtpProbeFrames) + " probe frames received (" + std::to_string(failed)
                 + " failed), timescale unknown" + latch_txt.str();
        return false;
    }
    const int64_t median = medianOf(latencies);
    const int64_t min = *std::min_element(latencies.begin(), latencies.end());
    const int64_t max = *std::max_element(latencies.begin(), latencies.end());
    std::ostringstream stats;
    stats << std::fixed << std::setprecision(1) << "latency host_receive - camera over " << latencies.size()
          << " frames (after " << kPtpProbeWarmupFrames << " warm-up): min/median/max = " << min / 1e6 << "/"
          << median / 1e6 << "/" << max / 1e6 << " ms" << latch_txt.str();
    std::cout << "[FlirAdapter::beginAcquisition] PTP probe: " << stats.str() << std::endl;

    const std::string timescale = classifyPtpLatency(median);
    if (timescale == "UTC") {
        g_ptp_correction_ns = 0;
        g_time_domain = time_domain::kPtpUtc;
        reason = "PTP locked (" + g_ptp_status + "), camera clock is UTC (" + stats.str() + "), no correction";
        return true;
    }
    if (timescale == "TAI") {
        g_ptp_correction_ns = -kUtcTaiOffsetNs;
        g_time_domain = time_domain::kPtpTaiCorrected;
        reason = "PTP locked (" + g_ptp_status + "), camera clock is TAI (" + stats.str() + "), applying -37 s";
        return true;
    }
    reason = "PTP claims lock (" + g_ptp_status + ") but the median latency is outside ["
             + std::to_string(kPtpLatencyMinNs / kNsPerMs) + ", " + std::to_string(kPtpLatencyMaxNs / kNsPerMs)
             + "] ms for both UTC and TAI (" + stats.str() + "), not trusted";
    return false;
}

/**
 * @brief Read ptpServoStatus (diagnostics), "unreadable" if not available
 */
static std::string readPtpServoStatus()
{
    try {
        Spinnaker::GenApi::INodeMap& nodeMap = pFlir->GetNodeMap();
        Spinnaker::GenApi::CCommandPtr latch = nodeMap.GetNode("ptpDataSetLatch");
        if (Spinnaker::GenApi::IsWritable(latch)) latch->Execute();
        Spinnaker::GenApi::CEnumerationPtr servo = nodeMap.GetNode("ptpServoStatus");
        if (Spinnaker::GenApi::IsReadable(servo) && servo->GetCurrentEntry())
            return std::string(servo->GetCurrentEntry()->GetSymbolic());
    } catch (...) {}
    return "unreadable";
}

/**
 * @brief Runtime PTP re-verification, called for every frame stamped from the
 *        PTP clock: median latency over kPtpCheckWindow frames must stay in the
 *        probe window; kPtpCheckFailLimit failures in a row schedule a switch
 *        to the software calibration (performed before the next grab).
 */
static void checkPtpLatency(int64_t latency_ns)
{
    g_ptp_latencies.push_back(latency_ns);
    if (g_ptp_latencies.size() < kPtpCheckWindow) return;

    const int64_t median = medianOf(g_ptp_latencies);
    g_ptp_latencies.clear();
    ++g_ptp_windows;
    const std::string expected = (g_ptp_correction_ns == 0) ? "UTC" : "TAI";
    // The stamps are already corrected, so a healthy clock classifies as UTC.
    if (classifyPtpLatency(median) == "UTC") {
        g_ptp_failed_windows = 0;
    } else {
        ++g_ptp_failed_windows;
        adapterLog().warn_stream() << "[FlirAdapter::acquireImage] PTP check failed (" << g_ptp_failed_windows << "/" << kPtpCheckFailLimit
                  << "): median latency of the last " << kPtpCheckWindow << " frames is " << median / 1e6
                  << " ms, outside [" << kPtpLatencyMinNs / kNsPerMs << ", " << kPtpLatencyMaxNs / kNsPerMs
                  << "] ms (ptpServoStatus=" << readPtpServoStatus() << ").";
        if (g_ptp_failed_windows >= kPtpCheckFailLimit) {
            std::ostringstream reason;
            reason << "runtime PTP check failed " << g_ptp_failed_windows << " times in a row (last median latency "
                   << median / 1e6 << " ms, camera clock expected on " << expected << ")";
            g_ptp_leave_reason = reason.str();
            g_ptp_leave_pending = true;
        }
    }
    if (g_ptp_windows % kPtpServoLogEveryWindows == 0) {
        const std::string servo = readPtpServoStatus();
        if (servo != g_ptp_last_servo_status) {
            adapterLog().info_stream() << "[FlirAdapter::acquireImage] ptpServoStatus changed: " << g_ptp_last_servo_status << " -> " << servo
                      << " (stamps keep being checked against the host clock).";
            g_ptp_last_servo_status = servo;
        }
    }
}

/**
 * @brief Leave PTP at runtime: switch to the software calibration (blocks
 *        ~5 s, no frames meanwhile). The handler republishes ~time_domain.
 *        If the calibration fails, frames are refused (no valid calibration)
 *        and the error budget makes the node respawn.
 */
static void leavePtp()
{
    adapterLog().error_stream() << "[FlirAdapter::acquireImage] TIME DOMAIN CHANGE: " << g_time_domain << " -> " << time_domain::kSwCalibrated
              << ": " << g_ptp_leave_reason << ". Running the software calibration (~5 s without frames).";
    ptp_supported = false;
    g_ptp_correction_ns = 0;
    g_ptp_leave_pending = false;
    g_calibration = calibrateTimestamps(30);
    if (g_calibration.initialized) {
        g_time_domain = time_domain::kSwCalibrated;
        adapterLog().error_stream() << "[FlirAdapter::acquireImage] TIME DOMAIN = " << g_time_domain << ": " << g_ptp_leave_reason
                  << "; camera clock mapped to host time by software calibration.";
    } else {
        g_time_domain = time_domain::kUncalibrated;
        adapterLog().error_stream() << "[FlirAdapter::acquireImage] TIME DOMAIN = " << g_time_domain
                  << ": software calibration failed; frames are refused until the node restarts.";
    }
}

/**
 * @brief Read an integer node, -1 if absent or not readable.
 */
static int64_t readIntNode(Spinnaker::GenApi::INodeMap& map, const char* name)
{
    try {
        Spinnaker::GenApi::CIntegerPtr node = map.GetNode(name);
        if (Spinnaker::GenApi::IsReadable(node)) return node->GetValue();
    } catch (...) {}
    return -1;
}

/**
 * @brief Read any node as text, "n/a" if absent or not readable.
 */
static std::string readNodeText(Spinnaker::GenApi::INodeMap& map, const char* name)
{
    try {
        Spinnaker::GenApi::CValuePtr node = map.GetNode(name);
        if (Spinnaker::GenApi::IsReadable(node)) return std::string(node->ToString());
    } catch (...) {}
    return "n/a";
}

/**
 * @brief Identity of the opened camera (see camera_adapter.h)
 */
DeviceInfo getDeviceInfo()
{
    DeviceInfo info;
    try
    {
        if (flir_system)
        {
            const Spinnaker::LibraryVersion v = flir_system->GetLibraryVersion();  // library in use
            info.sdk = "Spinnaker " + std::to_string(v.major) + "." + std::to_string(v.minor) + "."
                     + std::to_string(v.type) + "." + std::to_string(v.build);
        }
        if (pFlir && pFlir->IsValid())
        {
            Spinnaker::GenApi::INodeMap& tl = pFlir->GetTLDeviceNodeMap();
            info.model = getModelName();
            info.serial = readNodeText(tl, "DeviceSerialNumber");
            info.firmware = readNodeText(pFlir->GetNodeMap(), "DeviceFirmwareVersion");
            if (info.firmware == "n/a") info.firmware = readNodeText(tl, "DeviceVersion");
        }
    }
    catch (Spinnaker::Exception& e)
    {
        adapterLog().error_stream() << "[FlirAdapter::getDeviceInfo] Spinnaker exception: " << e.what();
    }
    if (info.serial == "n/a") info.serial.clear();
    if (info.firmware == "n/a") info.firmware.clear();
    return info;
}

/**
 * @brief Clock of the GevSCPD value [Hz]. The GigE Vision standard counts
 *        it in timestamp ticks (GevTimestampTickFrequency), but the A68 XML
 *        defines GevSCPD in microseconds (Unit "us", 0-200) and has no
 *        GevTimestampTickFrequency node. A unit of us/ns is therefore treated
 *        as a 1 MHz/1 GHz "tick", so the gige:: pacing helpers apply unchanged.
 * @param unit filled with the unit text used for logging
 * @return 0 if it cannot be determined
 */
static int64_t packetDelayClockHz(Spinnaker::GenApi::INodeMap& nodeMap, std::string& unit)
{
    unit = "ticks";
    try {
        Spinnaker::GenApi::CIntegerPtr delay = nodeMap.GetNode("GevSCPD");
        if (Spinnaker::GenApi::IsReadable(delay) || Spinnaker::GenApi::IsWritable(delay)) {
            const std::string u(delay->GetUnit());
            if (u == "us") { unit = "us"; return 1000000LL; }
            if (u == "ns") { unit = "ns"; return 1000000000LL; }
            if (u == "ms") { unit = "ms"; return 1000LL; }
        }
    } catch (...) {}
    const int64_t tick_frequency = readIntNode(nodeMap, "GevTimestampTickFrequency");
    return tick_frequency > 0 ? tick_frequency : 0;
}

/**
 * @brief Write an integer node with the nearest valid value (min/max/increment).
 * @return false if the node is missing or not writable
 */
static bool writeIntNodeNearest(Spinnaker::GenApi::INodeMap& map, const char* name, int64_t value)
{
    Spinnaker::GenApi::CIntegerPtr node = map.GetNode(name);
    if (!Spinnaker::GenApi::IsWritable(node)) {
        std::cout << "[FlirAdapter::initCamera] " << name << " not available/writable (skipping)." << std::endl;
        return false;
    }
    const int64_t min = node->GetMin();
    const int64_t max = node->GetMax();
    int64_t inc = 1;
    try { inc = std::max<int64_t>(1, node->GetInc()); } catch (...) {}
    value = std::min(max, std::max(min, value));
    value = min + ((value - min + inc / 2) / inc) * inc;
    if (value > max) value -= inc;
    node->SetValue(value);
    return true;
}

/**
 * @brief Log the effective stream settings and the stream rate they imply.
 * @param where caller name for the log prefix
 * @param frame_rate acquisition rate, to warn if a frame cannot be sent within its period
 */
static void logStreamChannel(const char* where, double frame_rate)
{
    Spinnaker::GenApi::INodeMap& nodeMap = pFlir->GetNodeMap();
    Spinnaker::GenApi::INodeMap& stream = pFlir->GetTLStreamNodeMap();
    const int64_t packet_size = readIntNode(nodeMap, "GevSCPSPacketSize");
    const int64_t delay = readIntNode(nodeMap, "GevSCPD");
    std::string delay_unit;
    const int64_t delay_clock = packetDelayClockHz(nodeMap, delay_unit);
    const int64_t payload = readIntNode(nodeMap, "PayloadSize");
    std::cout << "[FlirAdapter::" << where << "] Stream channel: GevSCPSPacketSize=" << packet_size
              << " B, GevSCPD=" << delay << " " << delay_unit;
    double transfer_ms = 0.0;
    if (packet_size > 0 && delay >= 0 && delay_clock > 0)
    {
        transfer_ms = gige::frameTransferMs(payload, packet_size, delay, delay_clock);
        std::cout << " (" << gige::packetGapNs(delay, delay_clock) / 1e3 << " us)"
                  << " -> peak " << gige::peakThroughputMbps(packet_size, delay, delay_clock) << " Mbit/s, PayloadSize="
                  << payload << " B -> " << transfer_ms << " ms per frame";
    }
    std::cout << "; StreamPacketResendEnable=" << readNodeText(stream, "StreamPacketResendEnable")
              << ", StreamBufferCountMode=" << readNodeText(stream, "StreamBufferCountMode")
              << ", StreamBufferCountResult=" << readNodeText(stream, "StreamBufferCountResult")
              << ", StreamBufferHandlingMode=" << readNodeText(stream, "StreamBufferHandlingMode") << std::endl;
    if (frame_rate > 0 && transfer_ms > 500.0 / frame_rate)
    {
        adapterLog().warn_stream() << "[FlirAdapter::" << where << "] WARNING: frame transfer (" << transfer_ms
                  << " ms) exceeds half of the frame period; lower the packet delay.";
    }
}

/**
 * @brief Apply the GigE stream tuning from camera_options. Optional settings: a
 *        node this camera/Spinnaker version does not expose is logged and skipped.
 *        Must run before BeginAcquisition() (stream parameters lock while streaming).
 * @param frame_rate acquisition rate (only for the read-back sanity check)
 */
static void configureStreamChannel(double frame_rate)
{
    Spinnaker::GenApi::INodeMap& nodeMap = pFlir->GetNodeMap();
    Spinnaker::GenApi::INodeMap& tlDevice = pFlir->GetTLDeviceNodeMap();
    Spinnaker::GenApi::INodeMap& stream = pFlir->GetTLStreamNodeMap();

    // Packet size, capped to the largest size Spinnaker verifies end to end
    // (camera -> switch -> NIC). A size the path cannot carry drops every frame.
    if (camera_options.gev_packet_size > 0)
    {
        try {
            int64_t path_max = -1;
            Spinnaker::GenApi::CCommandPtr discover = tlDevice.GetNode("GevDeviceDiscoverMaximumPacketSize");
            if (Spinnaker::GenApi::IsWritable(discover)) {
                discover->Execute();
                for (int i = 0; i < 50 && !discover->IsDone(); ++i)
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                path_max = readIntNode(tlDevice, "GevDeviceMaximumPacketSize");
            }
            if (path_max <= 0) {
                std::cout << "[FlirAdapter::initCamera] Cannot discover the maximum packet size of the path; "
                          << "GevSCPSPacketSize left unchanged (requested " << camera_options.gev_packet_size << " B)." << std::endl;
            } else {
                const int64_t target = std::min(camera_options.gev_packet_size, path_max);
                if (writeIntNodeNearest(nodeMap, "GevSCPSPacketSize", target)) {
                    std::cout << "[FlirAdapter::initCamera] GevSCPSPacketSize requested " << camera_options.gev_packet_size
                              << " B, path maximum " << path_max << " B (Spinnaker discovery), set "
                              << readIntNode(nodeMap, "GevSCPSPacketSize") << " B." << std::endl;
                }
            }
        } catch (const Spinnaker::Exception& e) {
            adapterLog().warn_stream() << "[FlirAdapter::initCamera] Could not set the packet size: " << e.what() << " (continuing)";
        }
    }

    // Inter-packet delay, either raw or derived from a peak rate
    try {
        int64_t delay = -1;
        const int64_t packet_size = readIntNode(nodeMap, "GevSCPSPacketSize");
        std::string delay_unit;
        const int64_t delay_clock = packetDelayClockHz(nodeMap, delay_unit);
        if (camera_options.gev_packet_delay >= 0) {
            delay = camera_options.gev_packet_delay;
        } else if (camera_options.gev_max_throughput_mbps > 0) {
            if (packet_size <= 0) {
                std::cout << "[FlirAdapter::initCamera] GevSCPSPacketSize unreadable; cannot derive GevSCPD, left unchanged." << std::endl;
            } else if (delay_clock <= 0) {
                std::cout << "[FlirAdapter::initCamera] GevSCPD unit unknown (no us/ns unit and no GevTimestampTickFrequency); "
                          << "cannot derive GevSCPD, left unchanged." << std::endl;
            } else {
                delay = gige::packetDelayTicks(packet_size, camera_options.gev_max_throughput_mbps, delay_clock);
                std::cout << "[FlirAdapter::initCamera] gev_max_throughput_mbps=" << camera_options.gev_max_throughput_mbps
                          << " with " << packet_size << " B packets -> GevSCPD " << delay << " " << delay_unit << "." << std::endl;
            }
        }
        if (delay >= 0) writeIntNodeNearest(nodeMap, "GevSCPD", delay);
    } catch (const Spinnaker::Exception& e) {
        adapterLog().warn_stream() << "[FlirAdapter::initCamera] Could not set the packet delay: " << e.what() << " (continuing)";
    }

    // Packet resend (host side: request lost packets again from the camera)
    if (camera_options.stream_packet_resend >= 0)
    {
        try {
            Spinnaker::GenApi::CBooleanPtr resend = stream.GetNode("StreamPacketResendEnable");
            if (Spinnaker::GenApi::IsWritable(resend))
                resend->SetValue(camera_options.stream_packet_resend > 0);
            else
                std::cout << "[FlirAdapter::initCamera] StreamPacketResendEnable not available/writable (skipping)." << std::endl;
        } catch (const Spinnaker::Exception& e) {
            adapterLog().warn_stream() << "[FlirAdapter::initCamera] Could not configure packet resend: " << e.what() << " (continuing)";
        }
    }

    // Number of host buffers
    if (camera_options.stream_buffer_count > 0)
    {
        try {
            Spinnaker::GenApi::CEnumerationPtr mode = stream.GetNode("StreamBufferCountMode");
            Spinnaker::GenApi::CEnumEntryPtr manual;
            if (Spinnaker::GenApi::IsWritable(mode)) manual = mode->GetEntryByName("Manual");
            if (Spinnaker::GenApi::IsReadable(manual)) {
                mode->SetIntValue(manual->GetValue());
                writeIntNodeNearest(stream, "StreamBufferCountManual", camera_options.stream_buffer_count);
            } else {
                std::cout << "[FlirAdapter::initCamera] StreamBufferCountMode=Manual not available (skipping)." << std::endl;
            }
        } catch (const Spinnaker::Exception& e) {
            adapterLog().warn_stream() << "[FlirAdapter::initCamera] Could not configure the buffer count: " << e.what() << " (continuing)";
        }
    }

    logStreamChannel("initCamera", frame_rate);
}

/**
 * @brief Format a cumulative stream counter: "n/a" if the node is missing or
 *        not readable, "invalid" for impossible (negative) values.
 */
static std::string counterText(Spinnaker::GenApi::INodeMap& map, const char* name)
{
    try {
        Spinnaker::GenApi::CIntegerPtr node = map.GetNode(name);
        if (!Spinnaker::GenApi::IsReadable(node)) return "n/a";
        const int64_t value = node->GetValue();
        return value < 0 ? "invalid" : std::to_string(value);
    } catch (...) {
        return "n/a";
    }
}

/**
 * @brief Log grab statistics (cumulative since BeginAcquisition).
 *
 * The driver counters are authoritative. The Spinnaker 3.1 GEV DataStream
 * counters (node names checked against the XML embedded in FLIR_GenTL.cti)
 * are printed for reference only: on the A68 some of them stay 0 or read back
 * negative, which is shown as "invalid" (docs/camera_drivers.md).
 * StreamPacketResendRequestSuccessCount is not printed: the XML maps it onto
 * the request count register.
 */
static void logStreamStatistics(const char* where)
{
    try {
        Spinnaker::GenApi::INodeMap& stream = pFlir->GetTLStreamNodeMap();
        std::cout << "[FlirAdapter::" << where << "][STREAM-STATS] driver: ok=" << g_frames_ok
                  << " incomplete=" << g_frames_incomplete << " timeouts=" << g_grab_timeouts << " errors=" << g_grab_errors
                  << "; spinnaker: started=" << counterText(stream, "StreamStartedFrameCount")
                  << " delivered=" << counterText(stream, "StreamDeliveredFrameCount")
                  << " received=" << counterText(stream, "StreamReceivedFrameCount")
                  << " incomplete=" << counterText(stream, "StreamIncompleteFrameCount")
                  << " lost=" << counterText(stream, "StreamLostFrameCount")
                  << " dropped=" << counterText(stream, "StreamDroppedFrameCount")
                  << " packets=" << counterText(stream, "StreamReceivedPacketCount")
                  << " missed_packets=" << counterText(stream, "StreamMissedPacketCount")
                  << " resend_requests=" << counterText(stream, "StreamPacketResendRequestCount")
                  << " resent_packets=" << counterText(stream, "StreamPacketResendReceivedPacketCount") << std::endl;
    } catch (...) {
        // Statistics are diagnostics only
    }
}

/**
 * @brief Read-only log of the automatic FPN calibration (NUC) settings.
 *
 * The A68 closes its internal shutter to recalibrate the fixed pattern noise
 * (FPN) and sends no frames meanwhile, which shows up as GetNextImage
 * timeouts with a continuous frame_counter. Node names are from the A68
 * GenICam XML: autoShutterMode (Disabled/Temperature/Time/TemperatureTime),
 * autoShutterMinDelay/MaxDelay [s], autoShutterMaxTempDiff [C],
 * flatfieldCalibrationStatus (..., InProgress, Success, ...), shutterState
 * (Open/Closed), and the flatfieldCalibrationFPN command for a manual NUC.
 * Nothing is changed here.
 */
static void logNucConfiguration()
{
    Spinnaker::GenApi::INodeMap& nodeMap = pFlir->GetNodeMap();
    std::cout << "[FlirAdapter::initCamera][NUC] autoShutterMode=" << readNodeText(nodeMap, "autoShutterMode")
              << ", autoShutterMinDelay=" << readNodeText(nodeMap, "autoShutterMinDelay") << " s"
              << ", autoShutterMaxDelay=" << readNodeText(nodeMap, "autoShutterMaxDelay") << " s"
              << ", autoShutterMaxTempDiff=" << readNodeText(nodeMap, "autoShutterMaxTempDiff") << " C"
              << ", shutterTarget=" << readNodeText(nodeMap, "shutterTarget")
              << ", flatfieldCalibrationStatus=" << readNodeText(nodeMap, "flatfieldCalibrationStatus")
              << ", shutterState=" << readNodeText(nodeMap, "shutterState") << std::endl;
}

// Frame pause attributed to an FPN calibration, see checkNucOnTimeout()
bool g_nuc_pause = false;
std::chrono::steady_clock::time_point g_nuc_pause_start;

/**
 * @brief On a GetNextImage timeout, tell whether it coincides with an FPN
 *        calibration (status registers are NoCache, so the reads are live).
 */
static void checkNucOnTimeout()
{
    Spinnaker::GenApi::INodeMap& nodeMap = pFlir->GetNodeMap();
    const std::string status = readNodeText(nodeMap, "flatfieldCalibrationStatus");
    const std::string shutter = readNodeText(nodeMap, "shutterState");
    if (status == "InProgress" || shutter == "Closed") {
        if (!g_nuc_pause) {
            g_nuc_pause = true;
            g_nuc_pause_start = std::chrono::steady_clock::now() - std::chrono::milliseconds(kGrabTimeoutMs);
        }
        std::cout << "[FlirAdapter::acquireImage][NUC] Frame pause coincides with an FPN calibration "
                  << "(flatfieldCalibrationStatus=" << status << ", shutterState=" << shutter
                  << "): expected, the camera sends no frames while its shutter is closed." << std::endl;
    } else {
        std::cout << "[FlirAdapter::acquireImage][NUC] No FPN calibration in progress during this pause "
                  << "(flatfieldCalibrationStatus=" << status << ", shutterState=" << shutter << ")." << std::endl;
    }
}

/**
 * @brief First frame after a pause attributed to an FPN calibration
 */
static void logNucResumed()
{
    if (!g_nuc_pause) return;
    g_nuc_pause = false;
    const auto pause_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - g_nuc_pause_start).count();
    std::cout << "[FlirAdapter::acquireImage][NUC] Frames resumed ~" << pause_ms << " ms after the FPN calibration pause began "
              << "(flatfieldCalibrationStatus=" << readNodeText(pFlir->GetNodeMap(), "flatfieldCalibrationStatus") << ")." << std::endl;
}

/**
    * @brief Function that handle all Basler initializacion and configuration.
    * @return true or false depending on image acquisition
    */
bool initCamera(int frame_rate, std::string camera_ip)
{
    // Reste cameras to a IP range compatible
    // AutoConfigureFlirCamera();
    std::cout << "[FlirAdapter::initCamera] Initialize Spinnaker system (frame_rate " << frame_rate << "; camera_ip " << camera_ip << ")." << std::endl;
    bool result = false;
    try
    {
        if (!flir_system) flir_system = Spinnaker::System::GetInstance();
        flirCamList = flir_system->GetCameras();
    }
    catch (Spinnaker::Exception& e)
    {
        adapterLog().error_stream() << "[FlirAdapter::initCamera] Spinnaker exception enumerating cameras: " << e.what();
        return false;
    }
    if (flirCamList.GetSize()<=0)
    {
        adapterLog().error_stream() << "[FlirAdapter::initCamera] No cameras detected.";
        return false;
    }

    adapterLog().info_stream() << "[FlirAdapter::initCamera] "<<flirCamList.GetSize()<<" cameras detected.";
        
    // for (unsigned int i = 0; i < flirCamList.GetSize(); i++)
    // {
    //     try
    //     {
    //         pFlir = flirCamList.GetByIndex(i);
    //         pFlir->Init();
    //         break;
    //     }
    //     catch (Spinnaker::Exception& e)
    //     {
    //         // Error handling.
    //         adapterLog().error_stream() << "[FlirAdapter::initCamera] Coulnd not init camera with index: "<<i<<" " << e.what();
    //     }
    // }

    try
    {
        // pFlir = flirCamList.GetByIndex(0);
        pFlir = flirCamList.GetBySerial("M0000726");
        CHECK_POINTER(pFlir);
        pFlir->Init();

        // Force-stop acquisition in case camera was left streaming by a crashed process.
        // IsStreaming() only reflects SDK state, not hardware state after SIGKILL,
        // so we unconditionally try EndAcquisition and ignore the exception if not streaming.
        // Then DeInit+Init to fully reset hardware state.
        try {
            pFlir->EndAcquisition();
            std::cout << "[FlirAdapter::initCamera] Camera was still streaming from previous session. Stopped." << std::endl;
        } catch (Spinnaker::Exception&) {
            // Not streaming — expected path on clean startup
        }
        pFlir->DeInit();
        pFlir->Init();

        configureHeartbeat();

        // Continuous Acquisition
        // CHECK_ARW(pFlir->AcquisitionMode);
        // pFlir->AcquisitionMode.SetValue(Spinnaker::AcquisitionMode_Continuous);

        Spinnaker::GenApi::INodeMap& nodeMap = pFlir->GetNodeMap();
        Spinnaker::GenApi::CEnumerationPtr ptrAcquisitionMode = nodeMap.GetNode("AcquisitionMode");
        CHECK_ARW(ptrAcquisitionMode);

        Spinnaker::GenApi::CEnumEntryPtr  ptrAcquisitionModeContinuous = ptrAcquisitionMode->GetEntryByName("Continuous");
        CHECK_AR(ptrAcquisitionModeContinuous);
        const int64_t acquisitionModeContinuous = ptrAcquisitionModeContinuous->GetValue();
        ptrAcquisitionMode->SetIntValue(acquisitionModeContinuous);
        std::cout << "[FlirAdapter::initCamera] Acquisition mode set to Continuous..." << std::endl;

        // Spinnaker::GenApi::CEnumEntryPtr ptrAcquisitionModeSingleFrame = ptrAcquisitionMode->GetEntryByName("SingleFrame");
        // CHECK_AR(ptrAcquisitionModeSingleFrame);
        // const int64_t acquisitionModeSingleFrame = ptrAcquisitionModeSingleFrame->GetValue();
        // ptrAcquisitionMode->SetIntValue(acquisitionModeSingleFrame);  // SingleFrame = On-Demand
        // std::cout << "[FlirAdapter::initCamera] Acquisition mode set to single frame..." << std::endl;

        // Software Trigger
        Spinnaker::GenApi::CEnumerationPtr ptrTriggerMode = nodeMap.GetNode("TriggerMode");
        CHECK_AW(ptrTriggerMode); 
        Spinnaker::GenApi::CEnumEntryPtr ptrTriggerModeOn = ptrTriggerMode->GetEntryByName("On"); 
        ptrTriggerMode->SetIntValue(ptrTriggerModeOn->GetValue());

        Spinnaker::GenApi::CEnumerationPtr ptrTriggerSource = nodeMap.GetNode("TriggerSource");
        CHECK_AW(ptrTriggerSource);
        Spinnaker::GenApi::CEnumEntryPtr ptrTriggerSourceSoftware = ptrTriggerSource->GetEntryByName("Software"); 
        CHECK_AR(ptrTriggerSource);
        ptrTriggerSource->SetIntValue(ptrTriggerSourceSoftware->GetValue());
        
        std::cout << "[FlirAdapter::initCamera] Trigger Mode: " << pFlir->TriggerMode.GetCurrentEntry()->GetSymbolic() << std::endl;
        std::cout << "[FlirAdapter::initCamera] Trigger Source: " << pFlir->TriggerSource.GetCurrentEntry()->GetSymbolic() << std::endl;
        

        // Buffer of images can get full, takes newest first each time
        Spinnaker::GenApi::INodeMap& sNodeMap = pFlir->GetTLStreamNodeMap();
        Spinnaker::GenApi::CEnumerationPtr ptrHandlingMode = sNodeMap.GetNode("StreamBufferHandlingMode");
        CHECK_ARW(ptrHandlingMode);
        Spinnaker::GenApi::CEnumEntryPtr ptrHandlingModeEntry = ptrHandlingMode->GetEntryByName("NewestOnly");
        ptrHandlingMode->SetIntValue(ptrHandlingModeEntry->GetValue());

        // GigE stream tuning (packet size/delay, resend, buffers)
        configureStreamChannel(frame_rate);


        // PTP: trust the camera clock only with EVIDENCE of an actual lock: an
        // unlocked A68 free-runs on its uptime clock, and it only steps its clock
        // when it achieves lock. The timescale (UTC/TAI) is checked later with
        // the latency probe in beginAcquisition().
        ptp_supported = false;
        if (force_disable_ptp) {
            g_ptp_status = "disabled by use_ptp=false";
            std::cout << "[FlirAdapter::initCamera] PTP disabled by parameter (use_ptp=false). Will use software timestamp calibration." << std::endl;
        } else {
            try {
                Spinnaker::GenApi::CEnumerationPtr ptrPtpMode = nodeMap.GetNode("ptpMode");
                Spinnaker::GenApi::CEnumEntryPtr ptrPtpModeAutomatic;
                if (Spinnaker::GenApi::IsWritable(ptrPtpMode))
                    ptrPtpModeAutomatic = ptrPtpMode->GetEntryByName("Automatic");
                if (!Spinnaker::GenApi::IsReadable(ptrPtpModeAutomatic)) {
                    g_ptp_status = "ptpMode=Automatic not available";
                    std::cout << "[FlirAdapter::initCamera] ptpMode/Automatic not available. Will use software timestamp calibration." << std::endl;
                } else {
                    // Write only if needed: re-writing the mode might restart a servo
                    // that is already locked (e.g. after a respawn).
                    if (ptrPtpMode->GetIntValue() != ptrPtpModeAutomatic->GetValue())
                        ptrPtpMode->SetIntValue(ptrPtpModeAutomatic->GetValue());
                    std::cout << "[FlirAdapter::initCamera] PTP Mode: Automatic. Waiting up to "
                              << kPtpLockPolls * kPtpLockPollIntervalS << " s for the servo to lock..." << std::endl;
                    std::string servo_status;
                    ptp_supported = waitForPtpLock(nodeMap, servo_status);
                    g_ptp_status = "ptpServoStatus=" + servo_status;
                    std::cout << "[FlirAdapter::initCamera] PTP lock "
                              << (ptp_supported ? "CONFIRMED (" : "NOT confirmed (") << g_ptp_status << ")"
                              << (ptp_supported ? "; timescale is probed when acquisition starts."
                                                : "; falling back to software calibration. "
                                                  "(A power cycle of the camera with the PTP master running usually locks it.)")
                              << std::endl;
                }
            }
            catch (Spinnaker::Exception& e) {
                g_ptp_status = std::string("error: ") + e.what();
                std::cout << "[FlirAdapter::initCamera] Could not enable PTP: " << e.what()
                          << ". Will use software timestamp calibration." << std::endl;
                ptp_supported = false;
            }
        }
        dumpPtpDiagnostics(nodeMap);
        logNucConfiguration();

        // Get and log camera model information
        getModelName();  // This populates model_name
        std::cout << "[" << getName() << "] Camera model: " << model_name << std::endl;
        std::cout << "[" << getName() << "] PTP lock: " << (ptp_supported ? "YES (pending timescale probe)" : "NO (software calibration)") << std::endl;
        
        result = true;

    }
    catch (Spinnaker::Exception& e)
    {
        // Error handling.
        adapterLog().error_stream() << "[FlirAdapter::initCamera] Spinnaker exception: " << e.what();
        return false;
    }
    return result;
}

/**
    * @brief Function that handle acquisition init. Note that it has to start after all configuration is set.
    * @return true or false depending on image acquisition result
    */
bool beginAcquisition()
{
    CHECK_POINTER(pFlir);

    try
    {
        if (pFlir->IsStreaming() == false)
        {
            std::cout << "[FlirAdapter::beginAcquisition] Starting acquisition." << std::endl;
            pFlir->BeginAcquisition();
        }
        else
        {
            std::cout << "[FlirAdapter::beginAcquisition] Acquisition already started." << std::endl;
        }
    }
    catch (Spinnaker::Exception& e)
    {
        adapterLog().error_stream() << "[FlirAdapter::beginAcquisition] Spinnaker exception: " << e.what();
        return false;
    }
    
    // Decide the time domain of the published stamps. PTP needs both a servo
    // lock (initCamera) and a sane timescale (probe frame); otherwise fall back
    // to the software calibration.
    g_ptp_correction_ns = 0;
    g_ptp_latencies.clear();
    g_ptp_failed_windows = 0;
    g_ptp_windows = 0;
    g_ptp_leave_pending = false;
    std::string reason;
    if (ptp_supported && !probePtpTimescale(reason))
    {
        ptp_supported = false;
    }
    if (ptp_supported) g_ptp_last_servo_status = readPtpServoStatus();
    if (!ptp_supported)
    {
        if (reason.empty()) reason = "PTP not used (" + g_ptp_status + ")";

        // Retry in-process a few times; if it never succeeds FAIL init rather
        // than publishing uncalibrated (camera uptime) stamps.
        for (int attempt = 1; attempt <= kCalibAttempts; ++attempt)
        {
            g_calibration = calibrateTimestamps(30);
            if (g_calibration.initialized) break;
            adapterLog().warn_stream() << "[FlirAdapter::beginAcquisition] Timestamp calibration failed (attempt "
                      << attempt << "/" << kCalibAttempts << ").";
            if (attempt < kCalibAttempts) std::this_thread::sleep_for(std::chrono::seconds(5));
        }
        if (!g_calibration.initialized)
        {
            g_time_domain = time_domain::kUncalibrated;
            adapterLog().error_stream() << "[FlirAdapter::beginAcquisition] Timestamp calibration failed after "
                      << kCalibAttempts << " attempts -- failing init.";
            return false;
        }
        g_time_domain = time_domain::kSwCalibrated;
        reason += "; camera clock mapped to host time by software calibration";
    }
    std::cout << "[FlirAdapter::beginAcquisition] TIME DOMAIN = " << g_time_domain << ": " << reason << "." << std::endl;

    return true;
}

/**
    * @brief Function that handle acquisition end.
    */
bool endAcquisition()
{
    CHECK_POINTER(pFlir);
    try
    {
        if (pFlir->IsStreaming())
        {
            std::cout << "[FlirAdapter::endAcquisition] End acquisition." << std::endl;
            logStreamStatistics("endAcquisition");

            // Show final calibration statistics
            if (!ptp_supported && g_calibration.initialized) {
                g_calibration.printFinalStats();
            }

            pFlir->EndAcquisition();
        }
        else
        {
            std::cout << "[FlirAdapter::endAcquisition] Acquisition is not running." << std::endl;
        }
    }
    catch (Spinnaker::Exception& e)
    {
        adapterLog().error_stream() << "[FlirAdapter::endAcquisition] Spinnaker exception: " << e.what();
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
    CHECK_POINTER(pFlir);

    // Periodic stream statistics, to judge packet loss on the shared link
    static auto last_stats_log = std::chrono::steady_clock::now();
    if (std::chrono::steady_clock::now() - last_stats_log >= std::chrono::seconds(60))
    {
        last_stats_log = std::chrono::steady_clock::now();
        logStreamStatistics("acquireImage");
    }

    // A failed runtime PTP check switches to the software calibration here,
    // before the next grab (see checkPtpLatency()).
    if (g_ptp_leave_pending) leavePtp();

    // Only a fully received and converted frame counts as success: every early
    // exit below (timeout, incomplete image, SDK exception) reports failure so
    // the caller never publishes a frame that was not actually grabbed.
    bool result = false;

    Spinnaker::ImagePtr pResultImage = nullptr;
    try
    {
        // After a timeout the late frame may still arrive and would be handed out
        // for the next trigger, and from then on every trigger would get the
        // previous trigger's frame (one-frame lag between the host reference and
        // the exposure). Discard what is already buffered once, then trigger.
        if (g_flush_before_next_grab) {
            g_flush_before_next_grab = false;
            int discarded = 0;
            for (; discarded < 4; ++discarded) {
                try {
                    Spinnaker::ImagePtr stale = pFlir->GetNextImage(Spinnaker::EVENT_TIMEOUT_NONE);
                    if (!stale) break;
                    stale->Release();
                } catch (Spinnaker::Exception&) {
                    break;  // nothing buffered
                }
            }
            if (discarded > 0)
                adapterLog().warn_stream() << "[FlirAdapter::acquireImage] Discarded " << discarded << " late frame(s) after a timeout.";
        }

        // Capture timestamp before/after trigger for calibration
        auto pc_start = std::chrono::system_clock::now();

        pFlir->TriggerSoftware.Execute();
        pResultImage = pFlir->GetNextImage(kGrabTimeoutMs);
        
        auto pc_end = std::chrono::system_clock::now();
        if (!pResultImage)
        {
            std::cout << "[FlirAdapter::acquireImage] No grab result reference." << std::endl;
            return false;
        }
        if (pResultImage->IsIncomplete())
        {
            ++g_frames_incomplete;
            adapterLog().error_stream() << "[FlirAdapter::acquireImage] Image incomplete with image status " << pResultImage->GetImageStatus();
            pResultImage->Release();
            pResultImage = nullptr;
            return false;
        }
        else
        {
            Spinnaker::ImageProcessor processor;
            processor.SetColorProcessing(Spinnaker::SPINNAKER_COLOR_PROCESSING_ALGORITHM_HQ_LINEAR);
            Spinnaker::ImagePtr convertedImage = processor.Convert(pResultImage, Spinnaker::PixelFormat_Mono8);

            unsigned int rows = convertedImage->GetHeight();
            unsigned int cols = convertedImage->GetWidth();
            unsigned int num_channels = convertedImage->GetNumChannels();
            void *image_data = convertedImage->GetData();
            unsigned int stride = convertedImage->GetStride();
            image = cv::Mat(rows, cols, (num_channels == 3) ? CV_8UC3 : CV_8UC1, image_data, stride).clone();
            
            /**************************
            **   Extract metadata    **
            ***************************/
            // Get timestamp in nanoseconds (already in ns for FLIR)
            auto timestamp_nanoseconds = convertedImage->GetTimeStamp();
            metadata.camera_timestamp = static_cast<uint64_t>(
                static_cast<int64_t>(timestamp_nanoseconds) + g_ptp_correction_ns);
            metadata.updateTimetag();
                        
            // Apply software calibration if PTP not available
            if (!ptp_supported) {
                if (!g_calibration.initialized) {
                    // beginAcquisition() fails without a valid calibration, so this
                    // should not happen -- refuse to publish uncalibrated stamps.
                    adapterLog().error_stream() << "[FlirAdapter::acquireImage] No valid timestamp calibration.";
                    pResultImage->Release();
                    pResultImage = nullptr;
                    return false;
                }
                int64_t pc_ns = (pc_start.time_since_epoch().count() + 
                               pc_end.time_since_epoch().count()) / 2;
                g_calibration.followHostClock();  // host clock stepped since the last frame?
                metadata.camera_timestamp = g_calibration.toHostNs(
                    static_cast<int64_t>(timestamp_nanoseconds), 1000000000LL);
                g_calibration.updateWithSample(timestamp_nanoseconds, pc_ns, 1000000000LL);
            }
            else
            {
                // Runtime re-verification of the PTP clock (see checkPtpLatency())
                checkPtpLatency(pc_end.time_since_epoch().count() - static_cast<int64_t>(metadata.camera_timestamp));
            }
            
            metadata.frameCounter = pResultImage->GetFrameID();
            metadata.width = pResultImage->GetWidth();
            metadata.height = pResultImage->GetHeight();
            
            Spinnaker::GenApi::CEnumerationPtr pixelFormatNode = pFlir->GetNodeMap().GetNode("PixelFormat");
            if (Spinnaker::GenApi::IsReadable(pixelFormatNode))
            {
                Spinnaker::GenApi::CEnumEntryPtr entry = pixelFormatNode->GetCurrentEntry();
                if (Spinnaker::GenApi::IsReadable(entry))
                {
                    std::string pixelFormatName = std::string(entry->GetSymbolic());
                    metadata.pixelFormat = pixelFormatName;
                }
            }

            Spinnaker::GenApi::INodeMap& nodemap = pFlir->GetNodeMap();

            // Exposure (SFNC ExposureTime is in microseconds; the A68 has none
            // readable and gets the frame period)
            Spinnaker::GenApi::CFloatPtr exposureTime = nodemap.GetNode("ExposureTime");
            if (Spinnaker::GenApi::IsReadable(exposureTime))
                metadata.setExposure(static_cast<uint64_t>(exposureTime->GetValue() * 1000.0));
            else
                metadata.setExposure(camera_exposure_time_ns);

            // Gain
            Spinnaker::GenApi::CFloatPtr gain = nodemap.GetNode("Gain");
            if (Spinnaker::GenApi::IsReadable(gain))
                metadata.gain = gain->GetValue();

            result = true;
            ++g_frames_ok;
            logNucResumed();
        }
        pResultImage->Release();
        pResultImage = nullptr;
    }
    catch (Spinnaker::Exception& e)
    {
        if (pResultImage) {
            try { pResultImage->Release(); } catch (...) {}
        }

        // A GetNextImage() timeout surfaces as "Failed waiting for EventData on
        // NEW_BUFFER_DATA event": no frame was delivered, so it is a failure like
        // any other. It used to be reported as success, which made the node
        // publish its pre-filled TEST PATTERN with camera_timestamp 0.
        if (std::string(e.what()).find("Failed waiting for EventData on NEW_BUFFER_DATA event") != std::string::npos)
        {
            ++g_grab_timeouts;
            adapterLog().error_stream() << "[FlirAdapter::acquireImage] No frame received within " << kGrabTimeoutMs << " ms (GetNextImage timeout).";
            checkNucOnTimeout();
            g_flush_before_next_grab = true;
        }
        else
        {
            ++g_grab_errors;
            adapterLog().error_stream() << "[FlirAdapter::acquireImage] Spinnaker exception: " << e.what();
        }
        return false;
    }
    return result;
}

/**
    * @brief Function that handle all camera de-initialization, port closing and Spinnaker clean finishing.
    * @return true or false depending on image acquisition
    */
bool closeCamera()
{
    // Never throws: called from the CameraAdapter destructor, also after a
    // failed or partial init. Camera references must be dropped before the
    // system instance is released.
    std::cout << "[FlirAdapter::closeCamera] Close camera requested." << std::endl;
    bool result = true;
    if (pFlir)
    {
        result = endAcquisition();
        try
        {
            if (pFlir->IsInitialized()) pFlir->DeInit();
        }
        catch (Spinnaker::Exception& e)
        {
            adapterLog().error_stream() << "[FlirAdapter::closeCamera] Spinnaker exception in DeInit: " << e.what();
            result = false;
        }
        pFlir = nullptr;
    }
    try
    {
        flirCamList.Clear();
        if (flir_system)
        {
            std::cout << "[FlirAdapter::closeCamera] Release system." << std::endl;
            flir_system->ReleaseInstance();
            flir_system = nullptr;
        }
    }
    catch (Spinnaker::Exception& e)
    {
        adapterLog().error_stream() << "[FlirAdapter::closeCamera] Spinnaker exception releasing the system: " << e.what();
        result = false;
    }
    catch (...)
    {
        adapterLog().error_stream() << "[FlirAdapter::closeCamera] Unknown exception releasing the system.";
        result = false;
    }
    return result;
}