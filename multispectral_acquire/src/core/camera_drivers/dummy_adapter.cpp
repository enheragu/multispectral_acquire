/**
 * This is a Dummy adapter that includes the definition of necessary functions to compile and run while doing nothing :)
 */


#include <chrono>
#include <cstdlib>
#include <random>
#include <thread>

#include "camera_adapter.h"
#include "core/utils/image_metadata.h"

/**
 * Test knobs (environment variables, dummy adapter only) to emulate a
 * software-triggered camera, e.g. for the phase-aligned trigger tests:
 *   DUMMY_LATENCY_MS       exposure starts this long after the acquire call (default 0)
 *   DUMMY_JITTER_MS        +- uniform jitter on that latency (default 0)
 *   DUMMY_EXPOSURE_MS      exposure time (default 0.01 = 10 us, the old fixed value)
 *   DUMMY_EXPOSURE_ALT_MS  second exposure value to switch to (default: none)
 *   DUMMY_EXPOSURE_SWITCH  frames between exposure switches (default 0 = never)
 *   DUMMY_TRANSFER_MS      readout/transfer time after the exposure ends (default 0)
 * The call returns once the emulated frame is "received" (latency + exposure
 * + transfer), like a real grab.
 */
static double envMs(const char* name, double fallback)
{
    const char* value = std::getenv(name);
    return value ? std::atof(value) : fallback;
}

// Global variable to control PTP behavior (set by camera_handler_node)
bool force_disable_ptp = false;

bool aquisition_status = false;
int frame_id = 0;
std::string camera_name = "Default:Dummy";  // Display name (usually ROS node name)
std::string model_name = "DummyCamera";  // Camera model name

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
    return camera_name;
}

/**
 * @brief Get the camera model name
 */
std::string getModelName()
{
    return model_name;
}

/**
 * @brief Return image type to store it correctly
 */
std::string getType()
{
    return "dummy";
}

/**
 * @brief Time domain of the published stamps (see camera_adapter.h): synthetic
 *        host-clock stamps, not related to any exposure.
 */
std::string getTimeDomain()
{
    return time_domain::kUncalibrated;
}

/**
 * @brief Identity of the camera (see camera_adapter.h): only the model is known
 */
DeviceInfo getDeviceInfo()
{
    DeviceInfo info;
    info.model = model_name;
    return info;
}



/**
 * @brief Function that handle all Basler initializacion and configuration.
 * @return true or false depending on image acquisition
 */
bool initCamera(int frame_rate, std::string camera_ip)
{   
    int result = false;

    adapterLog().info_stream() << "[DummyAdapter::initCamera] Dummy camera detected with " <<std::string(camera_ip) << " IP.";
    std::cout << "[DummyAdapter::initCamera] Acquisition mode set to continuous with " << std::to_string(frame_rate) << " frame rate." << std::endl;

    result = true;

    return result;
}

/**
 * @brief Function that handle acquisition init. Note that it has to start after all configuration is set.
 * @return true or false depending on image acquisition result
 */
bool beginAcquisition()
{
    if (!aquisition_status)
    {
        std::cout << "[DummyAdapter::beginAcquisition] Starting acquisition." << std::endl;
        aquisition_status = true;
    }
    else
    {
        std::cout << "[DummyAdapter::beginAcquisition] Acquisition already started." << std::endl;
    }
    return true;
}

/**
 * @brief Function that handle acquisition end.
 */
bool endAcquisition()
{
    if (aquisition_status)
    {
        std::cout << "[DummyAdapter::endAcquisition] End acquisition." << std::endl;
        aquisition_status = false;
    }
    else
    {
        std::cout << "[DummyAdapter::endAcquisition] Acquisition is not running." << std::endl;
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
    std::cout << "[DummyAdapter::acquireImage]" << std::endl;
    

    /****************************
    **   Set dummy metadata    **
    *****************************/
    // Emulated trigger -> exposure -> transfer (see the test knobs above)
    static const double latency_ms = envMs("DUMMY_LATENCY_MS", 0.0);
    static const double jitter_ms = envMs("DUMMY_JITTER_MS", 0.0);
    static const double exposure_ms = envMs("DUMMY_EXPOSURE_MS", 0.01);
    static const double exposure_alt_ms = envMs("DUMMY_EXPOSURE_ALT_MS", -1.0);
    static const int exposure_switch = static_cast<int>(envMs("DUMMY_EXPOSURE_SWITCH", 0.0));
    static const double transfer_ms = envMs("DUMMY_TRANSFER_MS", 0.0);
    static std::mt19937 rng(1);
    std::uniform_real_distribution<double> jitter(-jitter_ms, jitter_ms);

    const auto call = std::chrono::system_clock::now();
    const double this_latency_ms = std::max(0.0, latency_ms + (jitter_ms > 0 ? jitter(rng) : 0.0));
    const bool use_alt = exposure_alt_ms > 0 && exposure_switch > 0 && (frame_id / exposure_switch) % 2 == 1;
    const double this_exposure_ms = use_alt ? exposure_alt_ms : exposure_ms;

    // Set timestamps: exposure start in host time
    auto start = call + std::chrono::nanoseconds(static_cast<int64_t>(this_latency_ms * 1e6));
    auto nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(start.time_since_epoch()).count();
    metadata.camera_timestamp = static_cast<uint64_t>(nanos);
    
    metadata.frameCounter = frame_id++;
    metadata.width = 640;
    metadata.height = 480;
    metadata.pixelFormat = "CV_8UC1";
    metadata.setExposure(static_cast<uint64_t>(this_exposure_ms * 1e6));  // ns, also sets half_exposure_timestamp

    const double grab_ms = this_latency_ms + this_exposure_ms + transfer_ms;
    if (grab_ms > 0.05) std::this_thread::sleep_until(call + std::chrono::nanoseconds(static_cast<int64_t>(grab_ms * 1e6)));

    image = cv::Mat::zeros(metadata.height, metadata.width, CV_8UC1);

    return true;
}

/**
 * @brief Function that handle all camera de-initialization
 * @return true or false depending on image acquisition
 */
bool closeCamera()
{
    std::cout << "[DummyAdapter::closeCamera] Close camera requested." << std::endl;
    return true;
}