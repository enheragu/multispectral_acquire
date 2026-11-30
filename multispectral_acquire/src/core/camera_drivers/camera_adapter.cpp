#include <mutex>
#include <iostream>
#include <sstream>
#include <fstream>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <filesystem>

#include "core/utils/image_metadata.h"

#include "camera_adapter.h"

CameraOptions camera_options;

namespace {
/** Until the node sets its logger: one line per message on stderr. */
class StderrLogger : public Logger {
public:
    void debug(const std::string&) override {}
    void info(const std::string& msg) override { std::cerr << msg << std::endl; }
    void warn(const std::string& msg) override { std::cerr << "[WARN] " << msg << std::endl; }
    void error(const std::string& msg) override { std::cerr << "[ERROR] " << msg << std::endl; }
    void fatal(const std::string& msg) override { std::cerr << "[FATAL] " << msg << std::endl; }
};
std::shared_ptr<Logger> g_adapter_logger;
}

Logger& adapterLog()
{
    static StderrLogger fallback;
    return g_adapter_logger ? *g_adapter_logger : fallback;
}

void setAdapterLogger(std::shared_ptr<Logger> logger)
{
    g_adapter_logger = logger;
}

bool CameraAdapter::init(int frame_rate)
{    
    bool result = initCamera(frame_rate, this->camera_ip);
    if(!result) logger_->error_stream() << "[CameraAdapter::init] Could not initialize " << getName() << " camera.";

    if(result) logger_->info_stream() << "[CameraAdapter::init] Initialized " << getName() << " camera.";
    
    result = result && beginAcquisition();

    if(result) logger_->info_stream() << SUCCEED_F << "[CameraAdapter::init] Start image acquisition loop for camera "  << getName() << "." << RESET_F;
    if(!result)
    {
        logger_->fatal_stream() << "[CameraAdapter::init] Camera init image acquisition failed";
        throw std::runtime_error("[CameraAdapter::init] Camera init failed");
    }

    return result;
}

bool CameraAdapter::init_store_folder(std::string output_dataset_path)
{
    this->dataset_name = getFolderTimetag();
    img_path = output_dataset_path+std::string("/")+this->dataset_name+std::string("/")+getType()+std::string("/");
    std::filesystem::create_directories(img_path);
    logger_->info_stream() << "[CameraAdapterROS] Images will be stored in path: " << img_path;

    return true;
}


bool CameraAdapter::changeFrameRate(int frame_rate)
{
    logger_->info_stream() << "[CameraAdapter::changeFrameRate] Closing camera to setup new frame rate to: " << frame_rate;
    bool result = closeCamera();
    this->init(frame_rate);
    return result;
}


CameraAdapter::~CameraAdapter(void)
{   
    // Also runs when a derived constructor throws (failed init), so it must cope
    // with a partially initialized camera and must not throw.
    const std::scoped_lock<std::mutex> lock(camera_mutex);
    bool result = false;
    try
    {
        if (logger_) logger_->info_stream() << "[CameraAdapter::~CameraAdapter] Closing camera " << getName() << " on destructor.";
        result = closeCamera();
    }
    catch (const std::exception& e)
    {
        adapterLog().error_stream() << "[CameraAdapter::~CameraAdapter] Exception closing camera: " << e.what();
    }
    catch (...)
    {
        adapterLog().error_stream() << "[CameraAdapter::~CameraAdapter] Unknown exception closing camera.";
    }
    if (!logger_) return;
    if(!result) logger_->error_stream() << "[CameraAdapter::~CameraAdapter] Could not finish correctly " << getName() << " camera.";
    if(result) logger_->info_stream() << "[CameraAdapter::~CameraAdapter] Correctly finished " << getName() << " camera.";
}

bool CameraAdapter::grabImage(cv::Mat& curr_image, ImageMetadata& metadata)
{
    logger_->debug_stream() << "[CameraAdapter::grabImage] Command to acquire image.";
    const std::scoped_lock<std::mutex> lock(camera_mutex);
    bool result =  acquireImage(curr_image, metadata);

    std::ostringstream oss;
    oss << std::setfill('0') << std::setw(7) << this->captured_images;
    metadata.img_name = oss.str();
    this->captured_images++;

    logger_->debug_stream() << "[CameraAdapter::grabImage] Aquired image.";
    if(!result) logger_->error_stream() << "[CameraAdapter::grabImage] Could not acquire image from " << getName() << " camera.";
    return result;
}
