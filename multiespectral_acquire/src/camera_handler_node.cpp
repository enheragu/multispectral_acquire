/**
 * @file    camera_handler_node.cpp
 * @brief   Simplified camera node that only acquires and publishes images with metadata
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <ros/ros.h>
#include <std_msgs/String.h>
#include <sensor_msgs/Image.h>
#include <image_transport/image_transport.h>
#include <camera_info_manager/camera_info_manager.h>
#include <cv_bridge/cv_bridge.h>

#include "multiespectral_acquire/ImageWithMetadata.h"
#include "core/camera_drivers/camera_adapter.h"
#include "core/utils/logging_utils.h"
#include "core/utils/image_metadata.h"
#include "core/utils/trigger_aligner.h"
#include "ros_utils/package_version.h"
#include "ros_utils/ros_logger.h"

/** Host wall clock (CLOCK_REALTIME) [ns], the time domain of the published stamps */
static int64_t wallNowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}

void fillImageMetadataMsg(const ImageMetadata& meta, multiespectral_acquire::ImageMetadata& msg) {
    msg.camera_timestamp = meta.camera_timestamp;
    msg.exposure_time = meta.exposureTime;
    msg.half_exposure_timestamp = meta.half_exposure_timestamp;
    msg.frame_counter = meta.frameCounter;
    msg.gain = meta.gain;
    msg.width = meta.width;
    msg.height = meta.height;
    msg.pixel_format = meta.pixelFormat;
    msg.timetag = meta.timetag;
    msg.img_name = meta.img_name;
    msg.img_pair_name = meta.img_pair_name;
    msg.dataset_name = meta.dataset_name;
}

class CameraHandlerNode : public CameraAdapter {
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Publisher pub_image_metadata_;
    image_transport::ImageTransport it_;
    image_transport::Publisher it_pub_;
    ros::Publisher cam_info_pub_;
    ros::Publisher time_domain_pub_;
    std::string published_time_domain_;
    std::shared_ptr<camera_info_manager::CameraInfoManager> cinfo_;
    
    ros::Timer timer_;
    std::string topic_name_;
    std::string camera_info_cfg_;
    int64_t max_stamp_host_diff_ns_ = 0;  // <= 0 disables the stamp sanity check
    
    // Self-recovery: after max_consecutive_errors_ frames in a row that could not
    // be published the node shuts down (exit code 1) and roslaunch respawns it,
    // which re-opens and re-calibrates the camera.
    int consecutive_errors_ = 0;
    int max_consecutive_errors_ = 10;
    bool failed_ = false;

    // img_name persistence across respawns (see reserveImageIndices())
    long reserved_img_index_ = 0;
    long img_index_block_ = 1;

    // Phase-aligned triggering (~trigger_align_period > 0, see TriggerAligner):
    // a one-shot wall timer wakes kAlignWakeEarlyNs before the computed trigger
    // instant and the callback sleeps the rest (ROS timers fire with ~ms jitter).
    std::unique_ptr<TriggerAligner> aligner_;
    ros::WallTimer align_timer_;
    int64_t next_trigger_ns_ = 0;
    std::chrono::steady_clock::time_point last_align_report_;
    static constexpr int64_t kAlignWakeEarlyNs = 20LL * 1000000LL;
    static constexpr int64_t kAlignReportPeriodS = 60;
    
public:
    CameraHandlerNode() : nh_(), pnh_("~"), it_(nh_) {
        this->setLogger(std::make_shared<RosLogger>());
        logger_->info_stream() << "[CameraHandlerNode] " << package_version::versionLine("multiespectral_acquire");
        
        pnh_.param<std::string>("image_topic", topic_name_, getType() + "_image");
        pnh_.param<double>("output_frame_rate", frame_rate, 1.0);
        pnh_.param<std::string>("camera_ip", camera_ip, "");
        pnh_.param<std::string>("camera_info_url", camera_info_cfg_, "");
        
        // PTP configuration (set before init)
        bool use_ptp;
        pnh_.param<bool>("use_ptp", use_ptp, true);  // Default: try to use PTP
        force_disable_ptp = !use_ptp;  // Invert logic: use_ptp=false means force_disable=true

        // Basler: one frame per timer tick via software trigger (see CameraOptions)
        pnh_.param<bool>("software_trigger", camera_options.software_trigger, true);

        // GigE stream tuning (see CameraOptions; negative keeps the camera/SDK value)
        int gev_packet_size, gev_packet_delay, stream_packet_resend, stream_buffer_count;
        pnh_.param<int>("gev_packet_size", gev_packet_size, -1);
        pnh_.param<double>("gev_max_throughput_mbps", camera_options.gev_max_throughput_mbps, -1.0);
        pnh_.param<int>("gev_packet_delay", gev_packet_delay, -1);
        pnh_.param<int>("stream_packet_resend", stream_packet_resend, -1);
        pnh_.param<int>("stream_buffer_count", stream_buffer_count, -1);
        camera_options.gev_packet_size = gev_packet_size;
        camera_options.gev_packet_delay = gev_packet_delay;
        camera_options.stream_packet_resend = stream_packet_resend;
        camera_options.stream_buffer_count = stream_buffer_count;
        
        // Frames whose stamp is further than this from the host clock are dropped
        // (seconds, <= 0 disables). See acquisition_cb().
        double max_stamp_host_diff;
        pnh_.param<double>("max_stamp_host_diff", max_stamp_host_diff, 1.0);
        max_stamp_host_diff_ns_ = static_cast<int64_t>(max_stamp_host_diff * 1e9);

        pnh_.param<int>("max_consecutive_errors", max_consecutive_errors_, 10);

        // Phase-aligned triggering: mid-exposure at k * period + phase of the host
        // wall clock (seconds; period <= 0 keeps the free ros::Timer at
        // output_frame_rate). Only for software-triggered cameras.
        double align_period = 0.0, align_phase = 0.0;
        pnh_.param<double>("trigger_align_period", align_period, 0.0);
        pnh_.param<double>("trigger_align_phase", align_phase, 0.0);
        if (align_period > 0.0) {
            aligner_ = std::make_unique<TriggerAligner>(static_cast<int64_t>(std::llround(align_period * 1e9)),
                                                        static_cast<int64_t>(std::llround(align_phase * 1e9)));
        }

        // First img_name index. The launch file sets ~next_img_index to 0 when a
        // session starts; a respawned process finds the value its predecessor
        // reserved and continues from there (roslaunch does not re-apply params
        // on respawn), so files of the same session are never overwritten.
        int next_img_index = 0;
        pnh_.param<int>("next_img_index", next_img_index, 0);
        captured_images = std::max(0, next_img_index);
        reserved_img_index_ = captured_images;
        img_index_block_ = std::max(1L, static_cast<long>(std::ceil(frame_rate)));

        // Session/dataset name for metadata
        std::string dataset_name_param;
        pnh_.param<std::string>("dataset_name", dataset_name_param, getFolderTimetag());
        dataset_name = dataset_name_param;
        
        // Set node name for better logging
        setNodeName(ros::this_node::getName());
        
        logger_->info_stream() << "[CameraHandlerNode] Configured: topic=" << topic_name_ 
                               << ", rate=" << frame_rate << "Hz, session=" << dataset_name
                               << ", max_consecutive_errors=" << max_consecutive_errors_;
        if (captured_images > 0) {
            logger_->warn_stream() << "[CameraHandlerNode] Resuming img_name at " << captured_images
                                   << " (~next_img_index left by a previous process of this session)";
        }
        
        // Publishers
        pub_image_metadata_ = nh_.advertise<multiespectral_acquire::ImageWithMetadata>(topic_name_ + "/image_with_metadata", 1);
        it_pub_ = it_.advertise(topic_name_, 1);
        cam_info_pub_ = nh_.advertise<sensor_msgs::CameraInfo>(topic_name_ + "/camera_info", 1);
        
        // Initialize camera. Failure throws; main() exits with code 1 so that
        // roslaunch respawns the node.
        if (!this->init(frame_rate)) {
            throw std::runtime_error("[CameraHandlerNode] Failed to initialize camera");
        }
        if (!ros::ok()) {
            // Shutdown (e.g. SIGINT) requested during the long camera init:
            // advertise() would return invalid publishers. main() returns and
            // the destructor closes the camera.
            logger_->warn_stream() << "[CameraHandlerNode] Shutdown requested during camera init";
            return;
        }

        publishDeviceInfo(getDeviceInfo());
        
        // Time domain of header.stamp/camera_timestamp, latched so that recorders
        // started later still get it (values documented in camera_adapter.h).
        time_domain_pub_ = pnh_.advertise<std_msgs::String>("time_domain", 1, true);
        publishTimeDomain(getTimeDomain());
        logger_->info_stream() << "[CameraHandlerNode] Time domain: " << published_time_domain_
                               << " (latched on " << time_domain_pub_.getTopic() << ")";

        // Camera info manager
        if (!camera_info_cfg_.empty()) {
            cinfo_ = std::make_shared<camera_info_manager::CameraInfoManager>(nh_, getModelName(), camera_info_cfg_);
        }
        
        // Start acquisition: free-running timer, or phase-aligned one-shot triggers
        if (aligner_) {
            if (std::abs(aligner_->periodNs() / 1e9 * frame_rate - 1.0) > 1e-6) {
                logger_->warn_stream() << "[CameraHandlerNode] trigger_align_period " << aligner_->periodNs() / 1e9
                                       << " s overrides output_frame_rate " << frame_rate << " Hz for the trigger timing";
            }
            logger_->info_stream() << "[CameraHandlerNode] Phase-aligned trigger: mid-exposure at k * "
                                   << aligner_->periodNs() / 1e9 << " s + " << aligner_->phaseNs() / 1e9
                                   << " s of the host wall clock; achieved phase error logged every "
                                   << kAlignReportPeriodS << " s ([TRIGGER-ALIGN])";
            last_align_report_ = std::chrono::steady_clock::now();
            scheduleAlignedTrigger();
        } else {
            timer_ = nh_.createTimer(ros::Duration(1.0/frame_rate), &CameraHandlerNode::acquisition_cb, this);
        }
        
        logger_->info_stream() << "[CameraHandlerNode] " << getName() << " initialized successfully at "
                               << "IP: " << camera_ip << ", Frame Rate: " << frame_rate << " Hz";
    }
    
    /**
     * @brief Camera identity as ~device/{model,serial,firmware,sdk}, read by
     *        session_metadata into session_info.yaml (`devices`). Unknown
     *        fields are left out; values of a previous process are removed.
     */
    void publishDeviceInfo(const DeviceInfo& device) {
        pnh_.deleteParam("device");
        for (const auto& field : {std::make_pair("model", device.model), std::make_pair("serial", device.serial),
                                  std::make_pair("firmware", device.firmware), std::make_pair("sdk", device.sdk)}) {
            if (!field.second.empty()) pnh_.setParam(std::string("device/") + field.first, field.second);
        }
        auto known = [](const std::string& s) { return s.empty() ? std::string("unknown") : s; };
        logger_->info_stream() << "[CameraHandlerNode] Device: " << known(device.model) << ", serial "
                               << known(device.serial) << ", firmware " << known(device.firmware) << ", SDK "
                               << known(device.sdk) << " (" << pnh_.getNamespace() << "/device)";
    }

    /** Publish (latched) the time domain of the stamps */
    void publishTimeDomain(const std::string& domain) {
        std_msgs::String msg;
        msg.data = domain;
        time_domain_pub_.publish(msg);
        published_time_domain_ = domain;
    }

    /** True if the node gave up after too many consecutive errors */
    bool failed() const { return failed_; }

    /**
     * @brief Keep ~next_img_index ahead of every index grabImage() hands out, so
     *        a respawned process continues the numbering instead of overwriting
     *        the files of this session (buffer handlers name ALL sensor files
     *        after the visible camera's img_name). Indices are reserved in blocks
     *        of ~1 s of frames to keep parameter server traffic at ~1 write/s; a
     *        respawn skips at most one block (gaps are harmless, overwrites not).
     */
    void reserveImageIndices() {
        if (captured_images < reserved_img_index_) return;
        reserved_img_index_ = captured_images + img_index_block_;
        pnh_.setParam("next_img_index", static_cast<int>(reserved_img_index_));
    }

    /**
     * @brief Count a frame that could not be published; give up after
     *        max_consecutive_errors_ in a row.
     */
    void onFrameError(const std::string& reason) {
        ++consecutive_errors_;
        logger_->error_stream() << "[CameraHandlerNode] " << reason << " ("
                                << consecutive_errors_ << "/" << max_consecutive_errors_ << " consecutive)";
        if (max_consecutive_errors_ > 0 && consecutive_errors_ >= max_consecutive_errors_ && !failed_) {
            logger_->fatal_stream() << "[CameraHandlerNode] " << consecutive_errors_
                                    << " consecutive errors, shutting down so that roslaunch respawns the node";
            failed_ = true;
            timer_.stop();
            align_timer_.stop();
            ros::shutdown();
        }
    }

    /**
     * @brief Arm the one-shot timer for the next phase-aligned trigger
     */
    void scheduleAlignedTrigger() {
        const int64_t now = wallNowNs();
        next_trigger_ns_ = aligner_->nextTrigger(now);
        const int64_t wait_ns = std::max<int64_t>(0, next_trigger_ns_ - kAlignWakeEarlyNs - now);
        align_timer_ = nh_.createWallTimer(ros::WallDuration(wait_ns / 1e9),
                                           &CameraHandlerNode::alignedTriggerCb, this, true);
    }

    /**
     * @brief Phase-aligned trigger: wait for the exact instant, grab, learn
     *        latency and exposure from the published frame, re-arm.
     */
    void alignedTriggerCb(const ros::WallTimerEvent&) {
        if (failed_) return;

        // Fine wait with a relative (steady) sleep: an absolute wall-clock sleep
        // could hang for as long as a backward clock step.
        const int64_t remaining_ns = next_trigger_ns_ - wallNowNs();
        if (remaining_ns > 2 * kAlignWakeEarlyNs) {
            // The wall clock stepped backward since the timer was armed: re-plan.
            logger_->warn_stream() << "[CameraHandlerNode][TRIGGER-ALIGN] Trigger instant moved " << remaining_ns / 1e6
                                   << " ms into the future (wall clock step?); rescheduling";
            scheduleAlignedTrigger();
            return;
        }
        // Parameter-server write (if due) before the fine wait, so that it is not
        // part of the measured trigger latency.
        reserveImageIndices();
        const int64_t wait_ns = next_trigger_ns_ - wallNowNs();
        if (wait_ns > 0) std::this_thread::sleep_for(std::chrono::nanoseconds(wait_ns));

        const int64_t call_ns = wallNowNs();
        int64_t stamp_ns = 0, exposure_ns = 0;
        if (acquireAndPublish(stamp_ns, exposure_ns)) {
            aligner_->onFrame(call_ns, stamp_ns, exposure_ns);
        }

        if (std::chrono::steady_clock::now() - last_align_report_ >= std::chrono::seconds(kAlignReportPeriodS)) {
            last_align_report_ = std::chrono::steady_clock::now();
            logger_->info_stream() << "[CameraHandlerNode][TRIGGER-ALIGN] last " << kAlignReportPeriodS << " s: "
                                   << aligner_->takeReport();
        }
        if (!failed_) scheduleAlignedTrigger();
    }

    void acquisition_cb(const ros::TimerEvent&) {
        if (failed_) return;
        int64_t stamp_ns = 0, exposure_ns = 0;
        acquireAndPublish(stamp_ns, exposure_ns);
    }

    /**
     * @brief Grab one frame and publish it.
     * @param stamp_ns    published stamp (exposure start, host time domain)
     * @param exposure_ns exposure of the frame
     * @return true if a frame was published
     */
    bool acquireAndPublish(int64_t& stamp_ns, int64_t& exposure_ns) {
        // Start from an empty image: only a frame actually delivered by the driver
        // may be published (a pre-filled test pattern used to leak out whenever
        // the driver reported success without filling the image).
        cv::Mat curr_image;

        ImageMetadata metadata;
        metadata.dataset_name = dataset_name;
        metadata.setROSTimeNowCallback([]() { return static_cast<uint64_t>(ros::Time::now().toNSec()); });

        reserveImageIndices();
        const bool grabbed = grabImage(curr_image, metadata);

        // The driver may change the time domain at run time (FLIR: PTP check
        // failed -> software calibration); republish the latched topic at once.
        const std::string domain = getTimeDomain();
        if (domain != published_time_domain_) {
            logger_->warn_stream() << "[CameraHandlerNode] TIME DOMAIN CHANGED: " << published_time_domain_ << " -> "
                                   << domain << " (republished on " << time_domain_pub_.getTopic() << ")";
            publishTimeDomain(domain);
        }

        if (!grabbed || curr_image.empty()) {
            onFrameError("Failed to grab image");
            return false;
        }

        // Defensive check: a zero stamp means the driver never filled the metadata.
        // Publishing it would hand the buffer handlers a frame they cannot place
        // in time (they then fall back to arrival time and may store it).
        if (metadata.camera_timestamp == 0) {
            onFrameError("Grabbed image has no timestamp; dropping it");
            return false;
        }

        // Never publish a stamp far away from the host clock: it means the camera
        // clock is not what the chosen time domain claims (e.g. PTP lost/stepped
        // mid-session, or the calibration has not caught up with a clock step).
        // Normal values are a few hundred ms at most (exposure + transfer).
        if (max_stamp_host_diff_ns_ > 0) {
            const int64_t diff_ns = static_cast<int64_t>(metadata.camera_timestamp)
                                  - static_cast<int64_t>(ros::WallTime::now().toNSec());
            if (std::llabs(diff_ns) > max_stamp_host_diff_ns_) {
                std::ostringstream reason;
                reason << "Stamp is " << diff_ns / 1e9 << " s away from host time (domain "
                       << getTimeDomain() << "); dropping frame";
                onFrameError(reason.str());
                return false;
            }
        }

        std::string encoding;
        if (curr_image.type() == CV_8UC3) {
            encoding = "bgr8";
        } else if (curr_image.type() == CV_8UC1) {
            encoding = "mono8";
        } else {
            onFrameError("Unsupported image type: " + std::to_string(curr_image.type()));
            return false;
        }
        consecutive_errors_ = 0;
        
        // Publish image (for visualization)
        std_msgs::Header header;
        // Use camera_timestamp in header (ROS convention)
        header.stamp.sec = metadata.camera_timestamp / 1000000000ULL;
        header.stamp.nsec = metadata.camera_timestamp % 1000000000ULL;
        header.frame_id = getName() + "_frame";
        
        sensor_msgs::ImagePtr img_msg = cv_bridge::CvImage(header, encoding, curr_image).toImageMsg();
        it_pub_.publish(img_msg);
        
        // Publish camera info
        if (cinfo_) {
            sensor_msgs::CameraInfo cam_info = cinfo_->getCameraInfo();
            cam_info.header = header;
            cam_info_pub_.publish(cam_info);
        }
        
        // Publish image with metadata (for storage nodes)
        multiespectral_acquire::ImageWithMetadata msg;
        msg.image = *img_msg;
        fillImageMetadataMsg(metadata, msg.metadata);
        msg.metadata.header = header;
        pub_image_metadata_.publish(msg);

        stamp_ns = static_cast<int64_t>(metadata.camera_timestamp);
        exposure_ns = static_cast<int64_t>(metadata.exposureTime);
        return true;
    }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "camera_handler_node");
    ROS_INFO_STREAM("[camera_handler_node] Starting Camera Handler Node for " << getType() << " images");
    // Exit code 1 on init failure (CameraAdapter::init throws) or after too many
    // consecutive grab errors; roslaunch then respawns the node (respawn="true").
    // Catching here also avoids the SIGABRT/core dump of an uncaught exception
    // and lets the destructors close the camera cleanly.
    int rc = 0;
    try {
        CameraHandlerNode node;
        ros::spin();
        if (node.failed()) rc = 1;
    } catch (const std::exception& e) {
        ROS_FATAL_STREAM("[camera_handler_node] Fatal: " << e.what() << ". Exiting with code 1.");
        rc = 1;
    } catch (...) {
        ROS_FATAL("[camera_handler_node] Fatal: unknown exception. Exiting with code 1.");
        rc = 1;
    }
    ros::shutdown();
    return rc;
}
