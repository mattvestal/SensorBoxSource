/* Copyright © 2023 Tactical Research Pty Ltd - All Rights Reserved
* This source code has been developed as (Foreground) Project IP
 * as part of University of Canberra contract for the supply of goods and services,
* with Tactical Research Pty Ltd, executed 14 June 2021.
* You may use, distribute and modify this code under the
* terms of Section 14 of the Contract, specifically refer to
* Paragraphs 14.3 Licenses and 14.5 Commercialisation.
* 
* 
* Copyright (c) 2017 WAVE Laboratory
*/

#include "ximea_ros_cam/ximea_ros_cam.hpp"
#include <chrono>

#include <sensor_msgs/fill_image.hpp>

namespace ximea_ros_cam {

std::map<std::string, int> XimeaROSCam::ImgFormatMap = {
    {"XI_MONO8",      XI_MONO8},
    {"XI_MONO16",     XI_MONO16},
    {"XI_RGB24",      XI_RGB24},
    {"XI_RGB32",      XI_RGB32},
    {"XI_RGB_PLANAR", XI_RGB_PLANAR},
    {"XI_RAW8",       XI_RAW8},
    {"XI_RAW16",      XI_RAW16}
};

std::map<std::string, int> XimeaROSCam::BytesPerPixelMap = {
    {"XI_MONO8",      1},
    {"XI_MONO16",     2},
    {"XI_RGB24",      3},
    {"XI_RGB32",      4},
    {"XI_RGB_PLANAR", 3},
    {"XI_RAW8",       1},
    {"XI_RAW16",      2}
};

std::map<std::string, std::string> XimeaROSCam::ImgEncodingMap = {
    {"XI_MONO8",      "mono8"},
    {"XI_MONO16",     "mono16"},
    {"XI_RGB24",      "bgr8"},
    {"XI_RGB32",      "bgra8"},
    {"XI_RGB_PLANAR", "not_applicable"},
    {"XI_RAW8",       "mono8"},
    {"XI_RAW16",      "mono16"}
};

// -- Camera Models    -- //
// -- 0 = MQ013CG-E2   -- //
// --                  -- //

std::map<int, int> XimeaROSCam::CamMaxPixelWidth = { {0, 2048} };
std::map<int, int> XimeaROSCam::CamMaxPixelHeight = { {0, 1088} };

XimeaROSCam::XimeaROSCam()
    : rclcpp::Node("ximea_ros_cam"),
      diag_updater(this)
{
    this->img_count_ = 0;                   // assume 0 images published
    this->cam_framerate_control_ = false;
    this->cam_white_balance_mode_ = 0;
    this->cam_trigger_mode_ = 0;
    this->is_active_ = false;
    this->xi_h_ = NULL;
    this->cam_info_loaded_ = false;
    this->age_min = 0.0;

    onInit();
}

XimeaROSCam::~XimeaROSCam() {
    // Init variables
    XI_RETURN xi_stat;

    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Shutting down ximea_ros_cam node...");
    // Stop acquisition and close device if handle is available
    if (this->xi_h_ != NULL) {
        // Stop image acquisition
        this->is_active_ = false;
        xi_stat = xiStopAcquisition(this->xi_h_);

        // Close camera device
        xiCloseDevice(this->xi_h_);
        this->xi_h_ = NULL;

        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Closed device: " << this->cam_serialno_);
    }
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "ximea_ros_cam node shutdown complete.");

    // To avoid warnings
    (void)xi_stat;
}


// onInit() - on the initialization of the nodelet (not the class)
void XimeaROSCam::onInit() {
    // Report start of function
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Initializing Nodelet ... ");

    // Execute initialization functions
    this->initNodeHandles();

    // Camera initialization
    this->initCam();

    // Diagnostics
    this->initDiagnostics();

    // Publishers and Subscriptions
    this->initPubs();

    // Timer callback for camera capture (after camera is initialized)
    this->initTimers();

    // Initialize image storage parameters
    this->initStorage();

    // Report end of function
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "... Nodelet Initialized. Waiting for Input...");
}

// initNodeHandles() - initialize the private/public node handles
void XimeaROSCam::initNodeHandles() {
    // Report start of function
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loading Node Handles ... ");

    // get public/private node handle
    // this->public_nh_ = this->getNodeHandle();
    // this->private_nh_ = this->getPrivateNodeHandle();

    // Report end of function
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "... Node Handles Loaded. ");
}

void XimeaROSCam::initDiagnostics() {
    if (this->enable_diagnostics) {
        this->frequency_min =
            this->pub_frequency - this->pub_frequency_tolerance;
        this->frequency_max =
            this->pub_frequency + this->pub_frequency_tolerance;
        this->diag_updater.setHardwareID(this->cam_name_);
        this->cam_pub_diag =
            std::make_shared<diagnostic_updater::TopicDiagnostic>(
                std::string(get_namespace()) + "/image_raw",
                this->diag_updater,
                diagnostic_updater::FrequencyStatusParam(
                    &this->frequency_min, &this->frequency_max,
                    0.0, 20),
                diagnostic_updater::TimeStampStatusParam(
                    this->age_min, this->age_max));
    }
}

// initPubs() - initialize the publishers
void XimeaROSCam::initPubs() {
    // Report start of function
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loading Publishers ... ");
    cam_img_counter_pub_ = create_publisher<std_msgs::msg::UInt32>(
        "image_count",
        rclcpp::QoS(1)
    );

    // this->private_nh_.advertise<std_msgs::UInt32>(
    //         "image_count", 0);


    publish_xi_image_info_ = declare_parameter("publish_xi_image_info", false);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "publish_xi_image_info: " << publish_xi_image_info_);

    if(publish_xi_image_info_) {
        cam_xi_image_info_pub_ =
            create_publisher<ximea_ros_cam::msg::XiImageInfo>(
                "xi_image_info",
                rclcpp::QoS(1)
            );
    }

    // Report end of function
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "... Publishers Loaded. ");
}

// initTimers() - initialize the timers
void XimeaROSCam::initTimers() {
    // Report start of function
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loading Timers ... ");

    // Load camera polling callback timer ((Ensure that with multiple cameras,
    // each time is about 2 seconds spaced apart)
    xi_open_device_cb_ = create_wall_timer(
        std::chrono::seconds(poll_time_),
        std::bind(&XimeaROSCam::openDeviceCb, this)
    );
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "xi_open_device_cb_: " << xi_open_device_cb_);

    // Load camera frame capture callback timer
    t_frame_cb_ = create_wall_timer(
        std::chrono::seconds(poll_time_frame_),
        std::bind(&XimeaROSCam::frameCaptureCb, this)
    );
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "t_frame_cb_: " << t_frame_cb_);

    // Report end of function
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "... Timers Loaded.");
}

void XimeaROSCam::initStorage() {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loading Image Storage ... ");

    image_directory_ = declare_parameter<std::string>("image_directory", "NO_PATH");

    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "image_directory: " << image_directory_);

    save_disk_ = declare_parameter("save_disk", false);

    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "save_disk: " << save_disk_);

    calib_mode_ = declare_parameter("calib_mode", false);

    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "calib_mode: " << calib_mode_);


    // Initialize directory paths
    boost::filesystem::path main_dir(image_directory_);

    if (calib_mode_) {
        trigger_sub_ = create_subscription<std_msgs::msg::Empty>(
            "camera/save_image",
            rclcpp::QoS(1),
            std::bind(&XimeaROSCam::triggerCb, this, std::placeholders::_1)
        );

        // directory that holds calibration images
        boost::filesystem::path calib_dir = main_dir /
                                            (this->cam_name_ + "/calib/");
        png_path_ = calib_dir.string();
        if (!boost::filesystem::create_directories(calib_dir))
        {
            // failed to create directory, exit ROS and explain.
            RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "ERROR: unable to create directory: " << this->png_path_);
            RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Please make sure that the image_directory "
                         << "parameter is set to a folder with the proper "
                         << "permissions in the config file.");
            rclcpp::shutdown();
        }

        save_trigger_ = false;
    }

    // directory that holds video stream images
    if (this->save_disk_) {
        boost::filesystem::path img_stream_dir = main_dir /
                                                 (this->cam_name_ + "/stream/");
        this->bin_path_ = img_stream_dir.string();
        if (!boost::filesystem::create_directories(img_stream_dir))
        {
            // failed to create directory, exit ROS and explain.
            RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "ERROR: unable to create directory: " << this->bin_path_);
            RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Please make sure that the image_directory "
                         << "parameter is set to a folder with the proper "
                         << "permissions in the config file.");
            rclcpp::shutdown();
        }
    }

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Image Storage Loaded.");
}

void XimeaROSCam::initCam() {
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loading Camera Configuration");

    // Assume that all of the config is embedded in the camera private namespace
    // Load all parameters and store them into their corresponding vars

    //      -- apply camera name --
    cam_name_ = declare_parameter("cam_name", "INVALID");
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_name: " << cam_name_);
    //      -- apply camera specific parameters --
    cam_serialno_ = declare_parameter<std::string>("serial_no", "INVALID");
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "serial number: " << cam_serialno_);
    cam_frameid_ = declare_parameter("frame_id", std::string("INVALID"));
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "frame id: " << cam_frameid_);
    cam_calib_file_ = declare_parameter( "calib_file", std::string("INVALID"));
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "calibration file: " << cam_calib_file_);
    poll_time_ = declare_parameter("poll_time", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "poll_time: " << poll_time_);
    poll_time_frame_ = declare_parameter("poll_time_frame", 0.01);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "poll_time_frame: " << poll_time_frame_);

    // Diagnostics
    enable_diagnostics = declare_parameter("enable_diagnostics", true);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "enable_diagnostics: " << enable_diagnostics);
    pub_frequency = declare_parameter("pub_frequency",  10.0);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "pub_frequency: " << pub_frequency);
    pub_frequency_tolerance = declare_parameter("pub_frequency_tolerance", 0.3);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "pub_frequency_tolerance: " << pub_frequency_tolerance);
    age_max = declare_parameter("data_age_max", 0.1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "data_age_max: " << age_max);

    //      -- apply compressed image parameters (from image_transport) --
    cam_compressed_format_ = declare_parameter( "image_transport_compressed_format", std::string("INVALID"));
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "image_transport_compressed_format: "
        << cam_compressed_format_);
    cam_compressed_jpeg_quality_ = declare_parameter( "image_transport_compressed_jpeg_quality", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "image_transport_compressed_jpeg_quality: "
        << cam_compressed_jpeg_quality_);
    cam_compressed_png_level_ = declare_parameter( "image_transport_compressed_png_level", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "image_transport_compressed_png_level: "
        << cam_compressed_png_level_);

    //      -- apply image format parameters --
    cam_format_ = declare_parameter( "format",
        std::string("INVALID"));
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "format: " << cam_format_);
    cam_format_int_ = ImgFormatMap[cam_format_];
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "format_int: " << cam_format_int_);
    cam_bytesperpixel_ = BytesPerPixelMap[cam_format_];
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_bytesperpixel_: " << cam_bytesperpixel_);
    cam_encoding_ = ImgEncodingMap[cam_format_];
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_encoding_: " << cam_encoding_);

    //      -- apply bandwidth parameters --
    cam_num_in_bus_ = declare_parameter("num_cams_in_bus", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_num_in_bus_: " << cam_num_in_bus_);
    cam_bw_safetyratio_ = declare_parameter("bw_safetyratio", -1.0f);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_bw_safetyratio_: " << cam_bw_safetyratio_);

    //      -- apply triggering parameters --
    cam_trigger_mode_ = declare_parameter("cam_trigger_mode", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_trigger_mode_: " << cam_trigger_mode_);
    cam_hw_trigger_edge_ = declare_parameter("hw_trigger_edge", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_hw_trigger_edge_: " << cam_hw_trigger_edge_);

    //      -- apply framerate (software cap) parameters --
    cam_framerate_control_ = declare_parameter( "frame_rate_control", false);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_framerate_control_: " << cam_framerate_control_);
    cam_framerate_set_ = declare_parameter("frame_rate_set", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_framerate_set_: " << cam_framerate_set_);
    cam_img_cap_timeout_ = declare_parameter( "img_capture_timeout", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_img_cap_timeout_: " << cam_img_cap_timeout_);

    //      -- apply exposure parameters --
    cam_autoexposure_ = declare_parameter("auto_exposure", false);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_autoexposure_: " << cam_autoexposure_);
    cam_manualgain_ = declare_parameter("manual_gain", -1.0f);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_manualgain_: " << cam_manualgain_);
    cam_exposure_time_ = declare_parameter("exposure_time", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_exposure_time_: " << cam_exposure_time_);
    cam_autoexposure_priority_ = declare_parameter( "auto_exposure_priority", -1.0f);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_autoexposure_priority_: "
        << cam_autoexposure_priority_);
    cam_autotime_limit_ = declare_parameter("auto_time_limit", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_autotime_limit_: " << cam_autotime_limit_);
    cam_autogain_limit_ = declare_parameter( "auto_gain_limit", -1.0f);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_autogain_limit_: " << cam_autogain_limit_);

    //      -- apply white balance parameters --
    cam_white_balance_mode_ = declare_parameter( "white_balance_mode", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_white_balance_mode_: "
        << cam_white_balance_mode_);
    cam_white_balance_coef_r_ = declare_parameter( "white_balance_coef_red", -1.0f);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_white_balance_coef_r_: "
        << cam_white_balance_coef_r_);
    cam_white_balance_coef_g_ = declare_parameter( "white_balance_coef_green", -1.0f);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_white_balance_coef_g_: "
        << cam_white_balance_coef_g_);
    cam_white_balance_coef_b_ = declare_parameter( "white_balance_coef_blue", -1.0f);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_white_balance_coef_b_: "
        << cam_white_balance_coef_b_);

    //      -- apply ROI parameters --
    cam_roi_left_ = declare_parameter("roi_left", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_roi_left_: " << cam_roi_left_);
    cam_roi_top_ = declare_parameter("roi_top", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_roi_top_: " << cam_roi_top_);
    cam_roi_width_ = declare_parameter("roi_width", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_roi_width_: " << cam_roi_width_);
    cam_roi_height_ = declare_parameter("roi_height", -1);
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "cam_roi_height_: " << cam_roi_height_);

    // Other basic init values
    is_active_ = false;
    xi_h_ = NULL;

    rclcpp::NodeOptions options;
    auto node = rclcpp::Node::make_shared("image_publisher", options);
    cam_it_ = std::make_shared<image_transport::ImageTransport>(node);
    cam_pub_ = cam_it_->advertise("camera/image", 1);

    // set_parameter({"/image_raw/compressed/format", cam_compressed_format_});
    // set_parameter({"/image_raw/compressed/jpeg_quality", cam_compressed_jpeg_quality_});
    // set_parameter({"/image_raw/compressed/png_level", cam_compressed_png_level_});

    // only load and publish calib file if it isn't empty
    // assume camera info is not loaded
    // Setup camera info manager for calibration
    cam_info_loaded_ = false;
    cam_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(this);
    if (cam_info_manager_->loadCameraInfo(cam_calib_file_))
    {
        cam_info_loaded_ = true;
    }
    // loaded camera info properly
    if (cam_info_loaded_)
    {
        // advertise
        cam_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", rclcpp::QoS(1));
    }

    // Enable auto bandwidth calculation to ensure bandwidth limiting and
    // framerate setting are supported
    xiSetParamInt(0, XI_PRM_AUTO_BANDWIDTH_CALCULATION, XI_ON);
}

void XimeaROSCam::openCam() {

    // Init variables
    XI_RETURN xi_stat;

    // leave if there isn't a valid handle
    if (this->xi_h_ == NULL) { return; }

    // Apply parameters to camera
    //      -- Set image format --
    xi_stat = xiSetParamInt(this->xi_h_,
                            XI_PRM_IMAGE_DATA_FORMAT,
                            this->cam_format_int_);

    // //      -- Set auto white balance if requested --
    // if (this->cam_auto_white_balance_) {
    //     xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_AUTO_WB, 1);
    // } else {
    //     xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_AUTO_WB, 0);
    // }

    //      -- White balance mode --
    // Note: Setting XI_PRM_MANUAL right before or after setting coeffs
    // actually overrides the coefficients! This is because calculating
    // the manual coeffs takes time, so when the coefficients are set,
    // they will be overwritten once the manual coeff values are calculated.
    // This also is the same when XI_PRM_MANUAL is set to 0 as well.
    if (this->cam_white_balance_mode_ == 2) {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "WHITE BALANCE MODE SET TO AUTO.");
        xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_AUTO_WB, 1);
    } else if (this->cam_white_balance_mode_ == 1) {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "WHITE BALANCE MODE SET TO APPLY COEFFS.");
        xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_AUTO_WB, 0);
        xi_stat = xiSetParamFloat(this->xi_h_, XI_PRM_WB_KR,
                                  this->cam_white_balance_coef_r_);
        xi_stat = xiSetParamFloat(this->xi_h_, XI_PRM_WB_KG,
                                  this->cam_white_balance_coef_g_);
        xi_stat = xiSetParamFloat(this->xi_h_, XI_PRM_WB_KB,
                                  this->cam_white_balance_coef_b_);
    } else if (this->cam_white_balance_mode_ == 0) {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "WHITE BALANCE MODE SET TO NONE.");
        xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_AUTO_WB, 0);
    } else {
        // should not be here!
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "WHITE BALANCE MODE IS NOT 0 TO 2!");
    }

    // error handling
    //TODO(carloswanguw) Add error handling for xi_stat
    // errorHandling(stat, "image_format");

    // //      -- Set image trigger mode --
    //TODO(carloswanguw) Add hardware triggering mode here
    // // Setup trigger mode
    // xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_TRG_SOURCE, XI_TRG_SOFTWARE);
    // // If software trigger, this is to send a software trigger to the cam
    // xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_TRG_SOFTWARE, 1);
    // errorHandling(xi_stat, "Error During triggering");

    // Camera hardware trigger mode enabled?
    if (this->cam_trigger_mode_ == 2) {
        if (this->cam_hw_trigger_edge_ == 0) {
            // Select trigger to be rising edge
            xi_stat = xiSetParamInt(this->xi_h_,
                                    XI_PRM_TRG_SOURCE, XI_TRG_EDGE_RISING);
        } else if (this->cam_hw_trigger_edge_ == 1) {
            // Select trigger to be falling edge
            xi_stat = xiSetParamInt(this->xi_h_,
                                    XI_PRM_TRG_SOURCE, XI_TRG_EDGE_FALLING);
        } else { // default to rising
            // Select trigger to be rising edge
            xi_stat = xiSetParamInt(this->xi_h_,
                                    XI_PRM_TRG_SOURCE, XI_TRG_EDGE_RISING);

        }

        // Select input pin 1 to be for GP input trigger
        xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_GPI_SELECTOR, 1);
        xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_GPI_MODE, XI_GPI_TRIGGER);
    } else if (this->cam_trigger_mode_ == 1) {
        // Select software triggering
        // NOT FULLY IMPLEMENTED YET
        xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_TRG_SOURCE, XI_TRG_SOFTWARE);
    } else {
        // Disable any triggering
        xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_TRG_SOURCE, XI_TRG_OFF);
    }

    //      -- Set exposure --
    // If auto exposure is set to 0, then set manual exposure, otherwise set
    // auto exposure.
    //      -- Set manual exposure --
    if (!this->cam_autoexposure_) {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Setting manual exposure: EXPOSURE AMOUNT: " <<
                        this->cam_exposure_time_ << " GAIN: " <<
                        this->cam_manualgain_);
        // manual exposure
        xi_stat = xiSetParamInt(this->xi_h_,
                                XI_PRM_AEAG,
                                0);
        xi_stat = xiSetParamInt(this->xi_h_,
                                XI_PRM_EXPOSURE,
                                this->cam_exposure_time_);
        // exposure gain limit
        xi_stat = xiSetParamFloat(this->xi_h_,
                                  XI_PRM_GAIN,
                                  this->cam_manualgain_);
    //      -- Set auto exposure --
    } else {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Setting auto exposure: EXPOSURE TIME LIMIT: " <<
                        this->cam_autotime_limit_ << " GAIN LIMIT: " <<
                        this->cam_autogain_limit_ << " AUTO PRIORITY: " <<
                        this->cam_autoexposure_priority_);
        // auto exposure
        xi_stat = xiSetParamInt(this->xi_h_,
                                XI_PRM_AEAG,
                                1);
        // auto priority
        xi_stat = xiSetParamFloat(this->xi_h_,
                                  XI_PRM_EXP_PRIORITY,
                                  this->cam_autoexposure_priority_);
        // auto exposure time limit
        xi_stat = xiSetParamFloat(this->xi_h_,
                                  XI_PRM_AE_MAX_LIMIT,
                                  this->cam_autotime_limit_);
        // auto exposure gain limit
        xi_stat = xiSetParamFloat(this->xi_h_,
                                  XI_PRM_AG_MAX_LIMIT,
                                  this->cam_autogain_limit_);
    }

    // Check bounds
    if (this->cam_roi_left_   < 0 ||
        this->cam_roi_top_    < 0 ||
        this->cam_roi_width_  < 0 ||
        this->cam_roi_height_ < 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Out of Bounds!");
        // Out of bounds, throw error here
        return;
    }

    // Set ROI
    xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_WIDTH, this->cam_roi_width_);
    xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_HEIGHT, this->cam_roi_height_);
    xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_OFFSET_X, this->cam_roi_left_);
    xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_OFFSET_Y, this->cam_roi_top_);
    // xiGetParamInt(xiH_, XI_PRM_WIDTH XI_PRM_INFO_INCREMENT, &tmp);
    // std::cout << "width increment " << tmp << std::endl;

    //      -- Limit bandwidth based on amount of cameras per hub --
    // If

    // Compute available bandwidth for this camera
    int avail_bw = 0;           // Mbits per second
    xi_stat = xiGetParamInt(this->xi_h_, XI_PRM_AVAILABLE_BANDWIDTH, &avail_bw);

    // If we have more than one camera per bus/controller, we divide the
    // available bw to accomodate for the same amount of cameras
    if (this->cam_num_in_bus_ > 1) {
        avail_bw = (int) ((double)avail_bw / (double)this->cam_num_in_bus_);
    }

    // Set bandwidth limit for camera and apply a safety ratio
    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Limiting bandwidth to: " <<
            (int)((float)avail_bw*this->cam_bw_safetyratio_) << " Mbits/sec");
    xi_stat = xiSetParamInt(this->xi_h_,
                            XI_PRM_LIMIT_BANDWIDTH,
                            (int)((float)avail_bw*this->cam_bw_safetyratio_));
    xi_stat = xiSetParamInt(this->xi_h_, XI_PRM_LIMIT_BANDWIDTH_MODE , XI_ON);


    //      -- Framerate control  --
    // For information purposes, obtain min and max calculated possible fps
    xi_stat = xiGetParamFloat(this->xi_h_,
                              XI_PRM_FRAMERATE XI_PRM_INFO_MIN,
                              &this->min_fps_);
    xi_stat = xiGetParamFloat(this->xi_h_,
                              XI_PRM_FRAMERATE XI_PRM_INFO_MAX,
                              &this->max_fps_);

    // If we are not in trigger mode, determine if we want to limit fps
    if (this->cam_trigger_mode_ == 0) {
        if (this->cam_framerate_control_) {
            RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Setting frame rate control to: " <<
                        this->cam_framerate_set_ << " Hz");

            xi_stat = xiSetParamInt(this->xi_h_,
                                    XI_PRM_ACQ_TIMING_MODE,
                                    XI_ACQ_TIMING_MODE_FRAME_RATE);
            // Apply frame rate (we assume MQ camera here)
            xi_stat = xiSetParamInt(this->xi_h_,
                                      XI_PRM_FRAMERATE,
                                      this->cam_framerate_set_);
        } else {
            // default to free run
            xi_stat = xiSetParamInt(this->xi_h_,
                                    XI_PRM_ACQ_TIMING_MODE,
                                    XI_ACQ_TIMING_MODE_FREE_RUN);
        }
    }

    //      -- Optimize transport buffer commit/size based on payload  --
    // // For usb controllers that can handle it...
    // src: https://www.ximea.com/support/wiki/apis/Linux_USB30_Support
    // xiSetParamInt(handle, XI_PRM_ACQ_TRANSPORT_BUFFER_COMMIT, 32);
    // xiGetParamInt( handle, XI_PRM_ACQ_TRANSPORT_BUFFER_SIZE XI_PRM_INFO_MAX,
    //  &buffer_size);
    // xiSetParamInt(handle, XI_PRM_ACQ_TRANSPORT_BUFFER_SIZE, buffer_size);

    // // For high frame rate performance
    // src: https://www.ximea.com/support/wiki/usb3/...
    //      ...How_to_optimize_software_performance_on_high_frame_rates

    //      -- Start camera acquisition --
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Starting Acquisition...");
    xi_stat = xiStartAcquisition(this->xi_h_);
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Acquisition started...");

    this->is_active_ = true;                    // set active to be true

    // To avoid warnings
    (void)xi_stat;
}

void XimeaROSCam::openDeviceCb() {
    XI_RETURN xi_stat;

    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Polling Ximea Cam. Serial #: " << this->cam_serialno_);

    xi_stat = xiOpenDeviceBy(XI_OPEN_BY_SN,
            this->cam_serialno_.c_str(),
            &this->xi_h_);

    if (xi_stat == XI_OK && this->xi_h_ != NULL) {
        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Poll successful. Loading serial #: "
                        << this->cam_serialno_);
        this->xi_open_device_cb_->cancel();
        XimeaROSCam::openCam();
    }

    // To avoid warnings
    (void)xi_stat;
}

// Start aquiring data
void XimeaROSCam::frameCaptureCb() {
    // Init variables
    XI_RETURN xi_stat;
    XI_IMG xi_img;
    char *img_buffer;
    int img_buf_size;
    rclcpp::Time timestamp;
    std::string time_str;

    xi_img.size = sizeof(XI_IMG);
    xi_img.bp = NULL;
    xi_img.bp_size = 0;


    // Acquisition started
    if (this->is_active_) {
        // Acquire image
        xi_stat = xiGetImage(this->xi_h_,
                             this->cam_img_cap_timeout_,
                             &xi_img);
        // Add timestamp
        // Here we input the CPU time (ros::Time::now())
        // During simulation, we can use WALLTIME
        timestamp = rclcpp::Clock().now();

        // Was the image retrieval successful?
        if (xi_stat == XI_OK) {
            auto c = rclcpp::Clock();
            RCLCPP_DEBUG_STREAM_THROTTLE(rclcpp::get_logger("rclcpp"), c, 3,
                "Capturing image from Ximea camera serial no: "
                << this->cam_serialno_
                << ". WxH: "
                << xi_img.width
                << " x "
                << xi_img.height << ".");
            // Setup image
            img_buffer = reinterpret_cast<char *>(xi_img.bp);
            img_buf_size = xi_img.width * xi_img.height
                           * this->cam_bytesperpixel_;

            // Correctly format time as a string
//            time_str = this->formatTimeString(timestamp.);

            // Save image as binary file
            if (this->save_disk_) {
                std::string bin_path = this->bin_path_ + time_str + "_" +
                                       this->cam_name_ + ".bin";

                if (this->saveToDisk(img_buffer, img_buf_size, bin_path)) {
                    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Saved image to: " << bin_path);
                }
                else {
                    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Failed to save image: " << bin_path);
                }
            }
            // Publish as ROS message
            else {
                sensor_msgs::msg::Image img;

                // Populate ROS message
                sensor_msgs::fillImage(img,
                                       this->cam_encoding_,
                                       xi_img.height,
                                       xi_img.width,
                                       xi_img.width * this->cam_bytesperpixel_,
                                       img_buffer);
                img.header.frame_id = this->cam_frameid_;
                img.header.stamp = timestamp;

                // Publish image
                cam_pub_.publish(img);
                if (this->enable_diagnostics) {
                    cam_pub_diag->tick(timestamp);
                    diag_updater.force_update();
                }

                // Publish camera calibration info if camera info is loaded
                if (this->cam_info_loaded_) {
                    sensor_msgs::msg::CameraInfo cam_info =
                        this->cam_info_manager_->getCameraInfo();
                        // reset frame id
                    cam_info.header.frame_id = this->cam_frameid_;
                    cam_info.header.stamp = timestamp;
                    cam_info_pub_->publish(cam_info);
                }

                // Publish image counter
                // Note that header.seq does this, but it is depreciated and
                // will be removed in ROS 2. Therefore here we did this instead.
                std_msgs::msg::UInt32 icount;
                this->img_count_++;                 // increment
                icount.data = this->img_count_;
                this->cam_img_counter_pub_->publish(icount);
            }

            // Compress and save images if triggered and in calibration mode
            if (this->save_trigger_ && this->calib_mode_) {
                this->save_trigger_ = false;

                time_str = this->formatTimeString(timestamp);

                if (this->image_directory_ != std::string("NO_PATH")) {
                    std::string png_path = this->png_path_ + time_str + "_" +
                                           this->cam_name_ + ".png";

                    if (this->saveOnTrigger(img_buffer,
                                            xi_img.height,
                                            xi_img.width,
                                            png_path)) {
                        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Saved image to: " << png_path);
                    }
                    else {
                        RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Failed to save image: " << png_path);
                    }
                }
                else {
                    RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Directory path not set!");
                }
            }
        }
        else
        {
            RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "Could not acquire XiCam Image!");
        }

        // If active, publish xiGetImage info to ROS message
        if(this->publish_xi_image_info_) {
          ximea_ros_cam::msg::XiImageInfo xiImageInfoMsg;
          xiImageInfoMsg.header.frame_id = this->cam_frameid_;
          xiImageInfoMsg.header.stamp = timestamp;
          xiImageInfoMsg.size = xi_img.size;
          xiImageInfoMsg.bp_size = xi_img.bp_size;
          xiImageInfoMsg.frm = xi_img.frm;
          xiImageInfoMsg.width = xi_img.width;
          xiImageInfoMsg.height = xi_img.height;
          xiImageInfoMsg.nframe = xi_img.nframe;
          xiImageInfoMsg.ts_sec = xi_img.tsSec;
          xiImageInfoMsg.ts_usec = xi_img.tsUSec;
          xiImageInfoMsg.gpi_level = xi_img.GPI_level;
          xiImageInfoMsg.black_level = xi_img.black_level;
          xiImageInfoMsg.padding_x = xi_img.padding_x;
          xiImageInfoMsg.absolute_offset_x = xi_img.AbsoluteOffsetX;
          xiImageInfoMsg.absolute_offset_y = xi_img.AbsoluteOffsetY;
          xiImageInfoMsg.exposure_time_us = xi_img.exposure_time_us;
          xiImageInfoMsg.gain_db = xi_img.gain_db;
          xiImageInfoMsg.acq_nframe = xi_img.acq_nframe;
          xiImageInfoMsg.image_user_data = xi_img.image_user_data;
          // xiGetImageMsg.exposure_sub_times_us = (unsigned int) xi_img.exposure_sub_times_us;
          this->cam_xi_image_info_pub_->publish(xiImageInfoMsg);
        }
    }

    // To avoid warnings
    (void)xi_stat;
}

// Directly write image data to the disk as a binary file
bool XimeaROSCam::saveToDisk(char *img_buffer,
                                     int img_size,
                                     std::string filename) {
    std::fstream output_file(filename,
                             std::fstream::out | std::fstream::binary);

    output_file.write(img_buffer, img_size);
    output_file.close();

    if (!output_file) {
        return false;
    }
    return true;
}

// Save images on trigger with PNG compression
bool XimeaROSCam::saveOnTrigger(char *img_buffer,
                                        int img_h,
                                        int img_w,
                                        std::string filename) {
    cv::Mat cv_mat = cv::Mat(img_h, img_w, CV_8UC3, img_buffer);
    // Use PNG compression and least amount of compression possible
    // PNG compression scales from 0 (least) to 9 (most)
    std::vector<int> compression_params = {cv::IMWRITE_PNG_COMPRESSION, 0};

    if (!cv::imwrite(filename, cv_mat, compression_params)) {
        return false;
    }
    return true;
}

// Format ROS timestamp into desired string format
// Format is YYYYMMDD_HHMMSS_uS
std::string XimeaROSCam::formatTimeString
        (const rclcpp::Time &time) {
//    using namespace boost::posix_time;
//    boost::posix_time::time_duration td = boost::posix_time;
//    boost::posix_time::time_facet *facet = new boost::posix_time::time_facet();
//    // Format is YYYYMMDD_HHMMSS_fractionalSeconds
//    facet->format("%Y%m%d_%H%M%S_%f");

//    std::stringstream stream;
//    stream.imbue(std::locale(std::locale::classic(), facet));
//    stream << timestamp;

//    std::string formatted_time = stream.str();
//    boost::erase_all(formatted_time, "."); // remove decimal
//    return formatted_time;
    return "";
}

// Set save_trigger_ flag
void XimeaROSCam::triggerCb(std_msgs::msg::Empty::SharedPtr msg) {
    this->save_trigger_ = true;

    // To avoid warnings
    (void)msg;
}


} // NAMESPACE ximea_ros_cam

// PLUGINLIB_EXPORT_CLASS(ximea_ros_cam::XimeaROSCam, nodelet::Nodelet);
