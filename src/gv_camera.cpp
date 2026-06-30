#include "gv_camera.h"
#include <opencv2/opencv.hpp>
#include "gv_env.h"
using namespace gv;

GvCamera::GvCamera() : rclcpp::Node("gv_camera"), 
    capStatus_(1), stopThread_(false), startLoop_(true), streamStatus_(false), startMonitor_(0) {
    RCLCPP_INFO_STREAM(this->get_logger(), "GvCamera");
    auto yamlPath = this->declare_parameter<std::string>("config_path", "")  + "/camera_config.yaml";
    //auto curParamStatus = this->declare_parameter<int>("camera_status", 0);
    yamlPath = sub_with_gv_envpath_or(yamlPath);
    //std::string yamlPath = "/home/rxl/program/ros2_cam/src/gv_camera_node/config/camera_config.yaml";
    RCLCPP_INFO_STREAM(this->get_logger(), "yaml path: " << yamlPath);
    std::vector<double> minMaxTranslation;
    try {
        RCLCPP_INFO_STREAM(this->get_logger(), "load  GV camera  configuration file: " << yamlPath);
        auto config = YAML::LoadFile(yamlPath);
        if (config["depth_stream_switch"].IsDefined())
            depthStreamSwitch_ = config["depth_stream_switch"].as<bool>();
        if (config["ir_stream_switch"].IsDefined())
            irStreamSwitch_ = config["ir_stream_switch"].as<bool>();
        if (config["ir_rect_stream_switch"].IsDefined())
            irRectStreamSwitch_ = config["ir_rect_stream_switch"].as<bool>();
        if (config["color_stream_switch"].IsDefined())
            colorStreamSwitch_ = config["color_stream_switch"].as<bool>();
        if (config["publish_ir_raw_image"].IsDefined())
           publishIrRawImage_ = config["publish_ir_raw_image"].as<bool>();
        if (config["publish_pointcloud"].IsDefined())
           publishPointCloud_ = config["publish_pointcloud"].as<bool>();
        if (config["band_width"].IsDefined())
            bandWidth_ = config["band_width"].as<int>();
        if (config["ir_power"].IsDefined())
            irPower_ = config["ir_power"].as<int>();
        if (config["ir_switch"].IsDefined())
           irSwitch_ = config["ir_switch"].as<bool>();
        if (config["max_distance"].IsDefined())
           maxDistance_ = config["max_distance"].as<float>();
        RCLCPP_INFO_STREAM(this->get_logger(), "********************************************************************");
        RCLCPP_INFO_STREAM(this->get_logger(), "************************ SHOW CONFIG PARAMS ************************");
        RCLCPP_INFO_STREAM(this->get_logger(), "********************************************************************");
        RCLCPP_INFO_STREAM(this->get_logger(),"depth stream switch : " << depthStreamSwitch_);
        RCLCPP_INFO_STREAM(this->get_logger(), "ir stream switch : " << irStreamSwitch_);
        RCLCPP_INFO_STREAM(this->get_logger(), "ir rect stream switch : " << irRectStreamSwitch_);
        RCLCPP_INFO_STREAM(this->get_logger(), "color stream switch : " << colorStreamSwitch_);
        RCLCPP_INFO_STREAM(this->get_logger(), "publish ir raw image : " << publishIrRawImage_);
        RCLCPP_INFO_STREAM(this->get_logger(), "publish pointcloud : " << publishIrRawImage_);
        RCLCPP_INFO_STREAM(this->get_logger(), "band width  : " << bandWidth_);
        RCLCPP_INFO_STREAM(this->get_logger(), "ir power : " << irPower_);
        RCLCPP_INFO_STREAM(this->get_logger(), "ir switch : " << irSwitch_);
        RCLCPP_INFO_STREAM(this->get_logger(), "max distance : " << maxDistance_);

    } catch (std::exception) {
        RCLCPP_ERROR_STREAM(this->get_logger(), "Cannot find topic info  configuration file: " << yamlPath << ". Use default param");
        exit(-1);
    }
    //device init
    RCLCPP_INFO_STREAM(this->get_logger(), "******* START GV CAMERA INIT ********");
    init();
    RCLCPP_INFO_STREAM(this->get_logger(), "******* FINISH GV CAMERA INIT ********");

    auto cfg_current = getDevParamsPrivate();
    cfgConf_ = configuru::parse_string(cfg_current.c_str(), configuru::JSON, "");
    std::string name = "/gv";

    auto cfg_cur2 = getDevParams();
    cfgConfParamPrivate_ = configuru::parse_string(cfg_cur2.c_str(), configuru::JSON, "");
    paramSubscriber = std::make_shared<rclcpp::ParameterEventHandler>(this);
    createParamServ(this, name, cfgConfParamPrivate_);

    devNum_ = cfgConf_.object_size();
    //auto curDeviceNum = this->declare_parameter<int>("camera_number", devNum_);
    // ex;
    if (devNum_ > 0) {
        devs_.resize(devNum_);
        streamStatus_.resize(devNum_, 0);
        for(int i = 0; i < static_cast<int>(devNum_); i++) {
            std::string devName = "device" + std::to_string(i);
            RCLCPP_INFO_STREAM(this->get_logger(), "dev sn : " <<  cfgConf_[devName]["sn"]);
            RCLCPP_INFO_STREAM(this->get_logger(), "dev usb_port_id : " <<  cfgConf_[devName]["port"]);

            //int n = i % 2;
            int n = i;
            std::string pub_str_camera_local = cameraTopic_.pub_str_head_camera + std::to_string(n);

            if(irStreamSwitch_)
            {
                if(publishIrRawImage_)
                {
                    std::string pub_str_head_left_local = pub_str_camera_local + cameraTopic_.pub_str_left;
                    std::string pub_str_head_right_local = pub_str_camera_local + cameraTopic_.pub_str_right;
                    devs_[n].pub_ir_left = this->create_publisher<sensor_msgs::msg::Image>(pub_str_head_left_local.c_str(), rclcpp::SensorDataQoS());
                    devs_[n].pub_ir_right = this->create_publisher<sensor_msgs::msg::Image>(pub_str_head_right_local.c_str(), rclcpp::SensorDataQoS());
                }
                std::string pub_str_head_left_rect_local = pub_str_camera_local + cameraTopic_.pub_str_left_rect;
                std::string pub_str_head_right_rect_local = pub_str_camera_local + cameraTopic_.pub_str_right_rect;
                std::string pub_str_head_left_camera_info_local = pub_str_camera_local + cameraTopic_.pub_str_left_camrea_info;          
                std::string pub_str_head_right_camera_info_local = pub_str_camera_local + cameraTopic_.pub_str_right_camrea_info;          
                devs_[n].pub_ir_left_rect = this->create_publisher<sensor_msgs::msg::Image>(pub_str_head_left_rect_local.c_str(), rclcpp::SensorDataQoS());
                devs_[n].pub_left_camera_info = this->create_publisher<sensor_msgs::msg::CameraInfo>(pub_str_head_left_camera_info_local.c_str(), rclcpp::SensorDataQoS());
                devs_[n].pub_ir_right_rect = this->create_publisher<sensor_msgs::msg::Image>(pub_str_head_right_rect_local.c_str(), rclcpp::SensorDataQoS());
                devs_[n].pub_right_camera_info = this->create_publisher<sensor_msgs::msg::CameraInfo>(pub_str_head_right_camera_info_local.c_str(), rclcpp::SensorDataQoS());
            }

            if(depthStreamSwitch_)
            {
                std::string pub_str_head_depth_local = pub_str_camera_local + cameraTopic_.pub_str_depth;
                std::string pub_str_head_depth_info_local = pub_str_camera_local + cameraTopic_.pub_str_depth_info;
                devs_[n].pub_depth = image_transport::create_publisher(this, pub_str_head_depth_local.c_str());
                devs_[n].pub_depth_info = this->create_publisher<sensor_msgs::msg::CameraInfo>(pub_str_head_depth_info_local.c_str(), rclcpp::SensorDataQoS());
                if(publishPointCloud_)
                {
                    std::string pub_str_head_pointcloud_local = pub_str_camera_local + cameraTopic_.pub_str_pointcloud;
                    devs_[n].pub_pointcloud = this->create_publisher<sensor_msgs::msg::PointCloud2>(pub_str_head_pointcloud_local.c_str(), rclcpp::SensorDataQoS());
                }
            }

            if(colorStreamSwitch_)
            {
                std::string pub_str_head_color_local = pub_str_camera_local + cameraTopic_.pub_str_color;
                std::string pub_str_head_color_info_local = pub_str_camera_local + cameraTopic_.pub_str_color_info;
                devs_[n].pub_color = this->create_publisher<sensor_msgs::msg::Image>(pub_str_head_color_local.c_str(), rclcpp::SensorDataQoS());
                devs_[n].pub_color_info = this->create_publisher<sensor_msgs::msg::CameraInfo>(pub_str_head_color_info_local.c_str(), rclcpp::SensorDataQoS());
            }
        }
    }
    else
    {
        RCLCPP_ERROR_STREAM(this->get_logger(), "device is not set !");
        exit(-1);
    }    

    runThread_ = std::thread(&GvCamera::openCameraStream, this);

    enableService_ = this->create_service<std_srvs::srv::SetBool>(
    "/GvCamera/enable",
    std::bind(&GvCamera::serviceCallBack, this, std::placeholders::_1, std::placeholders::_2),
    rmw_qos_profile_services_default);

    streamsMonitor_ = this->create_wall_timer(
        1000ms, std::bind(&GvCamera::streamsMonitor, this));
}

GvCamera::~GvCamera() {
    RCLCPP_INFO_STREAM(this->get_logger(), "~GvCamera");
    stopThread_ = false;
    runThread_.join();
    quit();
}

void GvCamera::openCameraStream()
{
    while(!stopThread_)
    {
        std::unique_lock <std::mutex> uniq_lock(runMutex_);
        if (capStatus_ == 0) {
            condVar_.wait(uniq_lock, [this] { return capStatus_ > 0 || stopThread_;});
            if (stopThread_)
                break;
        }
        uniq_lock.unlock();

        if(startLoop_)
        {
            startCamera();
            RCLCPP_INFO_STREAM(this->get_logger(), "cameraOrder size : " << cameraOrder_.size());
            for (int k = 0 ; k < static_cast<int>(cameraOrder_.size()); k++) {    
                RCLCPP_INFO_STREAM(this->get_logger(), "topic : " << k);
                int devId = cameraOrder_[k];
                int topicId = k;
                RCLCPP_INFO_STREAM(this->get_logger(), "devId : " << devId);

                startCameraStream(devId, topicId);
                std::string devName = "device" + std::to_string(devId);
                RCLCPP_INFO_STREAM(this->get_logger(), "devName : " << devName);
                cfgConf_[devName]["ir_switch"] = irSwitch_;
                cfgConf_[devName]["IRPower"] = irPower_; 
                setDevParams(configuru::dump_string(cfgConf_, configuru::JSON));  

            }
            startLoop_ = false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}


void GvCamera::startCameraStream(int devId, int topicId)
{
        //std::cout << __FUNCTION__ << " " << __LINE__ << std::endl;
        startStreaming(devId /* dev index [0 ~ (devslistsize - 1)]*/, 
                [devId, topicId, this](std::shared_ptr<std::vector<unsigned char>> data) {
                    //ir format gray8 640 * 400 * (2)
                    RCLCPP_INFO_STREAM(this->get_logger(), "ir stream info : "<< devId << " " << topicId << " " << data->size());
                    if(data->size() == DATA_SIZE)
                    { 
                        streamStatus_[devId] = 1;
                        //RCLCPP_INFO_STREAM(this->get_logger(), "stream status : " << streamStatus_[devId]);
                        auto tmp=cv::Mat(400 * 2, 640,CV_8UC1, data->data());
                        cv::Mat left_ir, right_ir;
                        //ir format gray8 640 * 400 * (2)
                        cv::Rect rect_left(0, 0, 640, 400);
                        cv::Rect rect_right(0, 400, 640, 400);

                        tmp(rect_left).copyTo(left_ir);
                        tmp(rect_right).copyTo(right_ir);

                        auto curStamp = rclcpp::Clock().now();
                        sensor_msgs::msg::Image::UniquePtr msg_ir_left_rect(new sensor_msgs::msg::Image());
                        sensor_msgs::msg::Image::UniquePtr msg_ir_right_rect(new sensor_msgs::msg::Image());
                    
                        msg_ir_left_rect->header.stamp = curStamp;
                        msg_ir_right_rect->header.stamp = curStamp;
                    
                        if((!left_ir.empty()) && (!right_ir.empty()))
                        {
                            if(publishIrRawImage_)
                            {
                                cv::Mat left_raw = left_ir.clone();
                                cv::Mat right_raw = right_ir.clone();
                                sensor_msgs::msg::Image::UniquePtr msg_ir_left(new sensor_msgs::msg::Image());
                                sensor_msgs::msg::Image::UniquePtr msg_ir_right(new sensor_msgs::msg::Image());

                                msg_ir_left->header.stamp = curStamp;
                                msg_ir_left->header.frame_id = "camera_link";
                                msg_ir_left->height = left_raw.rows;
                                msg_ir_left->width = left_raw.cols;
                                msg_ir_left->encoding = mat_type2encoding(left_raw.type());
                                msg_ir_left->is_bigendian = false;
                                msg_ir_left->step = static_cast<sensor_msgs::msg::Image::_step_type>(left_raw.step);
                                msg_ir_left->data.assign(left_raw.datastart, left_raw.dataend);
                                
                                if(devs_[topicId].pub_ir_left->get_subscription_count()>0)
                                    devs_[topicId].pub_ir_left->publish(std::move(msg_ir_left));

                                msg_ir_right->header.stamp = curStamp;
                                msg_ir_right->header.frame_id = "camera_link";
                                msg_ir_right->height = right_raw.rows;
                                msg_ir_right->width = right_raw.cols;
                                msg_ir_right->encoding = mat_type2encoding(right_raw.type());
                                msg_ir_right->is_bigendian = false;
                                msg_ir_right->step = static_cast<sensor_msgs::msg::Image::_step_type>(right_raw.step);
                                msg_ir_right->data.assign(right_raw.datastart, right_raw.dataend);
                                
                                if(devs_[topicId].pub_ir_right->get_subscription_count()>0)
                                    devs_[topicId].pub_ir_right->publish(std::move(msg_ir_right)); 
                            }

                            cv::Mat left_ir_rect, right_ir_rect;
                            if(!irRectStreamSwitch_)
                            {
                                cv::Mat leftFirst, leftSecond, rightFirst, rightSecond;
                                sensor_msgs::msg::CameraInfo leftIrCamInfo;
                                sensor_msgs::msg::CameraInfo rightIrCamInfo;
                                {
                                    std::unique_lock<std::mutex> camDataLock(dataLock_, std::defer_lock);
                                    leftFirst = leftMap_[topicId].first;
                                    leftSecond = leftMap_[topicId].second;
                                    rightFirst = rightMap_[topicId].first;
                                    rightSecond = rightMap_[topicId].second;
                                    leftIrCamInfo = leftIrCamInfo_[topicId];
                                    rightIrCamInfo = rightIrCamInfo_[topicId];
                                }
                                cv::remap(left_ir, left_ir_rect, leftFirst, leftSecond, 1, 0);
                                cv::remap(right_ir, right_ir_rect, rightFirst, rightSecond, 1, 0);  
                                leftIrCamInfo.header.stamp = curStamp;
                                leftIrCamInfo.header.frame_id = "camera_link";
                                if(devs_[topicId].pub_left_camera_info->get_subscription_count() > 0)
                                    devs_[topicId].pub_left_camera_info->publish(leftIrCamInfo);

                                rightIrCamInfo.header.stamp = curStamp;
                                rightIrCamInfo.header.frame_id = "camera_link";
                                if(devs_[topicId].pub_right_camera_info->get_subscription_count() > 0)
                                    devs_[topicId].pub_right_camera_info->publish(rightIrCamInfo);
                            }
                            else
                            {
                                left_ir_rect = left_ir.clone();
                                right_ir_rect = right_ir.clone();
                                sensor_msgs::msg::CameraInfo irCamInfo;
                                {
                                    std::unique_lock<std::mutex> camDataLock(dataLock_, std::defer_lock);
                                    irCamInfo = depthCamInfo_[topicId];
                                }
                                irCamInfo.header.stamp = curStamp;
                                irCamInfo.header.frame_id = "camera_link";
                                if(devs_[topicId].pub_left_camera_info->get_subscription_count() > 0)
                                    devs_[topicId].pub_left_camera_info->publish(irCamInfo);

                                if(devs_[topicId].pub_right_camera_info->get_subscription_count() > 0)
                                    devs_[topicId].pub_right_camera_info->publish(irCamInfo);
                            }

                            msg_ir_left_rect->header.stamp = curStamp;
                            msg_ir_left_rect->header.frame_id = "camera_link";
                            msg_ir_left_rect->height = left_ir_rect.rows;
                            msg_ir_left_rect->width = left_ir_rect.cols;
                            msg_ir_left_rect->encoding = mat_type2encoding(left_ir_rect.type());
                            msg_ir_left_rect->is_bigendian = false;
                            msg_ir_left_rect->step = static_cast<sensor_msgs::msg::Image::_step_type>(left_ir_rect.step);
                            msg_ir_left_rect->data.assign(left_ir_rect.datastart, left_ir_rect.dataend);
                            
                            if(devs_[topicId].pub_ir_left_rect->get_subscription_count()>0)
                                devs_[topicId].pub_ir_left_rect->publish(std::move(msg_ir_left_rect));

                            msg_ir_right_rect->header.stamp = curStamp;
                            msg_ir_right_rect->header.frame_id = "camera_link";
                            msg_ir_right_rect->height = right_ir_rect.rows;
                            msg_ir_right_rect->width = right_ir_rect.cols;
                            msg_ir_right_rect->encoding = mat_type2encoding(right_ir_rect.type());
                            msg_ir_right_rect->is_bigendian = false;
                            msg_ir_right_rect->step = static_cast<sensor_msgs::msg::Image::_step_type>(right_ir_rect.step);
                            msg_ir_right_rect->data.assign(right_ir_rect.datastart, right_ir_rect.dataend);
                            
                            if(devs_[topicId].pub_ir_right_rect->get_subscription_count()>0)
                                devs_[topicId].pub_ir_right_rect->publish(std::move(msg_ir_right_rect)); 
                        }
                    }
                    else
                    {
                        RCLCPP_ERROR_STREAM(this->get_logger(), "data size is error : " << data->size());
                    }

                },  [devId, topicId, this](std::shared_ptr<std::vector<unsigned char>> data) {
                    //depth format uint16 640 * 400
                    RCLCPP_INFO_STREAM(this->get_logger(), "depth stream info :  " << devId << " " << topicId << " " <<  data->size());
                    if((data->size() == DATA_SIZE) && depthStreamSwitch_)
                    {
                        streamStatus_[devId] = 1;
                        auto depth16U = cv::Mat(400, 640, CV_16UC1, data->data());
                        auto curStamp = rclcpp::Clock().now();
                        sensor_msgs::msg::CameraInfo depthCamInfo;
                        {
                            std::unique_lock<std::mutex> camDataLock(dataLock_, std::defer_lock);
                            depthCamInfo = depthCamInfo_[topicId];
                        }
                        depthCamInfo.header.stamp = curStamp;
                        depthCamInfo.header.frame_id = "camera_link";              
                        if(devs_[topicId].pub_depth_info->get_subscription_count() > 0)
                            devs_[topicId].pub_depth_info->publish(depthCamInfo);

                        sensor_msgs::msg::Image::Ptr depth_ros = 
                            cv_bridge::CvImage(std_msgs::msg::Header(), sensor_msgs::image_encodings::TYPE_16UC1, depth16U).toImageMsg();
                        
                        depth_ros->header.stamp = curStamp;
                        depth_ros->header.frame_id = "camera_link";

                        if (devs_[topicId].pub_depth.getNumSubscribers() > 0) {
                            devs_[topicId].pub_depth.publish(depth_ros);
                        }

                        if(publishPointCloud_)
                        {
                            pcl::PointCloud<pcl::PointXYZ>::Ptr pointcloud(new pcl::PointCloud<pcl::PointXYZ>());
                            getPointCloud(depth16U, depthCamInfo, pointcloud);
                            sensor_msgs::msg::PointCloud2 pointCloudMsg;
                            pcl::toROSMsg(*pointcloud, pointCloudMsg);
                            pointCloudMsg.header.frame_id = "camera_link";
                            pointCloudMsg.header.stamp = curStamp;
                            if (devs_[topicId].pub_pointcloud->get_subscription_count() > 0)
                                devs_[topicId].pub_pointcloud->publish(pointCloudMsg);
                        }
                    }
                    else
                    {
                        RCLCPP_ERROR_STREAM(this->get_logger(), "data size error : " << data->size());
                    }
                },  [devId, topicId, this](std::shared_ptr<std::vector<unsigned char>> data) {
                    //jpg jpg
                    RCLCPP_INFO_STREAM(this->get_logger(), "color stream info : " << devId << " " << topicId  << " " << data->size());
                    streamStatus_[devId] = 1;
                    std::vector<unsigned char> buff_rgb;
                    for(int i=0;i<static_cast<int>(data->size());i++)
                        buff_rgb.push_back(( (char *)data->data() )[i]);

                    cv::Mat color = cv::imdecode(cv::Mat(buff_rgb), cv::IMREAD_COLOR);
                    
                    auto curStamp = rclcpp::Clock().now();
                    sensor_msgs::msg::CameraInfo colorCamInfo;
                    {
                        std::unique_lock<std::mutex> camDataLock(dataLock_, std::defer_lock);
                        colorCamInfo = colorCamInfo_[topicId];
                    }

                    colorCamInfo.header.stamp = curStamp;
                    colorCamInfo.header.frame_id = "camera_link";              
                    if(devs_[topicId].pub_color_info->get_subscription_count() > 0)
                        devs_[topicId].pub_color_info->publish(colorCamInfo);

                    sensor_msgs::msg::Image::UniquePtr msg_color(new sensor_msgs::msg::Image());
                    msg_color->header.frame_id = "camera_link";
                    msg_color->header.stamp = curStamp;
                    msg_color->height = color.rows;
                    msg_color->width = color.cols;
                    msg_color->encoding = mat_type2encoding(color.type());
                    msg_color->is_bigendian = false;
                    msg_color->step = static_cast<sensor_msgs::msg::Image::_step_type>(color.step);
                    msg_color->data.assign(color.datastart, color.dataend);
                                
                    if(devs_[topicId].pub_color->get_subscription_count()>0)
                        devs_[topicId].pub_color->publish(std::move(msg_color)); // Publish.
                });
}

void GvCamera::streamsMonitor()
{
    startMonitor_++;
    RCLCPP_INFO_STREAM(this->get_logger(), "start monitor : " << startMonitor_);
    if(startMonitor_ > 5)
    {
        for(size_t i = 0; i < streamStatus_.size(); i++)
        {
            RCLCPP_INFO_STREAM(this->get_logger(), "the " << i << " camera streams status : " << streamStatus_[i]);  
            if(streamStatus_[i])
            {
                streamStatus_[i] = 0;
            }
            else
            {
                RCLCPP_ERROR_STREAM(this->get_logger(), "the " << i << " camera streams stop , please check it !");  
                rclcpp::shutdown();
                exit(-1);
            }
        }
    }

    if(startMonitor_ > 1000000000)
        startMonitor_ = 20;
}

void GvCamera::startCamera()
{
    auto cfg_current = getDevParamsPrivate();
    cfgConf_ = configuru::parse_string(cfg_current.c_str(), configuru::JSON, "");

    for(int j = 0; j < static_cast<int>(devNum_); j++)
    {
        cameraOrder_.push_back(j);
        std::string devName = "device" + std::to_string(j);
        std::string devUsbPortId   = cfgConf_[devName]["port"].c_str();
        RCLCPP_INFO_STREAM(this->get_logger(), "DEV UsbPortId : " << devUsbPortId);
      
        RCLCPP_INFO_STREAM(this->get_logger(), "camera name : " << devName);
        RCLCPP_INFO_STREAM(this->get_logger(), "streame switch : " << irStreamSwitch_ << " " << depthStreamSwitch_);
        cfgConf_[devName]["enable"] = true;
        cfgConf_[devName]["bandwidth"] = bandWidth_;
        cfgConf_[devName]["stream_config"]["ir_switch"] = irStreamSwitch_;
        cfgConf_[devName]["stream_config"]["ir_correct_switch"] = irRectStreamSwitch_;
        cfgConf_[devName]["stream_config"]["depth_switch"] = depthStreamSwitch_;
        cfgConf_[devName]["stream_config"]["color_switch"] = colorStreamSwitch_;
        getDeviceCameraInfo(devName); 
            
    }
    setDevParams(configuru::dump_string(cfgConf_, configuru::JSON));
}


void GvCamera::createParamServ(rclcpp::Node * node, std::string name, configuru::Config& a) {
    if (a.type() == configuru::Config::Null) {
        return; }
    if (a.type() == configuru::Config::Bool) {
        node->declare_parameter(name.c_str(), static_cast<bool>(a));
        auto cb = [this, node, &a, name](const rclcpp::Parameter & p) {
               
                auto cfg_local_str = getDevParams();
                auto cfg_local = configuru::parse_string(cfg_local_str.c_str(), configuru::JSON, "");

                configuru::Config *cfg_target = &cfg_local;
                char *tmp = (char *)(name.c_str());
                do {
                    tmp += 1;
                    tmp = strstr(tmp, "/");
                    if (tmp) {
                        char * tmp_2 = tmp + 1;
                        tmp_2 = strstr(tmp_2, "/");
                        char b[256];
                        memset(b , 0 , 256);
                        if (tmp_2) {
                            strncpy(b, tmp + 1, tmp_2 - tmp - 1);
                            if (cfg_target->has_key(b)) {
                                cfg_target = &((*cfg_target)[b]);
                            }
                        } else {
                            strcpy(b, tmp + 1);
                            if (static_cast<bool>((*cfg_target)[b]) == p.as_bool()) return;
                            std::cout << b << ": "<< (*cfg_target)[b] << " change to " << (int)(p.as_bool()) << std::endl;
                            (*cfg_target)[b] = p.as_bool();
                            break;
                        }
                    }
                } while (tmp);
                
                setDevParams(configuru::dump_string(cfg_local, configuru::JSON));
            };
        auto handle1 = paramSubscriber -> add_parameter_callback(name.c_str(), cb);
        cb_handles_.push_back(handle1);
        return; }
    if (a.type() == configuru::Config::Int) {
        node->declare_parameter(name.c_str(), static_cast<int>(a));
        auto cb = [this, node, &a, name](const rclcpp::Parameter & p) {
                auto cfg_local_str = getDevParams();
                auto cfg_local = configuru::parse_string(cfg_local_str.c_str(), configuru::JSON, "");

                configuru::Config *cfg_target = &cfg_local;
                char *tmp = (char *)(name.c_str());
                do {
                    tmp += 1;
                    tmp = strstr(tmp, "/");
                    if (tmp) {
                        char * tmp_2 = tmp + 1;
                        tmp_2 = strstr(tmp_2, "/");
                        char b[256];
                        memset(b , 0 , 256);
                        if (tmp_2) {
                            strncpy(b, tmp + 1, tmp_2 - tmp - 1);
                            if (cfg_target->has_key(b)) {
                                cfg_target = &((*cfg_target)[b]);
                            }
                        } else {
                            strcpy(b, tmp + 1);
                            if (static_cast<int>((*cfg_target)[b]) == p.as_int()) return;
                            std::cout << b << ": "<< (*cfg_target)[b] << " change to " << p.as_int() << std::endl;
                            (*cfg_target)[b] = p.as_int();
                            break;
                        }
                    }
                } while (tmp);
                
                setDevParams(configuru::dump_string(cfg_local, configuru::JSON));
            };
        auto handle1 = paramSubscriber -> add_parameter_callback(name.c_str(), cb);
        cb_handles_.push_back(handle1);
        return; }
    if (a.type() == configuru::Config::Float) {
        node->declare_parameter(name.c_str(), static_cast<float>(a));
        auto cb = [this, node, &a, name](const rclcpp::Parameter & p) {
                a = p.as_double();
                setDevParams(configuru::dump_string(cfgConf_, configuru::JSON));
            };
        auto handle1 = paramSubscriber -> add_parameter_callback(name.c_str(), cb);
        cb_handles_.push_back(handle1);
        return; }
    if (a.type() == configuru::Config::String) {
        node->declare_parameter(name.c_str(), static_cast<std::string>(a));
        auto cb = [this, node, &a, name](const rclcpp::Parameter & p) {
                a = p.as_string();
                setDevParams(configuru::dump_string(cfgConf_, configuru::JSON));
            };
        auto handle1 = paramSubscriber -> add_parameter_callback(name.c_str(), cb);
        cb_handles_.push_back(handle1);
        return; }
    if (a.type() == configuru::Config::Object) {
        auto&& a_object = a.as_object()._impl;
        for (auto&& p: a_object) {
            if (p.first == "IR2IRParam" || p.first == "IR2RGBParam" || p.first == "CamParam"
             || p.first == "Calibartion" || p.first == "isp_config" || p.first == "usb_address"
             || p.first == "port" || p.first == "sn" || p.first == "FirmwareVersion804" || p.first == "FirmwareVersion805" || p.first == "bandwidth") {
                continue;
            }
            auto name_l = name;
            name_l += "/";
            name_l += p.first;
            createParamServ(node, name_l, p.second._value);
        }
        return;
    }
    if (a.type() == configuru::Config::Array) {
        auto&& a_array = a.as_array();
        for (size_t i=0; i<a_array.size(); ++i) {
            auto name_l = name;
            name_l += "/";
            name_l += std::to_string(i);
            createParamServ(node, name_l, a_array[i]);
        }
        return;
    }
    return;
}

void GvCamera::serviceCallBack(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    const std::shared_ptr<std_srvs::srv::SetBool::Response> resp) {
    if (req->data)
    {
        startService();
    }
    else
    {
        endService();
    }
    resp->success = true;
}


void GvCamera::startService() {
    RCLCPP_INFO_STREAM(this->get_logger(), "*****  startService ***** ");
    std::unique_lock <std::mutex> uniq_lock(runMutex_);
    startCamera();
    capStatus_++;
    condVar_.notify_one();
}

void GvCamera::endService() {
    RCLCPP_INFO_STREAM(this->get_logger(), "***** endService ***** ");
    std::unique_lock <std::mutex> uniq_lock(runMutex_);
    //close device stream
    closeCamera();
    capStatus_ = std::max(--capStatus_, 0);
}

void GvCamera::closeCamera()
{
    if(devNum_ > 0)
    {
        configuru::Config cfg = configuru::Config::object();
        for(int i = 0; i < static_cast<int>(devNum_); i++)
        {
            std::string devName = "device" + std::to_string(i); 
            RCLCPP_INFO_STREAM(this->get_logger(), "dev sn : " <<  cfgConf_[devName]["sn"]);
            cfg[devName] = configuru::Config::object({
                //{"ir_switch", false}
                {"enable", false}
            });
        }
        setDevParams(configuru::dump_string(cfg, configuru::JSON));
        capStatus_--;
    }
    else
    {
        RCLCPP_ERROR_STREAM(this->get_logger(), "no camera need close !");
    }     
}

void GvCamera::getDeviceCameraInfo(const std::string &devName)
{
    RCLCPP_INFO_STREAM(this->get_logger(), "******************** function ***************************");
    RCLCPP_INFO_STREAM(this->get_logger(), "******************** getDeviceCameraInfo **********************");
    RCLCPP_INFO_STREAM(this->get_logger(), "******************** function ***************************");
    RCLCPP_INFO_STREAM(this->get_logger(), "devName : " << devName);


    if(irStreamSwitch_)
    {
        auto leftCameraMatrix = cfgConf_[devName]["IR2IRParam"]["left_camera_matrix"];
        cv::Mat Kl = (cv::Mat_<double>(3,3) 
                    << leftCameraMatrix[0], leftCameraMatrix[1], leftCameraMatrix[2], 
                    leftCameraMatrix[3], leftCameraMatrix[4], leftCameraMatrix[5], 
                    leftCameraMatrix[6], leftCameraMatrix[7], leftCameraMatrix[8]);
        
        auto rightCameraMatrix = cfgConf_[devName]["IR2IRParam"]["right_camera_matrix"];
        cv::Mat Kr = (cv::Mat_<double>(3,3) 
                    << rightCameraMatrix[0], rightCameraMatrix[1], rightCameraMatrix[2], 
                    rightCameraMatrix[3], rightCameraMatrix[4], rightCameraMatrix[5], 
                    rightCameraMatrix[6], rightCameraMatrix[7], rightCameraMatrix[8]);
        
        auto leftDistCoeffs = cfgConf_[devName]["IR2IRParam"]["left_dist_coeffs"]; 
        cv::Mat Dl = (cv::Mat_<double>(1,5) << leftDistCoeffs[0], leftDistCoeffs[1], leftDistCoeffs[2], leftDistCoeffs[3], leftDistCoeffs[4]);
        
        auto rightDistCoeffs = cfgConf_[devName]["IR2IRParam"]["right_dist_coeffs"];
        cv::Mat Dr = (cv::Mat_<double>(1,5) << rightDistCoeffs[0], rightDistCoeffs[1], rightDistCoeffs[2], rightDistCoeffs[3], rightDistCoeffs[4]);
        
        auto stereoCamR = cfgConf_[devName]["IR2IRParam"]["R"];
        cv::Mat camR = (cv::Mat_<double>(3,3) 
                    <<  stereoCamR[0], stereoCamR[1], stereoCamR[2],
                        stereoCamR[3], stereoCamR[4], stereoCamR[5],
                        stereoCamR[6], stereoCamR[7], stereoCamR[8]);
        
        auto stereoCamT = cfgConf_[devName]["IR2IRParam"]["T"]; 
        //cv::Mat camT = (cv::Mat_<double>(3, 1) << (double)stereoCamT[0]*0.001, (double)stereoCamT[1]*0.001, (double)stereoCamT[2]*0.001);
        cv::Mat camT = (cv::Mat_<double>(3, 1) << (double)stereoCamT[0]*0.001, 0., 0.);

        cv::Mat Pl, Pr, Rl, Rr, Q;
        cv::Size imgSize(640, 400);
        cv::stereoRectify(Kl, Dl, Kr, Dr, imgSize, camR, camT, Rl, Rr, Pl, Pr, Q, cv::CALIB_ZERO_DISPARITY, 0.5, imgSize);
        RCLCPP_INFO_STREAM(this->get_logger(), "******************** Camera Matrix Info *************************");
        RCLCPP_INFO_STREAM(this->get_logger(), Kl);
        RCLCPP_INFO_STREAM(this->get_logger(), Kr);
        RCLCPP_INFO_STREAM(this->get_logger(), Dl);
        RCLCPP_INFO_STREAM(this->get_logger(), Dr);
        RCLCPP_INFO_STREAM(this->get_logger(), camR);
        RCLCPP_INFO_STREAM(this->get_logger(), camT);
        RCLCPP_INFO_STREAM(this->get_logger(), Pl);
        RCLCPP_INFO_STREAM(this->get_logger(), Pr);
        RCLCPP_INFO_STREAM(this->get_logger(), Rl);
        RCLCPP_INFO_STREAM(this->get_logger(), Rr);
        RCLCPP_INFO_STREAM(this->get_logger(), "******************** Camera Matrix Info *************************");

        std::pair<cv::Mat, cv::Mat> leftMap, rightMap;
        cv::initUndistortRectifyMap(Kl, Dl, Rl, Pl, imgSize, CV_32FC1, leftMap.first, leftMap.second);
        leftMap_.push_back(leftMap);
        cv::initUndistortRectifyMap(Kr, Dr, Rr, Pr, imgSize, CV_32FC1, rightMap.first, rightMap.second);
        rightMap_.push_back(rightMap);
        RCLCPP_INFO_STREAM(this->get_logger(), "Left Map size : " << leftMap_.size());
        RCLCPP_INFO_STREAM(this->get_logger(), "Right Map size : " << rightMap_.size());
        
        sensor_msgs::msg::CameraInfo leftIrCamInfo = getCameraInfo(Kl, Dl, Pl, Rl);
        leftIrCamInfo_.push_back(leftIrCamInfo);
        sensor_msgs::msg::CameraInfo rightIrCamInfo = getCameraInfo(Kr, Dr, Pr, Rr);
        rightIrCamInfo_.push_back(rightIrCamInfo);
    }
    
    float algoCx = (float)cfgConf_[devName]["Calibartion"]["algo_cx"];
    float algoCy = (float)cfgConf_[devName]["Calibartion"]["algo_cy"];
    float focus =  (float)cfgConf_[devName]["Calibartion"]["focus"];
    float baseline = (float)cfgConf_[devName]["Calibartion"]["baseline"];
    RCLCPP_INFO_STREAM(this->get_logger(), devName << " " << algoCx << " " << algoCy << " " << focus << " " << baseline);
    //float dparams[4] = {algoCx, algoCy, focus, baseline};
    //std::vector<float> depthparams(dparams, dparams+4);
    //depthParams_.push_back(depthparams);
    cv::Mat depthK = (cv::Mat_<double>(3,3) << 
                            focus, 0, algoCx, 
                            0, focus, algoCy, 
                            0, 0, 1);
    cv::Mat depthP = (cv::Mat_<double>(3,4) << 
                            focus, 0, algoCx, baseline/1000., 
                            0, focus, algoCy, 0,
                            0, 0, 0, 1);
    cv::Mat depthD = cv::Mat::zeros(1, 5, CV_64FC1);
    cv::Mat depthR = cv::Mat::eye(3, 3, CV_64FC1);
    sensor_msgs::msg::CameraInfo  depthInfo = getCameraInfo(depthK, depthD, depthP, depthR);
    depthCamInfo_.push_back(depthInfo);

    auto colorFx = cfgConf_[devName]["IR2RGBParam"]["right_fc"];
    auto colorCx = cfgConf_[devName]["IR2RGBParam"]["right_cc"];
    auto colorDistCoeffs = cfgConf_[devName]["IR2RGBParam"]["right_kc"];
    cv::Mat colorK = (cv::Mat_<double>(3,3) << 
                        colorFx[0], 0., colorCx[0],
                        0., colorFx[1], colorCx[1],
                        0., 0., 1.);
    cv::Mat colorP =  cv::Mat::zeros(cv::Size(3,4), CV_64FC1);               
    //cv::Mat colorD = cv::Mat(cv::Size(1,5), CV_64FC1, colorDistCoeffs);
    cv::Mat colorD = (cv::Mat_<double>(1,5) << colorDistCoeffs[0], colorDistCoeffs[1], colorDistCoeffs[2], colorDistCoeffs[4], 0);
    cv::Mat colorR = cv::Mat::zeros(cv::Size(3,3), CV_64FC1);
    sensor_msgs::msg::CameraInfo  colorInfo = getCameraInfo(colorK, colorD, colorP, colorR);
    colorCamInfo_.push_back(colorInfo);
    
}


 void GvCamera::getPointCloud(
        const cv::Mat &depthImage,
        const sensor_msgs::msg::CameraInfo &depthInfo,
        pcl::PointCloud<pcl::PointXYZ>::Ptr &pointCloud)
{
    cv::Mat image = depthImage.clone();
    double fx = depthInfo.k[0];
    double fy = depthInfo.k[4];
    double cx = depthInfo.k[2];
    double cy = depthInfo.k[5];
    //RCLCPP_INFO_STREAM(this->get_logger(), "camera info : " << fx << " " << fy << " " << cx << " " << cy);

    int height = image.rows;
    int width = image.cols;
    for (int r = 0; r < height; r++)
    {
        ushort *depthPtr = image.ptr<ushort>(r);
        // cv::Vec3f *depthPtr = depth32f.ptr<cv::Vec3f>(r);
        for (int c = 0; c < width; c++)
        {
            float depth = depthPtr[c] / 1000.;
            if (depth > maxDistance_)
                continue;
            pcl::PointXYZ point;
            point.x = (c - cx) / fx * depth;
            point.y = (r - cy) / fy * depth;
            point.z = depth;
            pointCloud->points.emplace_back(point);
        }
    }
    pointCloud->width = pointCloud->points.size();
    pointCloud->height = 1;
    pointCloud->is_dense = true;
}


sensor_msgs::msg::CameraInfo GvCamera::getCameraInfo(
    const cv::Mat &K, const cv::Mat &D, const cv::Mat &P, const cv::Mat &r) {
    sensor_msgs::msg::CameraInfo cam;//(new sensor_msgs::msg::CameraInfo());
    std::vector<double> camD{D.at<double>(0,0),
                          D.at<double>(0,1),
                          D.at<double>(0,2),
                          D.at<double>(0,3),
                          D.at<double>(0,4)};

    std::array<double, 9> camK = {
            K.at<double>(0,0),  0,  K.at<double>(0,2),
            0, K.at<double>(1,1), K.at<double>(1,2),
            0, 0, 1};

    std::array<double, 12> camP = {
        P.at<double>(0,0), P.at<double>(0,1), P.at<double>(0,2), P.at<double>(0,3),
        P.at<double>(1,0),  P.at<double>(1,1), P.at<double>(1,2), P.at<double>(1,3),
        P.at<double>(2,0),  P.at<double>(2,1), 1, P.at<double>(2,3)};

    std::array<double, 9> camR = {
            r.at<double>(0,0), r.at<double>(0,1), r.at<double>(0,2), 
            r.at<double>(1,0), r.at<double>(1,1), r.at<double>(1,2), 
            r.at<double>(2,0), r.at<double>(2,1), r.at<double>(2,2)};

    cam.height = 400;
    cam.width = 640;
    cam.distortion_model = "plumb_bob";
    cam.d = camD;
    cam.k = camK;
    cam.p = camP;
    cam.r = camR;
    return cam;
}

std::string GvCamera::mat_type2encoding(int mat_type) {
    switch (mat_type) {
        case CV_8UC1:
            return "mono8";
        case CV_8UC3:
            return "bgr8";
        case CV_16SC1:
            return "mono16";
        case CV_8UC4:
            return "rgba8";
        default:
            throw std::runtime_error("Unsupported encoding type");
    }
}


int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GvCamera>());
    rclcpp::shutdown();
    return 0;
}
