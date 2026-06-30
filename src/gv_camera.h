#ifndef GV_CAMERA_H
#define GV_CAMERA_H

#include <boost/filesystem.hpp>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <libusb-1.0/libusb.h>

#include <ctime>
#include <iostream>
#include <vector>
#include <thread>
#include <Eigen/Dense>

#include "gv.h"

#define UINT_16 unsigned short

#include <sstream>
#include <memory>

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>

#define CONFIGURU_IMPLEMENTATION 1
#include "configuru.hpp"

#define DATA_SIZE 513280
#define IMAGE_WIDTH 640
#define IMAGE_HEIGHT 400
#define SHOW_IMAGE 0

using namespace std::chrono_literals;

class GvCamera : public rclcpp::Node {
public:
    GvCamera();

    ~GvCamera();

    void openCameraStream();

    void startCameraStream(int devId, int topicId);

    void serviceCallBack(
        const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        const std::shared_ptr<std_srvs::srv::SetBool::Response> resp);

    void startService();
    
    void startCamera();

    void endService();

    void closeCamera();

    void getPointCloud(
        const cv::Mat &depthImage,
        const sensor_msgs::msg::CameraInfo &depthInfo,
        pcl::PointCloud<pcl::PointXYZ>::Ptr &pointCloud);

    void getDeviceCameraInfo(const std::string &devName);

    sensor_msgs::msg::CameraInfo getCameraInfo(const cv::Mat &K, const cv::Mat &D, const cv::Mat &P, const cv::Mat &r);

    void streamsMonitor();

private: 
    std::string mat_type2encoding(int mat_type);

private:
    typedef struct camera_topic {
        std::string pub_str_head_camera = "camera";
        std::string pub_str_depth = "/depth/image_raw";
        std::string pub_str_depth_info = "/depth/camera_info";
        std::string pub_str_pointcloud = "/pointcloud";
        std::string pub_str_left = "/left/image_raw";
        std::string pub_str_left_rect = "/left/image_rect_raw";
        std::string pub_str_left_camrea_info = "/left/camera_info";
        std::string pub_str_right = "/right/image_raw";
        std::string pub_str_right_rect = "/right/image_rect_raw";
        std::string pub_str_right_camrea_info = "/right/camera_info";
        std::string pub_str_color = "/color/image_raw";
        std::string pub_str_color_info = "/color/camera_info";
    } CAMERA_TOPIC;
    CAMERA_TOPIC cameraTopic_;

    typedef struct dev_unit {
        image_transport::Publisher pub_depth;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_ir_left;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_ir_left_rect;
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_left_camera_info;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_ir_right;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_ir_right_rect;
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_right_camera_info;
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_depth_info;
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_depth_camera_info;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pointcloud;
        rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_color;
        rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_color_info;

    } DEV_UNIT;
    std::vector<DEV_UNIT> devs_;

private:
    void createParamServ(rclcpp::Node * node, std::string name, configuru::Config& a);
    //rclcpp::SensorDataQoS qos;
    std::shared_ptr<rclcpp::Service<std_srvs::srv::SetBool>> enableService_;
    std::vector<sensor_msgs::msg::CameraInfo> colorCamInfo_;
    std::vector<sensor_msgs::msg::CameraInfo> depthCamInfo_;
    std::vector<sensor_msgs::msg::CameraInfo> leftIrCamInfo_;
    std::vector<sensor_msgs::msg::CameraInfo> rightIrCamInfo_;
    std::vector<std::pair<cv::Mat, cv::Mat>> leftMap_; 
    std::vector<std::pair<cv::Mat, cv::Mat>> rightMap_; 
    
    //thread config
    std::mutex dataLock_;
    std::mutex runMutex_;
    std::thread runThread_;
    std::condition_variable condVar_;
    int capStatus_;
    bool stopThread_;
    bool startLoop_;

    // camera config
    float maxDistance_;
    int bandWidth_;
    int irPower_;
    bool irSwitch_;
    bool depthStreamSwitch_;
    bool irStreamSwitch_;
    bool irRectStreamSwitch_;
    bool colorStreamSwitch_;
    bool publishIrRawImage_;
    bool publishPointCloud_;
 
    size_t devNum_;
    std::vector<int> cameraOrder_;
    std::shared_ptr<rclcpp::ParameterEventHandler> paramSubscriber;
    std::vector<std::shared_ptr<rclcpp::ParameterCallbackHandle>> cb_handles_;

    configuru::Config cfgConf_;
    configuru::Config cfgConfParamPrivate_;

    // streames monitor
    rclcpp::TimerBase::SharedPtr streamsMonitor_;
    std::vector<int> streamStatus_;
    int startMonitor_;

};
#endif
