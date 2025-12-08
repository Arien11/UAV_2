#ifndef SENSOR_SIMULATOR_H
#define SENSOR_SIMULATOR_H
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Image.h>
#include <pcl_ros/point_cloud.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <nav_msgs/Odometry.h>
#include <pcl/octree/octree_search.h>
#include <yaml-cpp/yaml.h>
#include <simulator/grid_map.h>

class SensorSimulator
{
public:
    SensorSimulator(ros::NodeHandle& nh_){
        std::cout << "\033[42m" << "---- SimSensor Init ----"  << "\033[0m" << std::endl;
        // 读取配置文件 ========================================
        // YAML::Node config = YAML::LoadFile("/home/arie/map_generator/src/simulator/config/config.yaml");
        std::string pcd_file = "/home/arie/map_generator/src/simulator/worlds/generated_env/seed_6.pcd";
        float depth_fps =  33;
        float lidar_fps =  10;
        float vertical_angle_end = 15.0f;           // 垂直角度范围的结束角度
        float vertical_angle_start = -15.0f;        // 垂直角度范围的开始角度
        int vertical_lines = 16;                   // 扫描行数
        int horizontal_num = 360;
        // 读取点云文件 ========================================  
        cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::PointCloud<pcl::PointXYZ>::Ptr orig_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        std::cout << "Reading Point Cloud..."  << std::endl;
        if (pcl::io::loadPCDFile(pcd_file, *orig_cloud) == -1) {
            PCL_ERROR("Couldn't read PCD file \n");
            return;
        }
        *cloud = *orig_cloud;
        std::cout << "Point Cloud load Completed..." << std::endl;
        
        // 构建八叉树 ========================================
        std::cout << "Building Octree..."  << std::endl;
        float resolution = 0.1f;
        octree = pcl::octree::OctreePointCloudSearch<pcl::PointXYZ>::Ptr(
            new pcl::octree::OctreePointCloudSearch<pcl::PointXYZ>(resolution));
        octree->setInputCloud(cloud);
        octree->addPointsFromInputCloud();
        std::cout << "Octree Completed..." << std::endl;

        // ROS通信 ========================================
        image_pub_ = nh_.advertise<sensor_msgs::Image>("/depth_image", 1);
        point_cloud_pub_ = nh_.advertise<pcl::PointCloud<pcl::PointXYZ>>("/Simulidar_points", 1);

        odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("/sim/odom", 1, &SensorSimulator::odomCallback, this);
        
        timer_depth_ = nh_.createTimer(ros::Duration(1 / depth_fps), &SensorSimulator::timerDepthCallback, this);
        timer_lidar = nh_.createTimer(ros::Duration(1 / lidar_fps), &SensorSimulator::timerLidarCallback, this);

        std::cout << "\033[42m" << "---- SimSensor Init competed----"  << "\033[0m" << "\n" << std::endl;
    }
    // ~SensorSimulator();
    
    cv::Mat renderDepthImage();
    pcl::PointCloud<pcl::PointXYZ> renderLidarPointcloud();
    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg);
    void timerDepthCallback(const ros::TimerEvent& event);
    void timerLidarCallback(const ros::TimerEvent& event);

private:

    // odom data
    Eigen::Quaternionf quat;
    Eigen::Vector3f pos;
    bool odom_init{false};

    // point cloud ptr
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    pcl::octree::OctreePointCloudSearch<pcl::PointXYZ>::Ptr octree;
    // default camera param
    float fx = 80.0f; // focal length x
    float fy = 80.0f; // focal length y
    float cx = 80.0f; // principal point x (image center)
    float cy = 45.0f; // principal point y (image center)
    int image_width = 160;
    int image_height = 90;
    float max_depth_dist{20};
    bool normalize_depth{false};
    bool render_depth{false};

    // default lidar param
    int vertical_lines = 16;            // 纵向16线
    float vertical_angle_start = -15.0; // 起始垂直角度
    float vertical_angle_end = 15.0;    // 结束垂直角度
    int horizontal_num = 360;           // 水平360点
    float horizontal_resolution = 1.0;  // 水平分辨率为1度
    float max_lidar_dist{50};
    bool render_lidar{true};



    ros::NodeHandle nh_;
    ros::Publisher image_pub_, point_cloud_pub_;

    ros::Subscriber odom_sub_;
    ros::Timer timer_depth_, timer_lidar;
};


#endif