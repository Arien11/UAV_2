#ifndef POINTCLOUD__PUB_H
#define POINTCLOUD_PUB_H

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <string>

class PointCloudPublisher {
private:
    ros::NodeHandle nh_;
    ros::Publisher pub_;        // 点云话题发布器`
    ros::Timer pcd_timer_;          // 定时器周期发布点云话题

    std::string pcd_file_;      // PCD文件路径
    std::string topic_name_;    // 发布的点云话题名称
    std::string frame_id_;      // 点云坐标系
    double publish_rate_;       // 发布频率
    bool is_loaded_ = false;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_; // 点云数据


    bool loadPCDFile();        // 加载PCD文件
    void timerCallback(const ros::TimerEvent&); // 定时器回调函数

public:
    PointCloudPublisher();      // 构造函数
    ~PointCloudPublisher();     // 析构函数
    void run();                  // 运行发布器
    bool isLoaded() const { return is_loaded_; }

    pcl::PointCloud<pcl::PointXYZ>::Ptr getCloud() const { return cloud_; }
    size_t getCloudSize() const { return cloud_->size(); }
};
#endif