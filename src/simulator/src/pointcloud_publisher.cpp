#include "pointcloud_pub.h"

PointCloudPublisher::PointCloudPublisher(): cloud_(new pcl::PointCloud<pcl::PointXYZ>) {
    // 获取参数
    ros::NodeHandle private_nh("~");    // 私有节点句柄
    private_nh.param<std::string>("pcd_file", pcd_file_, "");       // PCD文件路径
    private_nh.param<std::string>("topic_name", topic_name_, "/pointcloud_map");  // 发布话题名称
    private_nh.param<std::string>("frame_id", frame_id_, "map");    // 点云坐标系
    private_nh.param<double>("publish_rate", publish_rate_, 1.0);   // 发布频率（Hz）
    
    // 创建发布器
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(topic_name_, 10);
    
    // 加载点云数据
    if (loadPCDFile()) {
        ROS_INFO("成功加载点云数据，共 %ld 个点", cloud_->size());
    } else {
        ROS_ERROR("无法加载点云数据");
        return;
    }
    
    // 创建定时器
    timer_ = nh_.createTimer(ros::Duration(1.0/publish_rate_), &PointCloudPublisher::timerCallback, this);
}

bool PointCloudPublisher::loadPCDFile() {
    if (pcd_file_.empty()) {
        ROS_ERROR("PCD文件路径为空");
        return false;
    }
    
    // 检查文件是否存在
    std::ifstream file(pcd_file_);
    if (!file.is_open()) {
        ROS_ERROR("PCD文件不存在: %s", pcd_file_.c_str());
        return false;
    }
    file.close();
    
    try {
        // 使用PCL库加载PCD文件
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_file_, *cloud_) == -1) {
            ROS_ERROR("无法加载PCD文件: %s", pcd_file_.c_str());
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        ROS_ERROR("加载PCD文件时出错: %s", e.what());
        return false;
    }
}

void PointCloudPublisher::timerCallback(const ros::TimerEvent& event) {
    if (cloud_->empty()) {
        ROS_WARN_THROTTLE(5.0, "点云数据为空");
        return;
    }
    
    // 创建PointCloud2消息
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(*cloud_, msg);
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id_;
    
    // 发布消息
    pub_.publish(msg);
    
    ROS_INFO_ONCE("正在发布点云数据到话题: %s", topic_name_.c_str());
}

void PointCloudPublisher::run() {
    if (cloud_->empty()) {
        return;
    }
    
    ROS_INFO("点云发布器已启动");
    ros::spin();
}


int main(int argc, char** argv) {
    ros::init(argc, argv, "pointcloud_publisher");
    
    PointCloudPublisher publisher;
    publisher.run();
    
    return 0;
}