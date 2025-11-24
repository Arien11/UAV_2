#include "pointcloud_pub.h"

PointCloudPublisher::PointCloudPublisher(): cloud_(new pcl::PointCloud<pcl::PointXYZ>) {
    // 获取参数
    ros::NodeHandle private_nh("~");    // 私有节点句柄
    private_nh.param<std::string>("pcd_file", pcd_file_, "/home/arie/map_generator/src/simulator/worlds/generated_env/seed_3.pcd");                       // PCD文件路径
    private_nh.param<std::string>("topic_name", topic_name_, "/pointcloud_map");    // 发布话题名称
    private_nh.param<std::string>("frame_id", frame_id_, "map");                    // 点云坐标系
    private_nh.param<double>("publish_rate", publish_rate_, 1.0);                   // 发布频率（Hz）

    // 创建发布器
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(topic_name_, 10); 
    
    // 加载点云数据
    if (loadPCDFile()) {
        ROS_INFO("successful load pointcloud data %ld points", cloud_->size());
    } else {
        ROS_ERROR("can not load pointcloud data from %s", pcd_file_.c_str());
        return;
    }
    
    // 创建定时器
    pcd_timer_ = nh_.createTimer(ros::Duration(1.0/publish_rate_), &PointCloudPublisher::timerCallback, this);
}

PointCloudPublisher::~PointCloudPublisher() {
    // 停止定时器
    pcd_timer_.stop();
    ROS_INFO("PointCloudPublisher析构完成");
}

bool PointCloudPublisher::loadPCDFile() 
{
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
        ROS_WARN_THROTTLE(5.0, "cloud is empty, cannot publish.");
        return;
    }
    
    // 检查是否有订阅者
    if (pub_.getNumSubscribers() == 0) {
        ROS_WARN_THROTTLE(5.0, "no subscriber connected to topic: %s", topic_name_.c_str());
        return;
    }
    
    // 创建PointCloud2消息
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(*cloud_, msg);        // PCL转ROS消息
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = frame_id_;
    
    // 发布消息
    pub_.publish(msg);
    
    ROS_INFO_THROTTLE(10.0, "publish %ld points to topic: %s", cloud_->size(), topic_name_.c_str());
}

void PointCloudPublisher::run() {
    if (cloud_->empty()) {
        return;
    }
    // 等待RViz启动完成
    ros::Duration(2.0).sleep();
    
    ROS_INFO("pointcloud publisher started, publish data to topic: %s", topic_name_.c_str());
    
    // 立即发布一次点云数据
    timerCallback(ros::TimerEvent());
    ROS_INFO("pointcloud publisher started");
    
}


int main(int argc, char** argv) {
    ros::init(argc, argv, "pointcloud_publisher");
    ros::NodeHandle nh("~");

    PointCloudPublisher publisher;

    publisher.run();
    ros::spin();
    return 0;
}