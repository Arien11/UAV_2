#include "plan_env/grid_map.h"

void GridMap::initMap(ros::NodeHandle& nh)
{
    node_ = nh;
    // // 从参数服务器获取参数
    // nh.param("map_frame_id", frame_id_, std::string("map"));
    // nh.param("map_resolution", resolution_, 0.1);
    // nh.param("map_size_x", size_x_, 100.0);
    // nh.param("map_size_y", size_y_, 100.0);
    // nh.param("map_size_z", size_z_, 10.0);
    cloud_sub_ = node_.subscribe("/pointcloud_map", 10, &GridMap::cloudCallback, this);

    // map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/occupancy", 10);
}



void GridMap::cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg)          // 接收点云数据并对其进行处理
{
    pcl::PointCloud<pcl::PointXYZ> latest_cloud;
    pcl::fromROSMsg(*msg, latest_cloud);
    if (latest_cloud.points.size() == 0)
    {
        std::cout << "no data!" << std::endl;
        return;
    }
        

    if (isnan(md_.camera_pos_(0)) || isnan(md_.camera_pos_(1)) || isnan(md_.camera_pos_(2)))
        return;
//   this->resetBuffer(md_.camera_pos_ - mp_.local_update_range_, md_.camera_pos_ + mp_.local_update_range_);
    pcl::PointXYZ pt;
    Eigen::Vector3d p3d, p3d_inf;
    std::cout << "have data!" << std::endl;

}