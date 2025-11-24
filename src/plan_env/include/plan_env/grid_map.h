#ifndef _GRID_MAP_H
#define _GRID_MAP_H

#include <Eigen/Eigen>
#include <Eigen/StdVector>
// #include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>
#include <random>
#include <nav_msgs/Odometry.h>
#include <queue>
#include <ros/ros.h>
#include <tuple>
#include <visualization_msgs/Marker.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>


#define logit(x) (log((x) / (1 - (x))))

using namespace std;


struct MappingParameters            // 配置参数
{
    Eigen::Vector3d map_origins_, map_size_;
    Eigen::Vector3d map_min_boundary_, map_max_boundary_;
    Eigen::Vector3i map_voxel_num_;
    Eigen::Vector3d local_update_range_;

    double resolution_, resolution_inv_;
    double obstacles_inflation_;
    
      /* camera parameters */
    double cx_, cy_, fx_, fy_;      // cx_, cy_: 相机坐标， fx_, fy_: 相机内参（焦距）


};

struct MappingData                 // 过程数据
{
    std::vector<double> occupancy_buffer_;
    std::vector<char> occupancy_buffer_inflate_;

    Eigen::Vector3d camera_pos_, last_camera_pos_;
    Eigen::Quaterniond camera_q_, last_camera_q_;

    Eigen::Matrix4d cam2body_;

    vector<Eigen::Vector3d> proj_points_;
    int proj_points_cnt;

};


class GridMap 
{
public:
    GridMap();
    ~GridMap();

    void resetBuffer();
    void resetBuffer(Eigen::Vector3d min, Eigen::Vector3d max);

    void initMap(ros::NodeHandle& nh);

    void publishMap();
    void publishMapInflate(bool all_info = false);

    inline bool isInMap(const Eigen::Vector3d & pos);
    // inline bool isInMap(const);

    typedef std::shared_ptr<GridMap> Ptr;           //  外部使用的智能指针
private:
    MappingParameters mp_;
    MappingData md_;
    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg);


    ros::NodeHandle node_;
    ros::Subscriber cloud_sub_;

    ros::Publisher map_pub_;   
    
    

};



#endif