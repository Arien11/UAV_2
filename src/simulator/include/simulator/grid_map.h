#ifndef _GRID_MAP_H
#define _GRID_MAP_H

#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <cv_bridge/cv_bridge.h>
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
    Eigen::Vector3d map_origin_, map_size_;                    
    Eigen::Vector3d map_min_boundary_, map_max_boundary_;       // 位置边界
    Eigen::Vector3i map_voxel_num_;                             // 索引最大值
    Eigen::Vector3d local_update_range_;                        // 局部检测范围

    double resolution_, resolution_inv_;
    double obstacles_inflation_;
    
    /* camera parameters */
    double cx_, cy_, fx_, fy_;                                  // cx_(cy_):相机坐标，fx_(fy_):相机内参（焦距）

    int local_map_margin_;
    double visualization_truncate_height_;
    double ground_height_;
    char frame_id_;
};

struct MappingData                  // 过程数据
{
    std::vector<double> occupancy_buffer_;
    std::vector<char> occupancy_buffer_inflate_;
    Eigen::Matrix4d cam2body_;
    Eigen::Vector3d camera_pos_, last_camera_pos_;
    Eigen::Quaterniond camera_q_, last_camera_q_;

    cv::Mat depth_image_, last_depth_image_;
    int image_cnt_;

    Eigen::Vector3i local_bound_min_, local_bound_max_;
    

    vector<Eigen::Vector3d> proj_points_;
    int proj_points_cnt;

};


class GridMap 
{
public:
    GridMap(){}
    ~GridMap(){}

    void resetBuffer();
    void resetBuffer(Eigen::Vector3d min, Eigen::Vector3d max);

    inline void Pos2Vox(const Eigen::Vector3d& Vox, Eigen::Vector3f& Pos);
    inline void Vox2Pos(const Eigen::Vector3d& Vox, Eigen::Vector3f& Pos);
    inline void Vox2Idx(const Eigen::Vector3d& Vox, Eigen::Vector3i& idx);
    inline void Idx2Vox(const Eigen::Vector3d& Vox, Eigen::Vector3i& idx);

    inline void posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id);
    inline void indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos);
    inline int toAddress(const Eigen::Vector3i& id);
    inline int toAddress(int& x, int& y, int& z);
    // inline bool isInMap(const Eigen::Vector3d& pos);
    // inline bool isInMap(const Eigen::Vector3i& idx);
    inline void boundIndex(Eigen::Vector3i& id);

    void initMap(ros::NodeHandle& nh);

    void getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size);
    
    inline bool isInMap(const Eigen::Vector3d& pos);
    inline bool isInMap(const Eigen::Vector3i& idx);
    // inline bool isInMap(const);

    inline int getInflateOccupancy(Eigen::Vector3d pos);
    inline void inflatePoint(const Eigen::Vector3i& pt, int step, vector<Eigen::Vector3i>& pts);
    inline double getResolution();

    typedef std::shared_ptr<GridMap> Ptr;           //  外部使用的智能指针
    bool MapData_Init_flag;

private:
    MappingParameters mp_;
    MappingData md_;
    void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg);
    void visCallback(const ros::TimerEvent& /*event*/);
    void DepthPoseCallback(const sensor_msgs::ImageConstPtr& img, 
                            const nav_msgs::OdometryConstPtr& odom);
    void odomCallback(const nav_msgs::OdometryConstPtr& msg);
    void publishMap();
    void publishMapInflate(bool all_info = false);
    void clearAndInflateLocalMap();
    void updateOccupancyCallback(const ros::TimerEvent& /*event*/);

    ros::NodeHandle node_;
    ros::Subscriber cloud_sub_;

    ros::Publisher map_pub_;    
    ros::Publisher map_inf_pub_;    

    
    bool use_Prebuild_Map_;


};



inline void Pos2Vox(const Eigen::Vector3d& Vox, Eigen::Vector3f& Pos)
{

}

inline void Vox2Pos(const Eigen::Vector3d& Vox, Eigen::Vector3f& Pos)
{

}

inline void Vox2Idx(const Eigen::Vector3d& Vox, Eigen::Vector3i& idx)
{

}

inline void Idx2Vox(const Eigen::Vector3d& Vox, Eigen::Vector3i& idx)
{

}


inline void GridMap::posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id)   // 将3D世界坐标转换为栅格索引
{
  for (int i = 0; i < 3; ++i)
    id(i) = floor((pos(i) - mp_.map_origin_(i)) * mp_.resolution_inv_);
}

inline void GridMap::boundIndex(Eigen::Vector3i& id)                            // 索引边界限制
{
    Eigen::Vector3i id1;
    id1(0) = max(min(id(0), mp_.map_voxel_num_(0) - 1), 0);
    id1(1) = max(min(id(1), mp_.map_voxel_num_(1) - 1), 0);
    id1(2) = max(min(id(2), mp_.map_voxel_num_(2) - 1), 0);
    id = id1;
}

inline int GridMap::toAddress(const Eigen::Vector3i& id)
{
    return id(0) + id(1) * mp_.map_voxel_num_(0) + id(2) * mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1);
}

inline int GridMap::toAddress(int& x, int& y, int& z)
{
    return x + y * mp_.map_voxel_num_(0) + z * mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1);
}

inline void GridMap::indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos)   // 将栅格索引转换为3D世界坐标
{
    for (int i = 0; i < 3; ++i)
        pos(i) = mp_.map_origin_(i) + (id(i) + 0.5) * mp_.resolution_;
}

inline bool GridMap::isInMap(const Eigen::Vector3d& pos)
{
  // std::cout << "pos: " << pos.transpose() << std::endl;
  if (pos(0) < mp_.map_min_boundary_(0) + 1e-4 || pos(1) < mp_.map_min_boundary_(1) + 1e-4 ||
      pos(2) < mp_.map_min_boundary_(2) + 1e-4)
  {
    // cout << "less than min range!" << endl;
    return false;
  }
  if (pos(0) > mp_.map_max_boundary_(0) - 1e-4 || pos(1) > mp_.map_max_boundary_(1) - 1e-4 ||
      pos(2) > mp_.map_max_boundary_(2) - 1e-4)
  {
    // cout << "greater than max range!" << endl;
    return false;
  }
  return true;
}

inline bool GridMap::isInMap(const Eigen::Vector3i& idx)
{
  if (idx(0) < 0 || idx(1) < 0 || idx(2) < 0)
  {
    return false;
  }
  if (idx(0) > mp_.map_voxel_num_(0) - 1 || idx(1) > mp_.map_voxel_num_(1) - 1 || idx(2) > mp_.map_voxel_num_(2) - 1)
  {
    return false;
  }
  return true;
}

inline int GridMap::getInflateOccupancy(Eigen::Vector3d pos)
{
  if (!isInMap(pos))
    return -1;

  Eigen::Vector3i id;
  posToIndex(pos, id);

  return int(md_.occupancy_buffer_inflate_[toAddress(id)]);
}


inline double GridMap::getResolution()
{
  return mp_.resolution_;
}
#endif