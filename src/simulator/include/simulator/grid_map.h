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
#include <pcl/common/common.h>               // For pcl::getMinMax3D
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
    float occupy_threshold_;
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

    int grid_size_x_, grid_size_y_, grid_size_z_, grid_size_yz_;
    
    cv::Mat depth_image_, last_depth_image_;
    int image_cnt_;

    Eigen::Vector3i local_bound_min_, local_bound_max_;

    float origin_x_, origin_y_, origin_z_;
    Eigen::Vector3f min_boundary_, max_boundary_;       // 位置边界
    vector<Eigen::Vector3d> proj_points_;
    int proj_points_cnt;

};

class GridMap 
{
public:
    GridMap(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud){
        std::cout << "\033[42m" << "---- gloabl vox init completed----" << "\033[0m" << std::endl;
        mp_.resolution_ = 0.1;
        mp_.resolution_inv_ = 1.0 / mp_.resolution_;
        mp_.obstacles_inflation_ = 0.099;
        mp_.local_update_range_(0) = 5.5;
        mp_.local_update_range_(1) = 5.5;
        mp_.local_update_range_(2) = 4.5;
        MapData_Init_flag = false;
        // 小量，防止边界被截断
        const float epsilon = 0.001f;  
        // 获得点云的边界                                   
        Eigen::Vector4f min_pt, max_pt;
        pcl::getMinMax3D(*cloud, min_pt, max_pt);       
        md_.min_boundary_(0) = min_pt(0);
        md_.min_boundary_(1) = min_pt(1);
        md_.min_boundary_(2) = min_pt(2);
        md_.max_boundary_(0) = max_pt(0);
        md_.max_boundary_(1) = max_pt(1);
        md_.max_boundary_(2) = max_pt(2);
        Eigen::Vector3f origin(min_pt(0), min_pt(1), min_pt(2));    

        std::cout << "min(origin): " << md_.min_boundary_(0) << ", " 
                                     << md_.min_boundary_(1) << ", " 
                                     << md_.min_boundary_(2) << std::endl;
        std::cout << "max: " << md_.max_boundary_(0) << ", " 
                             << md_.max_boundary_(1) << ", " 
                             << md_.max_boundary_(2) << std::endl;

        md_.origin_x_ = origin(0);
        md_.origin_y_ = origin(1);
        md_.origin_z_ = origin(2);


        // 地图尺寸获取与边界处理
        float length = max_pt(0) - min_pt(0) + 2 * epsilon;                 
        float width  = max_pt(1) - min_pt(1) + 2 * epsilon;         
        float height = max_pt(2) - min_pt(2) + 2 * epsilon;
        Eigen::Vector3f map_size(length, width, height);            

        // 栅格地图尺寸获取 ceil(mp_.map_size_(i) / mp_.resolution_);
        Eigen::Vector3i grid_size;
        grid_size(0) = ceil(map_size(0) / mp_.resolution_);
        grid_size(1) = ceil(map_size(1) / mp_.resolution_);
        grid_size(2) = ceil(map_size(2) / mp_.resolution_);
        int grid_total_size = grid_size(0) * grid_size(1) * grid_size(2);
        std::cout << "grid_total_size: " << grid_total_size << std::endl;
        md_.occupancy_buffer_inflate_ = vector<char>(grid_total_size, 0);

        md_.grid_size_x_  = grid_size(0); 
        md_.grid_size_y_  = grid_size(1); 
        md_.grid_size_z_  = grid_size(2); 
        md_.grid_size_yz_ = grid_size(1) * grid_size(2);
        std::cout << "grid_size: " << md_.grid_size_x_ << ", " 
                                   << md_.grid_size_y_ << ", " 
                                   << md_.grid_size_z_ << ", " 
                                   << md_.grid_size_yz_ << std::endl;
        float occupy_threshold_ = 1;
        float raycast_step_ = mp_.resolution_;

        // 点云转占据栅格地图
        std::vector<int> h_map(grid_total_size, 0);
        for(size_t i = 0; i < cloud->points.size(); i++)
        {
            // 每个点云转换为栅格地图索引
            Eigen::Vector3d point(cloud->points[i].x + epsilon, cloud->points[i].y + epsilon, cloud->points[i].z + epsilon);
            int idx = Vox2Idx(Pos2Vox(point));
            // std::cout << "idx: " << idx << std::endl;
            if(idx < grid_total_size)
            {
                md_.occupancy_buffer_inflate_[idx] = 1;
            }
        }
        MapData_Init_flag = true;

        // cloud_sub_ =
        //     nh_.subscribe<sensor_msgs::PointCloud2>("/Simulidar_points", 10, &GridMap::cloudCallback, this);
        // odom_sub_  =
        //     nh_.subscribe<nav_msgs::Odometry>("/sim/odom", 10, &GridMap::odomCallback, this);
        std::cout << "\033[42m" << "---- gloabl vox init completed----" << "\033[0m" << "\n" << std::endl;
    }
    ~GridMap(){}

    void resetBuffer();
    void resetBuffer(Eigen::Vector3d min, Eigen::Vector3d max);

    inline Eigen::Vector3i Pos2Vox(const Eigen::Vector3d& pos);
    inline Eigen::Vector3f Vox2Pos(const Eigen::Vector3i& vox);
    inline int             Vox2Idx(const Eigen::Vector3i& vox);
    inline Eigen::Vector3i Idx2Vox(int idx);
    inline int             Vox2Idx(int& x, int& y, int& z);

    inline void boundVox(Eigen::Vector3i &vox);

    // void initMap(ros::NodeHandle& nh);

    void getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size);
    
    inline bool isInMap(const Eigen::Vector3d& pos);
    inline bool isInMap(const Eigen::Vector3i& idx);
    // inline bool isInMap(const);
    inline int mapQuery(const Eigen::Vector3d &pos);

    // inline int getInflateOccupancy(Eigen::Vector3d pos);
    // inline void inflatePoint(const Eigen::Vector3i& pt, int step, vector<Eigen::Vector3i>& pts);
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

    ros::NodeHandle nh_;
    ros::Subscriber cloud_sub_, odom_sub_;

    ros::Publisher map_pub_;    
    ros::Publisher map_inf_pub_;    


    bool use_Prebuild_Map_;


};
// 0 0 0.999999
inline Eigen::Vector3i GridMap::Pos2Vox(const Eigen::Vector3d &pos)
{
    Eigen::Vector3i vox;
    vox(0) = floor((pos(0) - md_.origin_x_) / mp_.resolution_);
    vox(1) = floor((pos(1) - md_.origin_y_) / mp_.resolution_);
    vox(2) = floor((pos(2) - md_.origin_z_) / mp_.resolution_);
    return vox;
}

inline Eigen::Vector3f GridMap::Vox2Pos(const Eigen::Vector3i &vox)
{
    Eigen::Vector3f pos;
    pos(0) = (vox(0) + 0.5f) * mp_.resolution_ + md_.origin_x_;
    pos(1) = (vox(1) + 0.5f) * mp_.resolution_ + md_.origin_y_;
    pos(2) = (vox(2) + 0.5f) * mp_.resolution_ + md_.origin_z_;
    return pos;
}

inline int GridMap::Vox2Idx(const Eigen::Vector3i &vox)
{
    return vox(0) * md_.grid_size_yz_ + vox(1) * md_.grid_size_z_ + vox(2);
}


inline int GridMap::Vox2Idx(int& x, int& y, int& z)
{
    return x * md_.grid_size_yz_ + y * md_.grid_size_z_ + z;
}

inline Eigen::Vector3i GridMap::Idx2Vox(int idx)
{
    return Eigen::Vector3i(idx / md_.grid_size_yz_, (idx % md_.grid_size_yz_) / md_.grid_size_z_, idx % md_.grid_size_z_);
 
}



inline void GridMap::boundVox(Eigen::Vector3i &vox) {
  Eigen::Vector3i vox1;
  vox1(0) = max(min(vox(0), md_.grid_size_x_ - 1), 0);
  vox1(1) = max(min(vox(1), md_.grid_size_y_ - 1), 0);
  vox1(2) = max(min(vox(2), md_.grid_size_z_ - 1), 0);
  vox = vox1;
}


// inline bool GridMap::isInMap(const Eigen::Vector3d& pos)
// {
//   // std::cout << "pos: " << pos.transpose() << std::endl;
//   if (pos(0) < mp_.map_min_boundary_(0) + 1e-4 || pos(1) < mp_.map_min_boundary_(1) + 1e-4 ||
//       pos(2) < mp_.map_min_boundary_(2) + 1e-4)
//   {
//     // cout << "less than min range!" << endl;
//     return false;
//   }
//   if (pos(0) > mp_.map_max_boundary_(0) - 1e-4 || pos(1) > mp_.map_max_boundary_(1) - 1e-4 ||
//       pos(2) > mp_.map_max_boundary_(2) - 1e-4)
//   {
//     // cout << "greater than max range!" << endl;
//     return false;
//   }
//   return true;
// }
inline bool GridMap::isInMap(const Eigen::Vector3d& pos)
{
  // std::cout << "pos: " << pos.transpose() << std::endl;
  if (pos(0) < md_.min_boundary_(0) + 1e-4 || pos(1) < md_.min_boundary_(1) + 1e-4 ||
      pos(2) < md_.min_boundary_(2) + 1e-4)
  {
    // cout << "less than min range!" << endl;
    return false;
  }
  if (pos(0) > md_.max_boundary_(0) - 1e-4 || pos(1) > md_.max_boundary_(1) - 1e-4 ||
      pos(2) > md_.max_boundary_(2) - 1e-4)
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
  if (idx(0) > md_.grid_size_x_ - 1 || idx(1) > md_.grid_size_y_ - 1 || idx(2) > md_.grid_size_z_ - 1)
  {
    return false;
  }
  return true;
}



inline int GridMap::mapQuery(const Eigen::Vector3d &pos)
{
  if (!isInMap(pos))
    return -1;
  int idx = Vox2Idx(Pos2Vox(pos));
  // if(MapData_Init_flag)
  //   std::cout << "idx: " << idx << std::endl;
  return int(md_.occupancy_buffer_inflate_[idx]);
}


// inline int GridMap::getInflateOccupancy(Eigen::Vector3d pos)
// {
//   if (!isInMap(pos))
//     return -1;

//   Eigen::Vector3i id;
//   posToIndex(pos, id);

//   return int(md_.occupancy_buffer_inflate_[toAddress(id)]);
// }


inline double GridMap::getResolution()
{
  return mp_.resolution_;
}
#endif