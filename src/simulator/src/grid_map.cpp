#include "grid_map.h"


void GridMap::initMap(ros::NodeHandle& nh)
{
    std::cout << "\033[42m" << "---- Gridmap Init ----"  << "\033[0m" << std::endl;

    double x_size, y_size, z_size;
    nh.param("grid_map/resolution", mp_.resolution_, 0.1);
    nh.param("grid_map/map_size_x", x_size, 40.0);                  
    nh.param("grid_map/map_size_y", y_size, 20.0);
    nh.param("grid_map/map_size_z", z_size, 6.0);
    nh.param("use_Prebuild_Map", use_Prebuild_Map_, false);   
    nh.param("grid_map/ground_height", mp_.ground_height_, -0.01);                    // 初始距离地面高度


    mp_.resolution_inv_ = 1 / mp_.resolution_;
    mp_.map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_.ground_height_);
    std::cout << "map_origin: " << mp_.map_origin_(0) << ", " 
                                << mp_.map_origin_(1) << ", " 
                                << mp_.map_origin_(2) << std::endl;
    mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);


    // 地图边界值还与无人机仿真模型的初始位置有关
    mp_.map_min_boundary_ = mp_.map_origin_;                        // -x_size / 2.0, -y_size / 2.0, mp_.ground_height_
    mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;        // x_size / 2.0, y_size / 2.0, mp_.ground_height_+ z_size

    std::cout << "min_boundary: " << mp_.map_min_boundary_(0) << ", " << mp_.map_min_boundary_(1) << ", " << mp_.map_min_boundary_(2) << std::endl;
    std::cout << "max_boundary: " << mp_.map_max_boundary_(0) << ", " << mp_.map_max_boundary_(1) << ", " << mp_.map_max_boundary_(2) << std::endl;

    for (int i = 0; i < 3; ++i)
        mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);
    int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);
    md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);
    std::cout << "mp_.map_voxel_num: " << mp_.map_voxel_num_(0) << ", " << mp_.map_voxel_num_(1) << ", " << mp_.map_voxel_num_(2) << std::endl;
    // 根据实际(仿真)相机的坐标系相对体坐标系转换
    // md_.cam2body_ << 0.0, 0.0, -1.0, 0.0,     // X_body = -Z_camera
    //                 -1.0, 0.0,  0.0, 0.0,     // Y_body = -X_camera  
    //                  0.0, 1.0,  0.0, 0.0,     // Z_body =  Y_camera
    //                  0.0, 0.0,  0.0, 1.0;


    MapData_Init_flag = false;
    cloud_sub_ = node_.subscribe("/pointcloud_map", 10, &GridMap::cloudCallback, this);

    // ---- 可视化发布 ---- //
    // map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/occupancy", 10);
    // map_inf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/occupancy_inflate", 10);
    // map_pub_ = node_.advertise<sensor_msgs::PointCloud2>("/grid_map/occupancy", 10);

    std::cout << "\033[42m" << "---- Gridmap Init competed----"  << "\033[0m" << "\n" << std::endl;
}

void GridMap::resetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos)
{
    Eigen::Vector3i min_id, max_id;
    posToIndex(min_pos, min_id);
    posToIndex(max_pos, max_id);

    boundIndex(min_id);
    boundIndex(max_id);

    // 重置占用缓冲区
    for(int x = min_id(0); x <= max_id(0); ++x)
        for(int y = min_id(1); y <= max_id(1); ++y)
            for(int z = min_id(2); z <= max_id(2); ++z)
            {
                md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
            }
}


void GridMap::clearAndInflateLocalMap()
{
    const int vec_margin = 5;

    // =============== 设置边界框的外边距 =============== //
    Eigen::Vector3i min_cut = md_.local_bound_min_ - Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
    Eigen::Vector3i max_cut = md_.local_bound_max_ + Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);

    boundIndex(min_cut);
    boundIndex(max_cut);

    Eigen::Vector3i min_cut_m = min_cut - Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
    Eigen::Vector3i max_cut_m = max_cut + Eigen::Vector3i(vec_margin, vec_margin, vec_margin);

    boundIndex(min_cut_m);
    boundIndex(max_cut_m);

    // =============== 清除边界框外部的栅格数据 =============== //
    // for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
    //     for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
    //     {
    //         for (int z = min_cut_m(2); z < min_cut(2); ++z)
    //         {
    //             int idx = toAddress(x, y, z);
    //             md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    //         }

    //         for (int z = max_cut(2) + 1; z <= max_cut_m(2); ++z)
    //         {
    //             int idx = toAddress(x, y, z);
    //             md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    //         }
    //     }
    // for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
    //     for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
    //     {
    //         for (int y = min_cut_m(1); y < min_cut(1); ++y)
    //         {
    //             int idx = toAddress(x, y, z);
    //             md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    //         }

    //         for (int y = max_cut(1) + 1; y <= max_cut_m(1); ++y)
    //         {
    //             int idx = toAddress(x, y, z);
    //             md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    //         }
    //     }
    // for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
    //     for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
    //     {
    //         for (int x = min_cut_m(0); x < min_cut(0); ++x)
    //         {
    //             int idx = toAddress(x, y, z);
    //             md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    //         }

    //         for (int x = max_cut(0) + 1; x <= max_cut_m(0); ++x)
    //         {
    //             int idx = toAddress(x, y, z);
    //             md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    //         }
    //     }

}

void GridMap::visCallback(const ros::TimerEvent& /*event*/)
{
    // publishMap();
    publishMapInflate(true);
}

void GridMap::publishMap()
{

}

void GridMap::publishMapInflate(bool all_info)          // 发布膨胀后的地图
{
    // 若无订阅,则返回
    if(map_inf_pub_.getNumSubscribers() <= 0)
        return;

    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;

    // 局部范围
    Eigen::Vector3i min_cut = md_.local_bound_min_;
    Eigen::Vector3i max_cut = md_.local_bound_max_;


    if(all_info)
    {
        int lmm = mp_.local_map_margin_;        
        min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
        max_cut += Eigen::Vector3i(lmm, lmm, lmm);
    }   


    boundIndex(min_cut);
    boundIndex(max_cut);

    // 对局部进行膨胀
    for(int x = min_cut(0); x<=max_cut(0); ++x)
        for (int y = min_cut(1); y<=max_cut(1); ++y)
            for(int z = min_cut(2); z<= max_cut(2); ++z)
            {
                // 跳过非障碍物点
                if(md_.occupancy_buffer_inflate_[toAddress(x, y, z)] == 0)
                    continue;

                Eigen::Vector3d pos;
                indexToPos(Eigen::Vector3i(x, y, z), pos);

                if (pos(2) > mp_.visualization_truncate_height_)
                    continue;

                pt.x = pos(0);
                pt.y = pos(1);
                pt.z = pos(2);
                cloud.push_back(pt);
            }
    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = mp_.frame_id_;
    sensor_msgs::PointCloud2 cloud_msg;

    pcl::toROSMsg(cloud, cloud_msg);
    map_inf_pub_.publish(cloud_msg);

    ROS_INFO("pub map");
}

void GridMap::getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size)
{
  ori = mp_.map_origin_, size = mp_.map_size_;
}


void GridMap::updateOccupancyCallback(const ros::TimerEvent& /*event*/)
{
    if(!use_Prebuild_Map_)
    {
        // 1. 深度图像投影

        // 2. 射线投影处理
    }

    // 3.清理和膨胀局部地图
    clearAndInflateLocalMap();


}

void GridMap::cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg)          // 接收局部点云数据并对其进行处理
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
    // std::cout << "have data!" << std::endl;
    
    this->resetBuffer(md_.camera_pos_ - mp_.local_update_range_, md_.camera_pos_ + mp_.local_update_range_);
    pcl::PointXYZ pt;

    // 遍历点云数据，我要做的是对障碍物作出标记，点云每个点本身就是障碍物的位置，只需要将点云坐标转换为栅格地图索引就可以了
    // 测试环节，我要做的是对全局范围内的障碍物作出标记，
    if(!MapData_Init_flag)
    { 
        std::cout << "\033[42m" << "---- gloabl vox init completed----" << "\033[0m" << std::endl;
        
        // 小量，防止边界被截断
        const float epsilon = 0.001f;  
        // 获得点云的边界                                     
        Eigen::Vector4f min_pt, max_pt;
        pcl::getMinMax3D(latest_cloud, min_pt, max_pt);       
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
        // std::vector<int> h_map(grid_total_size, 0);
        for(size_t i = 0; i < latest_cloud.points.size(); i++)
        {
            // 每个点云转换为栅格地图索引
            Eigen::Vector3d point(latest_cloud.points[i].x + epsilon, latest_cloud.points[i].y + epsilon, latest_cloud.points[i].z + epsilon);
            int idx = Vox2Idx(Pos2Vox(point));
            // std::cout << "idx: " << idx << std::endl;
            if(idx < grid_total_size)
            {
                md_.occupancy_buffer_inflate_[idx] = 1;
            }
        }
        MapData_Init_flag = true;
        std::cout << "\033[42m" << "---- gloabl vox init completed----" << "\033[0m" << "\n" << std::endl;
    }

    
    //     if (fabs(dist(0)) < mp_.local_update_range_(0) && fabs(dist(1)) < mp_.local_update_range_(1) &&
    //         fabs(dist(2)) < mp_.local_update_range_(2))
    //     {
    //         /* inflate the point */
    //         for (int x = -inf_step; x <= inf_step; ++x)
    //             for (int y = -inf_step; y <= inf_step; ++y)
    //                 for (int z = -inf_step_z; z <= inf_step_z; ++z)
    //                 {
    //                     p3d_inf(0) = pt.x + x * mp_.resolution_;
    //                     p3d_inf(1) = pt.y + y * mp_.resolution_;
    //                     p3d_inf(2) = pt.z + z * mp_.resolution_;

    //                     max_x = max(max_x, p3d_inf(0));
    //                     max_y = max(max_y, p3d_inf(1));
    //                     max_z = max(max_z, p3d_inf(2));

    //                     min_x = min(min_x, p3d_inf(0));
    //                     min_y = min(min_y, p3d_inf(1));
    //                     min_z = min(min_z, p3d_inf(2));

    //                     posToIndex(p3d_inf, inf_pt);

    //                     if (!isInMap(inf_pt))
    //                         continue;

    //                     int idx_inf = toAddress(inf_pt);

    //                     md_.occupancy_buffer_inflate_[idx_inf] = 1;
    //                 }
    //     }
    // }
    // min_x = min(min_x, md_.camera_pos_(0));
    // min_y = min(min_y, md_.camera_pos_(1));
    // min_z = min(min_z, md_.camera_pos_(2));

    // max_x = max(max_x, md_.camera_pos_(0));
    // max_y = max(max_y, md_.camera_pos_(1));
    // max_z = max(max_z, md_.camera_pos_(2));

    // max_z = max(max_z, mp_.ground_height_);

    // posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
    // posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);

    // boundIndex(md_.local_bound_min_);
    // boundIndex(md_.local_bound_max_);
    
}

void GridMap::DepthPoseCallback(const sensor_msgs::ImageConstPtr& img, 
                                 const nav_msgs::OdometryConstPtr& odom)
{
    // 获得体坐标系的四元数 
    // Eigen::Quaterniond quat(odom->pose.pose.orientation.w, 
    //                         odom->pose.pose.orientation.x, 
    //                         odom->pose.pose.orientation.y, 
    //                         odom->pose.pose.orientation.z);
    // // 获得相机坐标系到世界坐标系的旋转矩阵
    // Eigen::Matrix3d R_wc = quat.toRotationMatrix();
    // Eigen::Matrix4d body2world;
    // cv_bridge::CvImagePtr cv_ptr;
    // cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

    // if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
    // {
    //     (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
    // }
    // cv_ptr->image.copyTo(md_.depth_image_);
    // /* get pose */
    // md_.camera_pos_(0) = pose->pose.position.x;
    // md_.camera_pos_(1) = pose->pose.position.y;
    // md_.camera_pos_(2) = pose->pose.position.z;
    // md_.camera_q_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
    //                                     pose->pose.orientation.y, pose->pose.orientation.z);

}
void GridMap::odomCallback(const nav_msgs::OdometryConstPtr& odom)
{
    // 更新相机的位置
    md_.camera_pos_(0) = odom->pose.pose.position.x;
    md_.camera_pos_(1) = odom->pose.pose.position.y;
    md_.camera_pos_(2) = odom->pose.pose.position.z;
}
