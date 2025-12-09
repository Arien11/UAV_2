#include "simulator/sensor_simulator.h"


/**
* @brief 仿真深度相机，利用点云信息转为深度图像。
*        发布话题： "/depth_image"
*/
cv::Mat SensorSimulator::renderDepthImage()
{
    // 存储深度图像数据，初始化所有像素值为最大浮点数,最大值明确表示"未检测到障碍物"
    cv::Mat depth_image(image_height, image_width, CV_32FC1, cv::Scalar(std::numeric_limits<float>::max()));
    // 相机坐标系到世界坐标系的旋转矩阵
    Eigen::Matrix3f R_wc = quat.toRotationMatrix();     // c->w
    Eigen::Matrix3f R_cw = R_wc.inverse();              // w->c

    auto start = std::chrono::high_resolution_clock::now();
// 将紧随其后的for循环并行化执行，利用多核CPU同时处理多个像素的计算
#pragma omp parallel for
    for(int v = 0; v < image_height; ++v)
    {
        for(int u = 0; u < image_width; ++u)
        {
            // 计算射线方向，二维像素点转三维点云(深度图计算公式转换)
            float y = -(u - cx) / fx;
            float z = -(v - cy) / fy;
            float x = -1.0f;
            Eigen::Vector3f d(x, y, z);
            d.normalize();

            Eigen::Vector3f ray_direction = R_wc * d;
            Eigen::Vector3f ray_origin = pos;

            // 使用Octree查找射线方向上最近的点
            std::vector<int> pointIdxVec;
            if (octree->getIntersectedVoxelIndices(ray_origin, ray_direction, pointIdxVec, 1)) {
                pcl::PointXYZ closest_point = cloud->points[pointIdxVec[0]];
                Eigen::Vector3f point_in_world = closest_point.getVector3fMap();
                Eigen::Vector3f closest_point_camera = R_cw * (point_in_world - pos);
                // 计算距离并进行归一化处理
                float distance = closest_point_camera(0);
                if (distance < 0) distance = 0;
                if (distance > max_depth_dist) distance = max_depth_dist;
                if (normalize_depth) distance = distance / max_depth_dist;
                depth_image.at<float>(v, u) = distance;
            }
        }
    }
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    // std::cout << "生成图像耗时: " << elapsed.count() << " 秒" << std::endl; // 输出图像耗时

    for (int v = 0; v < image_height; ++v) {
        for (int u = 0; u < image_width; ++u) {
            if (depth_image.at<float>(v, u) == std::numeric_limits<float>::max())
                depth_image.at<float>(v, u) = max_depth_dist;
        }
    }
    return depth_image;
}

/**
* @brief 仿真激光雷达扫描获得局部点云。
*        发布话题： "/Simulidar_points"
*/
pcl::PointCloud<pcl::PointXYZ> SensorSimulator::renderLidarPointcloud()
{
    Eigen::Matrix3f R_wc = quat.toRotationMatrix();
    Eigen::Matrix3f R_cw = R_wc.inverse();

    // 储存仿真激光雷达扫描到的点云
    pcl::PointCloud<pcl::PointXYZ> lidar_points;
    
    // 垂直角度分辨率
    float vertical_resolution = (vertical_angle_end - vertical_angle_start) / (vertical_lines - 1);

    // 储存每个扫描线的点云
    std::vector<pcl::PointCloud<pcl::PointXYZ>> line_clouds(vertical_lines);
    auto start = std::chrono::high_resolution_clock::now();
#pragma omp parallel for
    // 基本原理：从上往下扫，每个扫描线再从左往右扫，记录下每个扫到的点云
    for(int v = 0; v < vertical_lines; ++v)
    {
        // 计算当前扫描的垂直角度(从上往下的角度)
        float vertical_angle = vertical_angle_start + v * vertical_resolution;
        float sin_vert = std::sin(vertical_angle * M_PI / 180.0f);
        float cos_vert = std::cos(vertical_angle * M_PI / 180.0f);
        for(int h = 0; h < horizontal_num; ++h)
        {
            // 计算当前扫描的水平角度(从左往右的角度)
            float horizontal_angle = h * horizontal_resolution;
            float sin_horz = std::sin(horizontal_angle * M_PI / 180.0f);
            float cos_horz = std::cos(horizontal_angle * M_PI / 180.0f);
            
            Eigen::Vector3f ray_direction(cos_vert * cos_horz, cos_vert * sin_horz, sin_vert);
            ray_direction = R_wc * ray_direction;
            Eigen::Vector3f ray_origin = pos;

            std::vector<int> pointIdxVec;
            if (octree->getIntersectedVoxelIndices(ray_origin, ray_direction, pointIdxVec, 1)) {
                pcl::PointXYZ point = cloud->points[pointIdxVec[0]];
                Eigen::Vector3f point_in_world = point.getVector3fMap();
                Eigen::Vector3f point_in_body = R_cw * (point_in_world - pos);
                if (max_lidar_dist > point_in_body.norm())
                    line_clouds[v].points.push_back(pcl::PointXYZ(point_in_body.x(), point_in_body.y(), point_in_body.z()));
            }
        }
    }
    auto end = std::chrono::high_resolution_clock::now();
    std::chrono::duration<double> elapsed = end - start;
    // std::cout << "生成雷达耗时: " << elapsed.count() << " 秒" << std::endl;

    // 汇总所有行的点云数据
    for (int i = 0; i < vertical_lines; ++i) {
        lidar_points += line_clouds[i];
    }
    lidar_points.width = lidar_points.points.size();
    lidar_points.height = 1;
    lidar_points.is_dense = true;
    return lidar_points;
}

void SensorSimulator::timerDepthCallback(const ros::TimerEvent& event)
{
    if (!odom_init || !render_depth)
    {   
        // std::cout << "DepthCB Wrong..." << std::endl;
        return;
    }
        
    cv::Mat depth_iamge = renderDepthImage();
    sensor_msgs::Image ros_image;
    cv_bridge::CvImage cv_image;
    cv_image.header.stamp = ros::Time::now();
    cv_image.encoding = sensor_msgs::image_encodings::TYPE_32FC1;
    cv_image.image = depth_iamge;
    cv_image.toImageMsg(ros_image);
    image_pub_.publish(ros_image);
}

void SensorSimulator::timerLidarCallback(const ros::TimerEvent& event)
{
    if (!odom_init || !render_lidar)
    {   
        std::cout << "LidarCB Wrong..." << std::endl;
        return;
    }
    // std::cout << "Im here..." << std::endl;    
    pcl::PointCloud<pcl::PointXYZ> lidar_points = renderLidarPointcloud();

    if (lidar_points.empty()) {
        ROS_WARN_THROTTLE(5.0, "cloud is empty, can't pub");
        return;
    }
    // 检查是否有订阅者
    if (point_cloud_pub_.getNumSubscribers() == 0) {
        ROS_WARN_THROTTLE(5.0, "no sub to Sim_lidar, pls use rviz to sub");
        return;
    }
    
    // 点云数据转换为ROS消息
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(lidar_points, msg);
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "odom";

    point_cloud_pub_.publish(msg);
}

void SensorSimulator::odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    // std::cout << "odom get data ..." << std::endl;
    quat.x() = msg->pose.pose.orientation.x;
    quat.y() = msg->pose.pose.orientation.y;
    quat.z() = msg->pose.pose.orientation.z;
    quat.w() = msg->pose.pose.orientation.w;

    pos.x() = msg->pose.pose.position.x;
    pos.y() = msg->pose.pose.position.y;
    pos.z() = msg->pose.pose.position.z;

    odom_init = true;
}