#include "simulator/sensor_simulator.h"


// 得先能获取到图像才能转深度图啊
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


void SensorSimulator::timerDepthCallback(const ros::TimerEvent& event)
{
    if (!odom_init)
    {   
        // std::cout << "odom init wrong..." << std::endl;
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

void SensorSimulator::odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    quat.x() = msg->pose.pose.orientation.x;
    quat.y() = msg->pose.pose.orientation.y;
    quat.z() = msg->pose.pose.orientation.z;
    quat.w() = msg->pose.pose.orientation.w;

    pos.x() = msg->pose.pose.position.x;
    pos.y() = msg->pose.pose.position.y;
    pos.z() = msg->pose.pose.position.z;

    odom_init = true;
}