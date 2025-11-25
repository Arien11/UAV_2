#include <ros/ros.h>
#include <plan_env/grid_map.h>
#include <simulator/pointcloud_pub.h>


int main(int argc, char** argv)
{
    ros::init(argc, argv, "test_1");
    // ROS_INFO("successful load 2222 data points");
    ros::NodeHandle nh;

    PointCloudPublisher publisher;
    GridMap::Ptr grid_map = std::make_shared<GridMap>();
    grid_map->initMap(nh);


    publisher.run();
    ros::spin();
    return 0;
}
