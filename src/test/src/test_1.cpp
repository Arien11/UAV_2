#include <ros/ros.h>
#include <plan_env/grid_map.h>
#include <simulator/pointcloud_pub.h>


int main(int argc, char** argv)
{
    ros::init(argc, argv, "test_1");
    // ROS_INFO("successful load 2222 data points");
    ros::NodeHandle nh;
    
    PointCloudPublisher publisher;

    publisher.run();
    ros::spin();
    return 0;
}
