#include <ros/ros.h>
#include "sensor_simulator.h"
#include "pointcloud_pub.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "sensor_simulator");
    ros::NodeHandle nh;

    PointCloudPublisher publisher;
    publisher.run();

    SensorSimulator sensor_simulator_(nh);
    ros::spin();
    return 0;
}
