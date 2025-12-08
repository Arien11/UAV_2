#include <ros/ros.h>
#include "sensor_simulator.h"
#include "pointcloud_pub.h"
#include <grid_map.h>

GridMap::Ptr grid_map;
int main(int argc, char **argv)
{
    ros::init(argc, argv, "sensor_simulator");
    ros::NodeHandle nh;

    PointCloudPublisher publisher;
    publisher.run();
    
    grid_map = std::make_shared<GridMap>();
    grid_map->initMap(nh);

    // SensorSimulator sensor_simulator_(nh);
    ros::spin();
    return 0;
}
