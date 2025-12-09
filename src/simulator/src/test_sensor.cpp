#include <ros/ros.h>
#include "sensor_simulator.h"
#include "pointcloud_pub.h"
#include <grid_map.h>

std::shared_ptr<GridMap> grid_map;
int main(int argc, char **argv)
{
    ros::init(argc, argv, "sensor_simulator");
    ros::NodeHandle nh;

    PointCloudPublisher publisher;
    publisher.run();
    // 等待全局点云数据加载完成
    while (ros::ok() && !publisher.isLoaded()) {
        ros::Duration(0.1).sleep();
        ros::spinOnce();
    }
    auto cloud_ptr = publisher.getCloud();
    SensorSimulator sensor_simulator_(cloud_ptr);

    GridMap grid_map(cloud_ptr);


    
    ros::spin();
    return 0;
}
