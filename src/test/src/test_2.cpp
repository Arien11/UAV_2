
#include <ros/ros.h>
#include <ros/package.h>

#include <nav_msgs/Odometry.h>


int main(int argc, char **argv)
{
    ros::init(argc, argv, "test_2");
    ros::NodeHandle nh;

    ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("odom", 1);
    
}