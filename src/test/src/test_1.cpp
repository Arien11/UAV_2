#include <ros/ros.h>
#include <simulator/grid_map.h>
#include <simulator/pointcloud_pub.h>
#include <simulator/sensor_simulator.h>
#include <plan_search/a_star.h>
#include <plan_search/kino_astar.h>
#include <iostream>
#include <quadrotor_msgs/PositionCommand.h>
#include <so3_control/SO3Control.h>

ros::Subscriber Astar_goal_sub;
ros::Subscriber kinoAstar_goal_sub;
ros::Subscriber odom_sub;
ros::Publisher cmd_pub;
ros::Publisher path_pub_;
GridMap::Ptr grid_map;
plan_search::Astar::Ptr astar_;
plan_search::KinoAstar::Ptr kino_astar_;
std::vector<Eigen::Vector3d> path;

typedef struct _QuadState
{
    Eigen::Vector3d pos;
    Eigen::Vector3d vel;
    Eigen::Quaterniond q;
}QuadState;

static QuadState quad_state;


void OdomCallback(const nav_msgs::Odometry::ConstPtr& odom)
{
    // ROS_INFO("OdomCallback ongoing!");
    quad_state.pos = Eigen::Vector3d(odom->pose.pose.position.x, odom->pose.pose.position.y, odom->pose.pose.position.z);
    quad_state.vel = Eigen::Vector3d(odom->twist.twist.linear.x, odom->twist.twist.linear.y, odom->twist.twist.linear.z);
    // std::cout << "Start point: " << quad_state.pos.transpose() << std::endl;
    quad_state.q = Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x, odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
}

void AstarGoalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    Eigen::Vector3d start_pt(quad_state.pos);
    
    Eigen::Vector3d end_pt(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    std::cout << "Start point: " << start_pt.transpose() << std::endl;
    std::cout << "End point: " << end_pt.transpose() << std::endl;
    std::vector<Eigen::Vector3d> path;
    int success = astar_->search(start_pt, end_pt, path);

    if(success)
    {
        // ---- 可视化路径 ---- //
        visualization_msgs::Marker path_marker;
        path_marker.header.frame_id = "world";
        path_marker.header.stamp = ros::Time::now();

        path_marker.ns = "astar/path";
        path_marker.id = 0;

        path_marker.type = visualization_msgs::Marker::LINE_STRIP;
        path_marker.action = visualization_msgs::Marker::ADD;

        path_marker.pose.orientation.w = 1.0;

        path_marker.scale.x = 0.1;
        path_marker.scale.y = 0.1;
        path_marker.scale.z = 0.1;

        path_marker.color.a = 1.0;
        path_marker.color.r = 1.0;
        path_marker.color.g = 0.0;
        path_marker.color.b = 0.0;
        quadrotor_msgs::PositionCommand cmd;
        for (int i = 0; i < path.size(); i++)
        {
            geometry_msgs::Point pt;
            pt.x = path[i][0];
            pt.y = path[i][1];
            pt.z = path[i][2];
            path_marker.points.push_back(pt);
        }

        path_pub_.publish(path_marker);

        // ---- 发送控制指令 ---- //
        for (int i = 0; i < path.size(); i++)
        {
            cmd.position.x = path[i][0];
            cmd.position.y = path[i][1];
            cmd.position.z = path[i][2];

            // 发送控制指令
            cmd_pub.publish(cmd);
            
            // 控制延时保证控制周期
            ros::Duration(0.01).sleep();
            ros::spinOnce();
        }
    }
    else
    {
        std::cout << "Path not found!" << std::endl;
    }
    path.clear();
    astar_->reset();
}

void KinoAstarGoalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    Eigen::Vector3d start_pt(quad_state.pos);
    Eigen::Vector3d start_vel(quad_state.vel);
    Eigen::Vector3d end_pt(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
    Eigen::Vector3d end_vel(0, 0, 0); 
    std::cout << "Start point: " << start_pt.transpose() << std::endl;
    std::cout << "Start vel: " << start_vel.transpose() << std::endl;
    std::cout << "End point: " << end_pt.transpose() << std::endl;
    std::cout << "End vel: " << end_vel.transpose() << std::endl;

      
    std::vector<Eigen::Vector3d> path;
    int success = kino_astar_->search(start_pt, start_vel, end_pt, end_vel, path);
    if(success)
    {
        // ---- 可视化路径 ---- //
        visualization_msgs::Marker path_marker;
        path_marker.header.frame_id = "world";
        path_marker.header.stamp = ros::Time::now();

        path_marker.ns = "astar/path";
        path_marker.id = 0;

        path_marker.type = visualization_msgs::Marker::LINE_STRIP;
        path_marker.action = visualization_msgs::Marker::ADD;

        path_marker.pose.orientation.w = 1.0;

        path_marker.scale.x = 0.1;
        path_marker.scale.y = 0.1;
        path_marker.scale.z = 0.1;

        path_marker.color.a = 1.0;
        path_marker.color.r = 1.0;
        path_marker.color.g = 0.0;
        path_marker.color.b = 0.0;
        quadrotor_msgs::PositionCommand cmd;
        for (int i = 0; i < path.size(); i++)
        {
            geometry_msgs::Point pt;
            pt.x = path[i][0];
            pt.y = path[i][1];
            pt.z = path[i][2];
            path_marker.points.push_back(pt);
        }

        path_pub_.publish(path_marker);

        // ---- 发送控制指令 ---- //
        for (int i = 0; i < path.size(); i++)
        {
            cmd.position.x = path[i][0];
            cmd.position.y = path[i][1];
            cmd.position.z = path[i][2];

            // 发送控制指令
            cmd_pub.publish(cmd);
            
            // 控制延时保证控制周期
            ros::Duration(0.01).sleep();
            ros::spinOnce();
        }
    }
    else
    {
        std::cout << "Path not found!" << std::endl;
    }
    path.clear();
    kino_astar_->reset();
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "test_a_star_node");

    ros::NodeHandle nh("~");
    odom_sub = nh.subscribe<nav_msgs::Odometry>("/odom", 10, &OdomCallback);
    // Astar_goal_sub = nh.subscribe<geometry_msgs::PoseStamped>("/goal", 10, &AstarGoalCallback);
    kinoAstar_goal_sub = nh.subscribe<geometry_msgs::PoseStamped>("/goal", 10, &KinoAstarGoalCallback);
    cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("/position_cmd", 10);
    path_pub_ = nh.advertise<visualization_msgs::Marker>("path", 10);

    // 点云数据获取 ====================================
    PointCloudPublisher publisher;
    publisher.run();
    // 等待点云数据加载完成
    while (ros::ok() && !publisher.isLoaded()) {
        ros::Duration(0.1).sleep();
        ros::spinOnce();
    }

    // 栅格地图获取 ====================================
    auto cloud_ptr = publisher.getCloud();
    grid_map = std::make_shared<GridMap>(cloud_ptr);

    // 仿真传感器数据获取 ====================================
    SensorSimulator sensor_simulator_(cloud_ptr);

    // Astar算法执行 ====================================
    // std::cout << "\033[42m" << "---- Astar Init ----"  << "\033[0m" << std::endl;
    // astar_ = std::make_shared<plan_search::Astar>();
    // astar_->setParam(nh);
    // cout << "Astar parameters set ..." << endl;
    // astar_->setGridMap(grid_map);
    // cout << "Grid map set ... " << endl;
    // astar_->init(); 
    // cout << "Astar initialized completed ..." << endl;
    // std::cout << "\033[42m" << "---- Astar Init completed ----"  << "\033[0m" << "\n" << std::endl;
    
    // kino Astar算法执行 ====================================
    std::cout << "\033[42m" << "---- kino Astar Init ----"  << "\033[0m" << std::endl;
    kino_astar_ = std::make_shared<plan_search::KinoAstar>();
    kino_astar_->setParam(nh);
    cout << "kino Astar parameters set ..." << endl;
    kino_astar_->setGridMap(grid_map);
    cout << "Grid map set ... " << endl;
    kino_astar_->init(); 
    cout << "kinoAstar initialized completed ..." << endl;
    std::cout << "\033[42m" << "---- kino Astar Init completed ----"  << "\033[0m" << "\n" << std::endl;
    ros::spin();

    return 0;
}
