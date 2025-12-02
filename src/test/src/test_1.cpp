#include <ros/ros.h>
#include <plan_env/grid_map.h>
#include <simulator/pointcloud_pub.h>
#include <plan_search/a_star.h>
#include <iostream>


ros::Subscriber goal_sub;
ros::Subscriber Odom_sub;

ros::Publisher path_pub_;
GridMap::Ptr grid_map;
plan_search::Astar::Ptr astar_;
std::vector<Eigen::Vector3d> path;
void checkMapInitCallback(const ros::TimerEvent& event)
{
    if(grid_map->MapData_Init_flag)
    {
        
    }
    else
    {
        std::cout << "等待地图初始化... " << std::endl;
    }
}


void GoalCallback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    // std::cout << std::endl;
    if(grid_map->MapData_Init_flag)
    {
        Eigen::Vector3d start_pt(40, 0, 1.3);
        Eigen::Vector3d end_pt(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
        std::cout << "Start point: " << start_pt.transpose() << std::endl;
        std::cout << "End point: " << end_pt.transpose() << std::endl;
        std::vector<Eigen::Vector3d> path;
        int success = astar_->search(start_pt, end_pt, path);

        if(success)
        {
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

            for (int i = 0; i < path.size(); i++)
            {
                geometry_msgs::Point pt;
                pt.x = path[i][0];
                pt.y = path[i][1];
                pt.z = path[i][2];
                path_marker.points.push_back(pt);
            }

            path_pub_.publish(path_marker);
        }
        else
        {
            std::cout << "Path not found!" << std::endl;
        }
        path.clear();
        astar_->reset();
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "test_a_star_node");

    ros::NodeHandle nh("~");
    
    goal_sub = nh.subscribe<geometry_msgs::PoseStamped>("/goal", 10, &GoalCallback);
    path_pub_ = nh.advertise<visualization_msgs::Marker>("path", 10);


    PointCloudPublisher publisher;
    publisher.run();
    
    grid_map = std::make_shared<GridMap>();
    grid_map->initMap(nh);

    astar_ = std::make_shared<plan_search::Astar>();
    astar_->setParam(nh);
    cout << "Astar parameters set" << endl;
    astar_->setGridMap(grid_map);
    cout << "Grid map set" << endl;
    astar_->init(); 
    cout << "Astar initialized" << endl;

    // 创建定时器，每0.5秒检查一次地图初始化状态
    ros::Timer timer = nh.createTimer(ros::Duration(0.5), checkMapInitCallback);
    
    ros::spin();
    return 0;
}
