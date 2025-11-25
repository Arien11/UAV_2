#include <ros/ros.h>
#include <plan_env/grid_map.h>
#include <simulator/pointcloud_pub.h>
#include <plan_search/a_star.h>



ros::Subscriber goal_sub;
ros::Subscriber Odom_sub;

ros::Publisher path_pub_;



int main(int argc, char** argv)
{
    ros::init(argc, argv, "test_a_star_node");
    // ROS_INFO("successful load 2222 data points");
    ros::NodeHandle nh("~");
    plan_search::Astar::Ptr astar_;
    PointCloudPublisher publisher;
    publisher.run();
    
    GridMap::Ptr grid_map = std::make_shared<GridMap>();
    grid_map->initMap(nh);

    // astar_ = std::make_shared<plan_search::Astar>();
    // astar_->setParam(nh);
    // cout << "Astar parameters set" << endl;
    // astar_->setGridMap(grid_map);
    // cout << "Grid map set" << endl;
    // astar_->init(); 
    // cout << "Astar initialized" << endl;
    Eigen::Vector3d start_pt(0,0,0);
    Eigen::Vector3d end_pt(10,10,1);


    ros::spin();
    return 0;
}
