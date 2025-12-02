src/
├── CMakeLists.txt
├── control/
│   ├── odom_visualization/                     # 可视化odom话题
│   │   ├── CMakeLists.txt
│   │   ├── Makefile
│   │   ├── meshes/
│   │   ├── package.xml
│   │   └── src/
│   │       └── odom_visualization.cpp
│   │ 
│   ├── so3_control/                            # SO3控制器, 输出推力和姿态
│   │   ├── CMakeLists.txt
│   │   ├── config/
│   │   ├── include/
│   │   ├── launch/
│   │   ├── logger/
│   │   ├── mainpage.dox
│   │   ├── nodelet_plugin.xml
│   │   ├── package.xml
│   │   └── src/
│   │       ├── NetworkControl.cpp
│   │       ├── SO3Control.cpp
│   │       ├── control_example.cpp
│   │       ├── network_control_node.cpp
│   │       └── so3_control_nodelet.cpp        # SO3控制器节点
│   │ 
│   ├── so3_quadrotor_simulator/               # SO3四旋翼模拟器    
│   │   ├── CMakeLists.txt
│   │   ├── config/
│   │   ├── include/
│   │   ├── launch/
│   │   ├── package.xml
│   │   └── src/
│   │       ├── dynamics/                      # 四旋翼动力学模型
│   │       └── quadrotor_simulator_so3.cpp    # SO3四旋翼模拟器, 推力与姿态-> 力矩u -> 转速 -> 无人机动力学模型状态更新, 并发布无人机状态数据
│   │      
│   └── utils/                                 # 工具函数
│       ├── cmake_utils/
│       ├── mavros_msgs/
│       ├── pose_utils/
│       ├── quadrotor_msgs/
│       └── uav_utils/
│ 
├── plan_env/                                  # 仿真环境转换为地图
│   ├── CMakeLists.txt
│   ├── include/
│   │   └── plan_env/
│   │       └── grid_map.h
│   ├── package.xml
│   └── src/
│       └── grid_map.cpp
│ 
├── plan_search/                               # 前端搜索 + 后端优化
│   ├── include/
│   │   └── a_star.h
│   └── src/
│       └── a_star.cpp
│ 
├── simulator/                                 # 仿真环境搭建
│   ├── CMakeLists.txt
│   ├── Sim_modules/                           # 子模块(十字，穿心框等单个障碍物)
│   ├── include/
│   ├── launch/
│   ├── package.xml
│   ├── rviz/
│   │   └── simulator.rviz
│   ├── scripts/
│   │   ├── Obstacle_Class.py                  # 障碍物类
│   │   ├── Obstacle_Settings.yaml             # 世界生成相关参数设置
│   │   ├── generate_random_world.py           # 生成随机世界接口
│   │   └── world_generator.py                 # 生成随机世界过程
│   ├── src/
│   │   └── pointcloud_publisher.cpp           # 发布点云话题
│   ├── urdf/                                  # 无人机模型(用于gazebo可视化)
│   └── worlds                                 # 存储的仿真环境(包含.world文件和.pcd点云文件)
│ 
└── test/
    ├── CMakeLists.txt
    ├── include/
    │   └── test/
    ├── launch/
    │   ├── quadrotor_sim.launch
    │   └── test.launch
    ├── package.xml
    └── src/
        ├── test_1.cpp
        └── test_2.cpp