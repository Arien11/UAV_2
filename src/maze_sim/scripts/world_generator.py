'''
    worldGenerator class for random (dynamic) world generation
    The generator will generate a gazebo world file which can be included in the start.launch
'''
import numpy as np
import os
import time

class worldGenerator:
    def __init__(self, cfg):
        self.cfg = cfg
        self.obstacle_dist = 2.0
        self.curr_obstacle_dist = self.obstacle_dist
        np.random.seed(self.cfg["random_seed"])

    def write_world_file(self):
        # ============= Load Surroundings Settings ============= # 
        static_models, points = self.load_static_obstacles()
        dynamic_models = self.load_dyanmic_obtacles()
        # other setting, like wind simulation
        world_models = self.create_world_file(static_models+dynamic_models)
        curr_path = os.path.dirname(os.path.abspath(__file__))  # /home/arie/NavRL_ws/src/ros1/uav_simulator/scripts
        parent_path = os.path.dirname(curr_path)                # /home/arie/NavRL_ws/src/ros1/uav_simulator

        # ============= Generate World ============= # 
        os.makedirs(os.path.join(parent_path, "worlds/generated_env"), exist_ok=True)    # /home/arie/NavRL_ws/src/ros1/uav_simulator/worlds/generated_env
        # print(self.cfg["static_objects"]["cylinder"]['num'])
        static_num, dynamic_num = [self.cfg[obj_type]["cylinder"]["num"] for obj_type in ["static_objects", "dynamic_objects"]]
        world_ObsNum = "dyn" +  str(dynamic_num) + "_" + "sta" + str(static_num) 
        with open(os.path.join(parent_path, "worlds/generated_env/env_" +  world_ObsNum + ".world"), "w") as f:
            f.write(world_models)

        # ============= Generate pcd(points cloud) ============= # 
        # if (self.cfg["map"]["generate_map"]):
        #     if (self.cfg["map"]["save_directory"] == "default"):        # 默认生成的路径
        #         self.create_pcd(points, os.path.join(parent_path, "worlds/generated_env/env_" +  world_ObsNum + ".pcd"))
        #     else:
        #         self.create_pcd(points, self.cfg["map"]["save_directory"])

    def create_pcd(self, points, filename):
        header = (
            "# .PCD v0.7 - Point Cloud Data file format\n"
            "VERSION 0.7\n"
            "FIELDS x y z\n"
            "SIZE 4 4 4\n"
            "TYPE F F F\n"
            "COUNT 1 1 1\n"
            f"WIDTH {len(points)}\n"
            "HEIGHT 1\n"
            "VIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {len(points)}\n"
            "DATA ascii\n"
        )

        with open(filename, 'w') as file:
            file.write(header)
            for point in points:
                file.write(f"{point[0]} {point[1]} {point[2]}\n")        

    def check_pos_validity(self, prev_pos_list, curr_pos):
        for prev_pos in prev_pos_list:
            if (np.linalg.norm(curr_pos - prev_pos) <= self.curr_obstacle_dist):
                return False
        return True

    def load_static_obstacles(self):
        static_obstacles = self.cfg["static_objects"]
        
        static_models = []
        prev_pos_list = [] # 2d
        points = [] # a list of points
        
        for obstacle_type in static_obstacles:
            obstacle_info = static_obstacles[obstacle_type]
            num_obstacles = obstacle_info["num"]
            range_x = obstacle_info["range_x"]
            range_y = obstacle_info["range_y"]
        #      新增：处理站立式十字（按配置参数生成）
        # if obstacle_type == "cross":
        #     range_x = obstacle_info["range_x"]
        #     range_y = obstacle_info["range_y"]
        #     range_z = obstacle_info["range_z"][0]  # 底部z轴固定贴地
        #     width_x_range = obstacle_info["width_x"]
        #     width_y_range = obstacle_info["width_y"]
        #     height_range = obstacle_info["height"]
        #     color = obstacle_info.get("color", [1.0, 1.0, 1.0])

        #     i = 0
        #     while i < num:
        #         # 随机生成配置参数
        #         ox = np.random.uniform(range_x[0], range_x[1])
        #         oy = np.random.uniform(range_y[0], range_y[1])
        #         oz = range_z  # 底部贴地
        #         width_x = np.random.uniform(width_x_range[0], width_x_range[1])
        #         width_y = np.random.uniform(width_y_range[0], width_y_range[1])
        #         height = np.random.uniform(height_range[0], height_range[1])
        #         center_z = height / 2  # 十字中心z轴位置

        #         # 位置有效性检查（避免与其他障碍物重叠）
        #         curr_pos = np.array([ox, oy])
        #         if self.cfg["even_distribution"] and not self.check_pos_validity(prev_pos_list, curr_pos):
        #             continue

        #         # 生成十字SDF片段（参数化替换）
        #         cross_sdf = f"""
        #         <model name='generated_cross_{i}'>
        #           <pose>{ox} {oy} {oz} 0 0 0</pose>
        #           <link name='horizontal_beam'>
        #             <visual>
        #               <geometry><box><size>{width_x} {width_y} {width_y}</size></box></geometry>
        #               <material><diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse></material>
        #               <pose>0 0 {center_z} 0 0 0</pose>
        #             </visual>
        #             <collision>
        #               <geometry><box><size>{width_x} {width_y} {width_y}</size></box></geometry>
        #               <pose>0 0 {center_z} 0 0 0</pose>
        #             </collision>
        #             <static>true</static>
        #           </link>
        #           <link name='vertical_beam'>
        #             <visual>
        #               <geometry><box><size>{width_y} {width_y} {height}</size></box></geometry>
        #               <material><diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse></material>
        #               <pose>0 0 {center_z} 0 0 0</pose>
        #             </visual>
        #             <collision>
        #               <geometry><box><size>{width_y} {width_y} {height}</size></box></geometry>
        #               <pose>0 0 {center_z} 0 0 0</pose>
        #             </collision>
        #             <static>true</static>
        #           </link>
        #           <joint name='cross_joint' type='fixed'>
        #             <parent>horizontal_beam</parent>
        #             <child>vertical_beam</child>
        #           </joint>
        #         </model>
        #         """
        #         static_models.append(cross_sdf)

        #         # 采样十字点云（用于PCD地图）
        #         # 水平横梁点云
        #         h_x = [ox - width_x/2, ox + width_x/2]
        #         h_y = [oy - width_y/2, oy + width_y/2]
        #         h_z = [oz, oz + width_y]
        #         for px in np.arange(h_x[0], h_x[1], 0.1):
        #             for py in np.arange(h_y[0], h_y[1], 0.1):
        #                 for pz in np.arange(h_z[0], h_z[1], 0.1):
        #                     points.append([px, py, pz])
        #         # 垂直立柱点云
        #         v_x = [ox - width_y/2, ox + width_y/2]
        #         v_y = [oy - width_y/2, oy + width_y/2]
        #         v_z = [oz, oz + height]
        #         for px in np.arange(v_x[0], v_x[1], 0.1):
        #             for py in np.arange(v_y[0], v_y[1], 0.1):
        #                 for pz in np.arange(v_z[0], v_z[1], 0.1):
        #                     points.append([px, py, pz])

        #         prev_pos_list.append(curr_pos)
        #         i += 1

            if obstacle_type == "block":
                range_z = obstacle_info["range_z"][0]

            i = 0
            start_time = time.time()
            while i < num_obstacles:
                # 随机生成参数
                ox = np.random.uniform(range_x[0], range_x[1])
                oy = np.random.uniform(range_y[0], range_y[1])
                oz = np.random.uniform(low=range_z[0], high=range_z[1])
                # center_z = height / 2  # 立柱中心z轴位置

                # 位置有效性检查
                # curr_pos = np.array([ox, oy])
                # if self.cfg["even_distribution"] and not self.check_pos_validity(prev_pos_list, curr_pos):
                #     continue

                # 生成Block SDF片段
                door_frame_sdf = f"""
                      <model name="box">
                        
                        <!-- 整体移动部分 -->
                        <pose>{ox} {oy} {oz} 0 0 1.5708</pose>
                        <static>true</static>

                        <!-- 1. 右侧垂直边-->
                        <link name="right_vertical_edge">
                          <pose>0.9 0 0 0 0 0</pose> <!-- X轴 (2.0m-0.2m)/2 = 0.9m -->
                          <visual name="right_visual">
                            <geometry>
                              <box>
                                <size>0.2 0.2 1.5</size> <!-- 宽0.2m、厚0.2m、高1.5m -->
                              </box>
                            </geometry>
                            <material>Gazebo/Blue</material>
                          </visual>
                          <collision name="right_collision">
                            <geometry>
                              <box>
                                <size>0.2 0.2 1.5</size>
                              </box>
                            </geometry>
                          </collision>
                        </link>

                        <!-- 2. 左侧垂直边 -->
                        <link name="left_vertical_edge">
                          <pose>-0.9 0 0 0 0 0</pose> <!-- X轴 -(2.0m-0.2m)/2 = -0.9m -->
                          <visual name="left_visual">
                            <geometry>
                              <box>
                                <size>0.2 0.2 1.5</size> <!-- 与右侧垂直边尺寸一致 -->
                              </box>
                            </geometry>
                            <material>Gazebo/Blue</material>
                          </visual>
                          <collision name="left_collision">
                            <geometry>
                              <box>
                                <size>0.2 0.2 1.5</size>
                              </box>
                            </geometry>
                          </collision>
                        </link>

                        <!-- 3. 上侧水平边 -->
                        <link name="top_horizontal_edge">
                          <pose>0 0 0.65 0 0 0</pose> <!-- Z轴：(1.5m-0.2m)/2 = 0.65m -->
                          <visual name="top_visual">
                            <geometry>
                              <box>
                                <size>1.6 0.2 0.2</size> <!-- 长=2.0m-2×0.2m=1.6m、宽0.2m、厚0.2m -->
                              </box>
                            </geometry>
                            <material>Gazebo/Blue</material>
                          </visual>
                          <collision name="top_collision">
                            <geometry>
                              <box>
                                <size>1.6 0.2 0.2</size>
                              </box>
                            </geometry>
                          </collision>
                        </link>

                        <!-- 4. 下侧水平边 -->
                        <link name="bottom_horizontal_edge">
                          <pose>0 0 -0.65 0 0 0</pose> <!-- Z轴 -(1.5m-0.2m)/2 = -0.65m -->
                          <visual name="bottom_visual">
                            <geometry>
                              <box>
                                <size>1.6 0.2 0.2</size> <!-- 与上侧水平边尺寸一致 -->
                              </box>
                            </geometry>
                            <material>Gazebo/Blue</material>
                          </visual>
                          <collision name="bottom_collision">
                            <geometry>
                              <box>
                                <size>1.6 0.2 0.2</size>
                              </box>
                            </geometry>
                          </collision>
                        </link>

                        <!-- 固定关节：四条边精准拼接成闭合框（无重叠） -->
                        <joint name="right-top_joint" type="fixed">
                          <parent>right_vertical_edge</parent>
                          <child>top_horizontal_edge</child>
                          <origin xyz="-0.8 0 0.65 0 0 0"/>
                        </joint>
                        <joint name="left-top_joint" type="fixed">
                          <parent>left_vertical_edge</parent>
                          <child>top_horizontal_edge</child>
                          <origin xyz="0.8 0 0.65 0 0 0"/>
                        </joint>
                        <joint name="right-bottom_joint" type="fixed">
                          <parent>right_vertical_edge</parent>
                          <child>bottom_horizontal_edge</child>
                          <origin xyz="-0.8 0 -0.65 0 0 0"/>
                        </joint>
                        <joint name="left-bottom_joint" type="fixed">
                          <parent>left_vertical_edge</parent>
                          <child>bottom_horizontal_edge</child>
                          <origin xyz="0.8 0 -0.65 0 0 0"/>
                        </joint>
                      </model>
                """
                static_models.append(door_frame_sdf)

                # 采样门框点云（左立柱+右立柱+横梁）
                # 左立柱点云
                lx = [ox - width_x/2 - width_y/2, ox - width_x/2 + width_y/2]
                ly = [oy - width_y/2, oy + width_y/2]
                lz = [oz, oz + height]
                for px in np.arange(lx[0], lx[1], 0.1):
                    for py in np.arange(ly[0], ly[1], 0.1):
                        for pz in np.arange(lz[0], lz[1], 0.1):
                            points.append([px, py, pz])
                # 右立柱点云（类似左立柱）
                rx = [ox + width_x/2 - width_y/2, ox + width_x/2 + width_y/2]
                # ... 省略右立柱和横梁点云采样 ...

                prev_pos_list.append(curr_pos)
                i += 1

# 新增：处理穿环（ring）
# if obstacle_type == "ring":
#     range_x = obstacle_info["range_x"]
#     range_y = obstacle_info["range_y"]
#     range_z = obstacle_info["range_z"]
#     outer_radius_range = obstacle_info["outer_radius"]
#     inner_radius_range = obstacle_info["inner_radius"]
#     thickness_range = obstacle_info["thickness"]
#     color = obstacle_info.get("color", [0.0, 0.8, 0.8])

#     i = 0
#     while i < num:
#         # 随机生成参数
#         ox = np.random.uniform(range_x[0], range_x[1])
#         oy = np.random.uniform(range_y[0], range_y[1])
#         oz = np.random.uniform(range_z[0], range_z[1])
#         outer_radius = np.random.uniform(outer_radius_range[0], outer_radius_range[1])
#         inner_radius = np.random.uniform(inner_radius_range[0], inner_radius_range[1])
#         thickness = np.random.uniform(thickness_range[0], thickness_range[1])
#         # 确保内环半径小于外环
#         if inner_radius >= outer_radius:
#             inner_radius = outer_radius * 0.5

#         # 位置有效性检查
#         curr_pos = np.array([ox, oy])
#         if self.cfg["even_distribution"] and not self.check_pos_validity(prev_pos_list, curr_pos):
#             continue

#         # 生成穿环SDF片段
#         ring_sdf = f"""
#         <model name='generated_ring_{i}'>
#           <pose>{ox} {oy} {oz} 0 0 0</pose>
#           <link name='ring_body'>
#             <!-- 外环视觉体 -->
#             <visual name='outer_ring'>
#               <geometry><cylinder><radius>{outer_radius}</radius><length>{thickness}</length></cylinder></geometry>
#               <material><diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse></material>
#               <pose>0 0 0 1.5708 0 0</pose>
#             </visual>
#             <!-- 内环视觉体（空心效果） -->
#             <visual name='inner_ring'>
#               <geometry><cylinder><radius>{inner_radius}</radius><length>{thickness+0.02}</length></cylinder></geometry>
#               <material><diffuse>0 0 0 0.8</diffuse></material>
#               <pose>0 0 0 1.5708 0 0</pose>
#             </visual>
#             <!-- 碰撞体 -->
#             <collision><geometry><cylinder><radius>{outer_radius}</radius><length>{thickness}</length></cylinder></geometry>
#             <pose>0 0 0 1.5708 0 0</pose></collision>
#             <static>true</static>
#           </link>
#         </model>
#         """
#         static_models.append(ring_sdf)

#         # 采样穿环点云（外环圆柱表面点）
#         theta = np.linspace(0, 2*np.pi, 50)  # 圆周采样角度
#         for t in theta:
#             px = ox + outer_radius * np.cos(t)
#             py = oy + outer_radius * np.sin(t)
#             for pz in np.linspace(oz - thickness/2, oz + thickness/2, 10):
#                 points.append([px, py, pz])

#         prev_pos_list.append(curr_pos)
#         i += 1




            if (obstacle_type == "box"):
                range_z = obstacle_info["range_z"]
                width_x_range = obstacle_info["width_x"]
                width_y_range = obstacle_info["width_y"]
            else:
                range_z = [0.0, 0.0]
                radius_range = obstacle_info["radius"]


            obstacle_height_range = obstacle_info["height"]        
            check_validity = self.cfg["even_distribution"]

            i = 0
            start_time = time.time()
            while i < num_obstacles:
                ox = np.random.uniform(low=range_x[0], high=range_x[1])
                oy = np.random.uniform(low=range_y[0], high=range_y[1])
                oz = np.random.uniform(low=range_z[0], high=range_z[1])
                height = np.random.uniform(low=obstacle_height_range[0], high=obstacle_height_range[1])
                
                if (check_validity):
                    curr_pos = np.array([ox, oy])
                    valid = self.check_pos_validity(prev_pos_list, curr_pos)
                    curr_time = time.time()
                    if (valid):
                        start_time = time.time()
                    else:
                        if ((curr_time - start_time > 0.1)):
                            self.curr_obstacle_dist *= 0.8
                            start_time = time.time()
                        continue

                if (obstacle_type == "box"):
                    ob_size = (np.random.uniform(low=width_x_range[0], high=width_x_range[1]), np.random.uniform(low=width_y_range[0], high=width_y_range[1]))
                    static_models.append(
                            f"""
                            <model name='box_{i}_{ob_size[0]:.1f}_{ob_size[1]:.1f}_{height:.1f}'>
                            <static>true</static>
                            <pose>{ox} {oy} {oz+height/2.} 0 0 0</pose> <!-- X, Y, Z, Roll, Pitch, Yaw -->
                            <link name='link'>
                                <visual name='visual'>
                                <geometry>
                                    <box>
                                        <size>{ob_size[0]:.1f} {ob_size[1]:.1f} {height:.1f}</size> <!-- Width, Depth, Height -->
                                    </box>
                                </geometry>
                                </visual>
                            </link>
                            </model> 
                            """
                    )
                else:
                    ob_size = (np.random.uniform(low=radius_range[0], high=radius_range[1]))
                    static_models.append(
                            f"""
                            <model name='cylinder_{i}_{2*ob_size:.1f}_{2*ob_size:.1f}_{height:.1f}'>
                            <static>true</static>
                            <pose>{ox} {oy} {oz+height/2.} 0 0 0</pose> <!-- X, Y, Z, Roll, Pitch, Yaw -->
                            <link name='link'>
                                <visual name='visual'>
                                <geometry>
                                    <cylinder>
                                        <radius>{ob_size}</radius>
                                        <length>{height}</length>
                                    </cylinder>
                                </geometry>
                                </visual>
                            </link>
                            </model> 
                            """
                    )
                prev_pos_list.append(curr_pos)
                i += 1

                # map generation
                if (obstacle_type == "box"):
                    start_x = ox - ob_size[0]/2.
                    start_y = oy - ob_size[1]/2.
                    start_z = oz
                    end_x = ox + ob_size[0]/2.
                    end_y = oy + ob_size[1]/2.
                    end_z = oz + height
                else:
                    start_x = ox - ob_size
                    start_y = oy - ob_size
                    start_z = oz
                    end_x = ox + ob_size
                    end_y = oy + ob_size
                    end_z = oz + height
                
                for px in np.arange(start_x, end_x+0.1, step=0.1):
                    for py in np.arange(start_y, end_y+0.1, step=0.1):
                        for pz in np.arange(start_z, end_z+0.1, step=0.1):
                            if (obstacle_type == "box"):
                                points.append([px, py, pz])
                            else:
                                dist = ((px - ox)**2 + (py - oy)**2)**0.5
                                if (dist < ob_size):
                                    points.append([px, py, pz])
        self.curr_obstacle_dist = self.obstacle_dist
        points = np.array(points)
        return static_models, points

    def load_dyanmic_obtacles(self):
        dynamic_obstacles = self.cfg["dynamic_objects"]
        
        dynamic_models = []
        prev_pos_list = [] # 2d
        for obstacle_type in dynamic_obstacles:
            obstacle_info = dynamic_obstacles[obstacle_type]
            num_obstacles = obstacle_info["num"]
            range_x = obstacle_info["range_x"]
            range_y = obstacle_info["range_y"]
            
            if (obstacle_type == "box"):
                range_z = obstacle_info["range_z"]
                width_x_range = obstacle_info["width_x"]
                width_y_range = obstacle_info["width_y"]
            else:
                range_z = [0.0, 0.0]
                radius_range = obstacle_info["radius"]


            obstacle_height_range = obstacle_info["height"]
            velocity_range = obstacle_info["velocity"]        
            check_validity = self.cfg["even_distribution"]

            i = 0
            start_time = time.time()
            while i < num_obstacles:
                ox = np.random.uniform(low=range_x[0], high=range_x[1])
                oy = np.random.uniform(low=range_y[0], high=range_y[1])
                oz = np.random.uniform(low=range_z[0], high=range_z[1])
                gx = np.random.uniform(low=range_x[0], high=range_x[1])
                gy = np.random.uniform(low=range_y[0], high=range_y[1])
                gz = np.random.uniform(low=range_z[0], high=range_z[1])                
                height = np.random.uniform(low=obstacle_height_range[0], high=obstacle_height_range[1])
                velocity = np.random.uniform(low=velocity_range[0], high=velocity_range[1])

                if (check_validity):
                    curr_pos = np.array([ox, oy])
                    valid = self.check_pos_validity(prev_pos_list, curr_pos)
                    curr_time = time.time()
                    if (valid):
                        start_time = time.time()
                    else:
                        if ((curr_time - start_time > 0.1)):
                            self.curr_obstacle_dist *= 0.8
                        continue

                if (obstacle_type == "box"):
                    ob_size = (np.random.uniform(low=width_x_range[0], high=width_x_range[1]), np.random.uniform(low=width_y_range[0], high=width_y_range[1]))
                    dynamic_models.append(
                            f"""
                            <model name='dynamic_box_{i}_{ob_size[0]:.1f}_{ob_size[1]:.1f}_{height:.1f}'>
                            <static>true</static>
                            <pose>{ox} {oy} {oz+height/2.} 0 0 0</pose> <!-- X, Y, Z, Roll, Pitch, Yaw -->
                            <link name='link'>
                                <visual name='visual'>
                                    <geometry>
                                        <box>
                                            <size>{ob_size[0]} {ob_size[1]} {height}</size> <!-- Width, Depth, Height -->
                                        </box>
                                    </geometry>
                                    <material>
                                        <ambient>1 0 0 1</ambient> <!-- Red color -->
                                        <diffuse>1 0 0 1</diffuse> <!-- Red color -->
                                        <specular>0.5 0.5 0.5 1</specular> <!-- Specular highlight -->
                                    </material>
                                </visual>
                            </link>
                            <plugin name="obstacle_motion" filename="libobstaclePathPlugin.so">
                                <orientation>false</orientation>
                                <loop>0</loop>
                                <velocity>{velocity}</velocity>
                                <path>
                                <waypoint>{ox} {oy} {oz+height/2.}</waypoint>
                                <waypoint>{gx} {gy} {gz+height/2.}</waypoint>
                                </path>
                            </plugin>
                            </model> 
                            """
                    )
                else:
                    ob_size = (np.random.uniform(low=radius_range[0], high=radius_range[1]))
                    dynamic_models.append(
                            f"""
                            <model name='dynamic_cylinder_{i}_{2*ob_size:.1f}_{2*ob_size:.1f}_{height:.1f}'>
                            <static>true</static>
                            <pose>{ox} {oy} {oz+height/2.} 0 0 0</pose> <!-- X, Y, Z, Roll, Pitch, Yaw -->
                            <link name='link'>
                                <visual name='visual'>
                                    <geometry>
                                        <cylinder>
                                            <radius>{ob_size}</radius>
                                            <length>{height}</length>
                                        </cylinder>
                                    </geometry>
                                    <material>
                                        <ambient>1 0 0 1</ambient> <!-- Red color -->
                                        <diffuse>1 0 0 1</diffuse> <!-- Red color -->
                                        <specular>0.5 0.5 0.5 1</specular> <!-- Specular highlight -->
                                    </material>
                                </visual>
                            </link>
                            <plugin name="obstacle_motion" filename="libobstaclePathPlugin.so">
                                <orientation>false</orientation>
                                <loop>0</loop>
                                <velocity>{velocity}</velocity>
                                <path>
                                <waypoint>{ox} {oy} {oz+height/2.}</waypoint>
                                <waypoint>{gx} {gy} {gz+height/2.}</waypoint>
                                </path>
                            </plugin>
                            </model> 
                            """
                    )
                prev_pos_list.append(curr_pos)
                i += 1
        self.curr_obstacle_dist = self.obstacle_dist
        return dynamic_models 
    
    def create_world_file(self, models):
        # print(models)
        # models = "\n".join(models)
        world_model = f"""
            <sdf version='1.7'>
            <world name='default'>
                <light name='sun' type='directional'>
                <cast_shadows>1</cast_shadows>
                <pose>0 0 10 0 -0 0</pose>
                <diffuse>0.8 0.8 0.8 1</diffuse>
                <specular>0.2 0.2 0.2 1</specular>
                <attenuation>
                    <range>1000</range>
                    <constant>0.9</constant>
                    <linear>0.01</linear>
                    <quadratic>0.001</quadratic>
                </attenuation>
                <direction>-0.5 0.1 -0.9</direction>
                <spot>
                    <inner_angle>0</inner_angle>
                    <outer_angle>0</outer_angle>
                    <falloff>0</falloff>
                </spot>
                </light>    
                <model name='ground_plane'>
                <static>1</static>
                <link name='link'>
                    <collision name='collision'>
                    <geometry>
                        <plane>
                        <normal>0 0 1</normal>
                        <size>100 100</size>
                        </plane>
                    </geometry>
                    <surface>
                        <contact>
                        <collide_bitmask>65535</collide_bitmask>
                        <ode/>
                        </contact>
                        <friction>
                        <ode>
                            <mu>100</mu>
                            <mu2>50</mu2>
                        </ode>
                        <torsional>
                            <ode/>
                        </torsional>
                        </friction>
                        <bounce/>
                    </surface>
                    <max_contacts>10</max_contacts>
                    </collision>
                    <visual name='visual'>
                    <cast_shadows>0</cast_shadows>
                    <geometry>
                        <plane>
                        <normal>0 0 1</normal>
                        <size>100 100</size>
                        </plane>
                    </geometry>
                    <material>
                        <script>
                        <uri>file://media/materials/scripts/gazebo.material</uri>
                        <name>Gazebo/Grey</name>
                        </script>
                    </material>
                    </visual>
                    <self_collide>0</self_collide>
                    <enable_wind>0</enable_wind>
                    <kinematic>0</kinematic>
                </link>
                </model>
                <gravity>0 0 -9.8</gravity>
                <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
                <atmosphere type='adiabatic'/>
                <physics type='ode'>
                <max_step_size>0.001</max_step_size>
                <real_time_factor>1</real_time_factor>
                <real_time_update_rate>1000</real_time_update_rate>
                </physics>
                <scene>
                <ambient>0.4 0.4 0.4 1</ambient>
                <background>0.7 0.7 0.7 1</background>
                <shadows>1</shadows>
                </scene>
                <wind/>
                <spherical_coordinates>
                <surface_model>EARTH_WGS84</surface_model>
                <latitude_deg>0</latitude_deg>
                <longitude_deg>0</longitude_deg>
                <elevation>0</elevation>
                <heading_deg>0</heading_deg>
                </spherical_coordinates>
                {''.join(models)}
            </world>
            </sdf>
            """
        return world_model