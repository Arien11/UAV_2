import numpy as np
import time
from abc import ABCMeta, abstractmethod

Pi = 3.14
# -------------------------- 工具函数（抽取重复逻辑）--------------------------
def sample_point_cloud(start_x, end_x, start_y, end_y, start_z, end_z, step=0.1, filter_func=None):
    """
    向量化采样：用numpy替代三重for循环，速度提升10~100倍
    :param step: 采样步长（默认0.1，可缩小到0.03仍不卡顿）
    :param filter_func: 过滤函数（输入xl, yl, zl，返回bool）
    :return: 局部点云 (N, 3)
    """
    # 1. 生成三维网格（向量化，无循环）
    # np.linspace比np.arange更稳定，避免因浮点数精度导致的范围溢出
    x = np.linspace(start_x, end_x, num=int((end_x - start_x) / step) + 1, dtype=np.float32)
    y = np.linspace(start_y, end_y, num=int((end_y - start_y) / step) + 1, dtype=np.float32)
    z = np.linspace(start_z, end_z, num=int((end_z - start_z) / step) + 1, dtype=np.float32)
    
    # 2. 生成所有组合（向量化，替代三重for循环）
    xl, yl, zl = np.meshgrid(x, y, z, indexing='ij')  # indexing='ij'确保x/y/z顺序正确
    xl = xl.flatten()  # 展平成一维数组
    yl = yl.flatten()
    zl = zl.flatten()
    
    # 3. 过滤有效点（向量化过滤，替代循环内判断）
    if filter_func is not None:
        # 用numpy.vectorize把过滤函数向量化，批量判断
        vec_filter = np.vectorize(filter_func, otypes=[bool])
        mask = vec_filter(xl, yl, zl)
        xl = xl[mask]
        yl = yl[mask]
        zl = zl[mask]
    
    # 4. 组合成(N, 3)的点云数组
    local_points = np.column_stack((xl, yl, zl))
    return local_points.tolist()  # 保持原接口返回list格式，兼容后续代码

# -------------------------- 障碍物基类（抽象共性）--------------------------
class BaseObstacle(metaclass=ABCMeta):
    """所有静态障碍物的基类，定义接口和共性逻辑"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        self.cfg = cfg
        self.prev_pos_list = prev_pos_list  # 用于位置有效性检查
        # 从配置中读取共性参数（所有障碍物都需要的参数）
        self.num_obstacles = obstacle_info["num"]
        self.radius_expr = obstacle_info["calc_radius_expr"]

        self.range_x = obstacle_info["Param_ranges"]["range_x"]
        self.range_y = obstacle_info["Param_ranges"]["range_y"]
        self.range_z = obstacle_info["Param_ranges"]["range_z"] if "range_z" in obstacle_info["Param_ranges"] else [0.0, 0.0]

        self.Roll_range = obstacle_info["Param_ranges"]["Roll_Rotation"]   if "Roll_Rotation"  in obstacle_info["Param_ranges"] else [0.0, 0.0]
        self.Yaw_range = obstacle_info["Param_ranges"]["Yaw_Rotation"]     if "Yaw_Rotation"   in obstacle_info["Param_ranges"] else [0.0, 0.0]
        self.Pitch_range = obstacle_info["Param_ranges"]["Pitch_Rotation"] if "Pitch_Rotation" in obstacle_info["Param_ranges"] else [0.0, 0.0]

        self.Ratio_range = obstacle_info["Param_ranges"]["Scale_Ratio"] if "Scale_Ratio" in obstacle_info["Param_ranges"] else None
        

        self.Roll = 0
        self.Pitch = 0
        self.Yaw = 0
      
        self.length = 0
        self.height = 0
        self.width = 0

        # 个性化参数
        self.config = obstacle_info  # 保存该障碍物的所有配置
        # 运行时参数
        self.curr_obstacle_dist = cfg["initial_obstacle_dist"]  # 初始障碍物间距（需在cfg中定义）

    def generate_random_pos(self, radius, max_attempts=100, safety_dist=0.5):
        # 环境尺寸判断
        # x_min, x_max, y_min, y_max = -10, 10, -10, 10
        # 步骤3：循环生成候选中心点，直到找到合适位置
        curr_pos = {"center": None, "radius": radius}
        for _ in range(max_attempts):
            # 生成候选中心点（留足半径空间，避免超出场景）
            self.ox = np.random.uniform(self.range_x[0], self.range_x[1])
            self.oy = np.random.uniform(self.range_y[0], self.range_y[1])
            self.oz = np.random.uniform(self.range_z[0], self.range_z[1]) + self.height / 2
            curr_pos["center"] = np.array([self.ox, self.oy, self.oz])
            collision = False
            for prev_pos in self.prev_pos_list:
              # prev_pos:[{"center": [self.ox, self.oy], "radius":radius, size:}]
              obstacle_dist = np.linalg.norm(curr_pos["center"] - prev_pos["center"])
              min_safe_dist = radius + prev_pos["radius"] + safety_dist
              if obstacle_dist < min_safe_dist:
                  collision = True
                  break
            if not collision:
                self.prev_pos_list.append(curr_pos) 
                return True, self.ox, self.oy, self.oz
        return False, 0, 0, 0
            
    def calc_rotation_matrix(self, roll=0, pitch=0, yaw=0):
        """通用旋转矩阵（Z-Y-X内旋，所有障碍物共用）"""
        cosr, sinr = np.cos(roll), np.sin(roll)
        cosp, sinp = np.cos(pitch), np.sin(pitch)
        cosy, siny = np.cos(yaw), np.sin(yaw)
        
        # 复合旋转矩阵 = R_X(roll) * R_Y(pitch) * R_Z(yaw)
        R = [
            [cosy*cosp,  cosy*sinp*sinr - siny*cosr,  cosy*sinp*cosr + siny*sinr],
            [siny*cosp,  siny*sinp*sinr + cosy*cosr,  siny*sinp*cosr - cosy*sinr],
            [-sinp,       cosp*sinr,                  cosp*cosr]
        ]
        return R

    def local_to_world(self, local_points, rotation_matrix, local_origin, remove_duplicate=True):
        rotation_matrix = np.array(rotation_matrix)
        local_points_np = np.array(local_points, dtype=np.float32)

        # 向量化旋转
        rotated_points = local_points_np @ rotation_matrix.T  # 等价于R×P，避免手动循环
        # 向量化平移
        world_points_np = rotated_points + np.array(local_origin, dtype=np.float32)
        
        # 优化去重：用numpy.unique替代set
        if remove_duplicate:
            # 保留3位小数去重，精度足够，速度快
            world_points_np = np.round(world_points_np, 3)
            world_points_np = np.unique(world_points_np, axis=0)
        
        # 转换为list返回
        return world_points_np.tolist()

    @abstractmethod
    def get_filter_func(self):
        """抽象方法: 子类实现自身的形状过滤规则(差异点1)"""
        pass

    @abstractmethod
    def get_sample_ranges(self):
        """抽象方法: 子类实现自身的形状过滤规则(差异点2)"""
        pass

    @abstractmethod
    def generate_sdf(self, idx,   height, angle, **kwargs):
        """抽象方法： 生成该障碍物的SDF(子类必须实现）"""
        pass

    @abstractmethod
    def sample_points(self,   height, **kwargs):
        """抽象方法：采样该障碍物的点云（子类必须实现）"""
        pass

    def generate_all(self):
        """生成该类型所有障碍物的SDF和点云"""
        sdfs = []
        points = []
        # start_time = time.time()
        for i in range(self.num_obstacles):
            self.ox, self.oy, self.oz = 0, 0, 0
            # 1. 生成随机模型参数
            self.Roll = np.random.uniform(self.Roll_range[0], self.Roll_range[1]) / 180 * Pi
            self.Pitch = np.random.uniform(self.Pitch_range[0], self.Pitch_range[1]) / 180 * Pi
            self.Yaw = np.random.uniform(self.Yaw_range[0], self.Yaw_range[1]) / 180 * Pi
            # Euler = {"Roll":Roll, "Pitch":Pitch, "Yaw":Yaw}

            ratio = np.random.uniform(self.Ratio_range[0], self.Ratio_range[1]) if self.Ratio_range else 1
            self.length = self.config["Base_length"] * ratio
            self.height = self.config["Base_height"] * ratio
            self.width = self.config["Base_width"] * ratio
            # Size = {"self.length": self.length, "self.height":self.height, "self.width":self.width}
            # 2.对生成模型参数进行有效性检查
            # print(eval(self.config["calc_radius_expr"]))
            curr_model_radius = eval(self.config["calc_radius_expr"])
            Valid, self.ox, self.oy, self.oz = self.generate_random_pos(curr_model_radius)
            if not Valid:
              continue

            # 3. 子类生成SDF和点云（个性化逻辑）
            sdf = self.generate_sdf(idx=i)
            obstacle_points = self.sample_points()
            # 4. 收集结果
            sdfs.append(sdf)
            points.extend(obstacle_points)


        return sdfs, points

    def sample_points(self, step=0.08):
        """通用采样流程（所有障碍物共用，无需修改）"""
        # 1. 计算旋转矩阵（通用）
        rotation_matrix = self.calc_rotation_matrix(self.Roll, self.Pitch, self.Yaw)
        
        # 2. 获取子类的差异配置（过滤规则+采样范围）
        filter_func = self.get_filter_func()
        start_x, end_x, start_y, end_y, start_z, end_z = self.get_sample_ranges()
        
        # 3. 点云采样（通用）
        local_points = sample_point_cloud(
            start_x=start_x, end_x=end_x,
            start_y=start_y, end_y=end_y,
            start_z=start_z, end_z=end_z,
            step=step,
            filter_func=filter_func
        )
        
        # 4. 坐标映射（通用）
        pointcloud = self.local_to_world(
            local_points=local_points,
            rotation_matrix=rotation_matrix,
            local_origin=(self.ox, self.oy, self.oz)
        )
        return pointcloud

# -------------------------- 子类实现--------------------------
class BoxObstacle(BaseObstacle):
    """Bself.ox障碍物实现"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        super().__init__(obstacle_info, cfg, prev_pos_list)

    def generate_sdf(self, idx, **kwargs):
        # SDF模板（精简，仅保留核心参数）
        return f"""
        <model name='box_{idx}'>
          <static>true</static>
          <pose>{self.ox} {self.oy} {self.oz} {self.Roll} {self.Pitch} {self.Yaw}</pose>
          <link name='link'>
            <visual name='visual'>
              <geometry><box><size>{self.length:.1f} {self.width:.1f} {self.height:.1f}</size></box></geometry>
            </visual>
            <collision name='collision'>
              <geometry><box><size>{self.length:.1f} {self.width:.1f} {self.height:.1f}</size></box></geometry>
            </collision>
          </link>
        </model>
        """
    
    def get_filter_func(self):
        """实现立方体的过滤规则：局部坐标下立方体范围内的点均有效"""
        def filter_local(xl, yl, zl):
            return (
                (-self.length/2 <= xl <= self.length/2) and
                (-self.width/2 <= yl <= self.width/2) and
                (-self.height/2 <= zl <= self.height/2)
            )
        return filter_local

    def get_sample_ranges(self):
        """实现立方体的局部采样范围（围绕局部原点0,0,0）"""
        start_x, end_x = -self.length/2, self.length/2
        start_y, end_y = -self.width/2, self.width/2
        start_z, end_z = -self.height/2, self.height/2
        return start_x, end_x, start_y, end_y, start_z, end_z

class CylinderObstacle(BaseObstacle):
    """Cylinder障碍物实现"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        super().__init__(obstacle_info, cfg, prev_pos_list)
    #     # 读取Cylinder专属配置
    #     self.radius_range = obstacle_info["radius"]

    # def generate_sdf(self, idx,   self.height, angle, **kwargs):
    #     radius = np.random.uniform(self.radius_range[0], self.radius_range[1])
    #     return f"""
    #     <model name='cylinder_{idx}_{2*radius:.1f}_{2*radius:.1f}_{self.height:.1f}'>
    #       <static>true</static>
    #       <pose>{self.ox} {self.oy} {self.oz+self.height/2.} 0 0 0</pose>
    #       <link name='link'>
    #         <visual name='visual'>
    #           <geometry><cylinder><radius>{radius:.1f}</radius><self.length>{self.height:.1f}</self.length></cylinder></geometry>
    #         </visual>
    #         <collision name='collision'>
    #           <geometry><cylinder><radius>{radius:.1f}</radius><self.length>{self.height:.1f}</self.length></cylinder></geometry>
    #         </collision>
    #       </link>
    #     </model>
    #     """

    # def sample_points(self,   self.height, **kwargs):
    #     radius = np.random.uniform(self.radius_range[0], self.radius_range[1])
    #     # 圆柱点云需要过滤：仅保留距离中心<=半径的点
    #     def filter_cylinder(px, py, pz):
    #         return np.linalg.norm([px - self.ox, py - self.oy]) < radius

    #     return sample_point_cloud(
    #         start_x=self.ox - radius, end_x=self.ox + radius,
    #         start_y=self.oy - radius, end_y=self.oy + radius,
    #         start_z=self.oz, end_z=self.oz + self.height,
    #         filter_func=filter_cylinder
    #     )

class CrossObstacle(BaseObstacle):
    """Cross障碍物实现"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        super().__init__(obstacle_info, cfg, prev_pos_list)

    def generate_sdf(self, idx, **kwargs):
        prob = np.random.uniform(0, 1)
        # print(prob)
        if prob >= 0.5:
          self.oz = self.width / 2
          self.Roll = 0
        else:
            self.oz =  self.length / 2
            self.Roll = 1.57
        return f"""
                <model name="Cross_{idx}">
                <!-- 全局位置 -->
                <pose>{self.ox} {self.oy} {self.oz} {self.Roll} {self.Pitch} {self.Yaw}</pose>
                <static>true</static>
                <!-- 1. 水平横梁 -->
                <link name="horizontal_beam">
                    <visual name="visual">
                    <geometry>
                        <box><size>{self.length} {self.height} {self.width}</size></box>
                    </geometry>
                    <material>
                        <diffuse>1.0 1.0 1.0 1</diffuse>  <!-- 白色 -->
                    </material>
                    <pose>0 0 0 0 0 0</pose>  
                    </visual>
                    <!-- 碰撞体必须与视觉体尺寸完全一致 -->
                    <collision name="collision">
                    <geometry><box><size>{self.length} {self.height} {self.width}</size></box></geometry>
                    <pose>0 0 0 0 0 0</pose>
                    </collision>
                    <mass>20.0</mass>
                </link>

                <!-- 2. 垂直立柱（上下延伸，沿Z轴，加宽厚度） -->
                <link name="vertical_beam">
                    <visual name="visual">
                    <geometry>
                        <box><size>{self.height} {self.length} {self.width} </size></box>
                    </geometry>
                    <material>
                        <diffuse>1.0 1.0 1.0 1</diffuse>  <!-- 白色 -->
                    </material>
                    <pose>0 0 0 0 0 0</pose> 
                    </visual>
                    <collision name="collision">
                    <geometry><box><size>{self.height} {self.length} {self.width} </size></box></geometry>
                    <pose>0 0 0 0 0 0</pose>
                    </collision>
                    <mass>20.0</mass>
                </link>

                <!-- 3. 固定连接（确保横梁和立柱成为一个整体） -->
                <joint name="cross_joint" type="fixed">
                    <parent>horizontal_beam</parent>
                    <child>vertical_beam</child>
                    <pose>0 0 0 0 0 0</pose>
                </joint>
                </model>
        """

    def get_filter_func(self):
        """ 十字形的过滤规则 """
        def filter_local(xl, yl, zl):
            # 横梁（X长、Y中、Z薄）
            beam_in = (-self.length/2 <= xl <= self.length/2) and (-self.height/2 <= yl <= self.height/2) and (-self.width/2 <= zl <= self.width/2)
            # 立柱（X中、Y长、Z薄）
            column_in = (-self.height/2 <= xl <= self.height/2) and (-self.length/2 <= yl <= self.length/2) and (-self.width/2 <= zl <= self.width/2)
            return beam_in or column_in
        return filter_local
    
    def get_sample_ranges(self):
        """ 十字形的采样范围 """
        # 精准范围：仅覆盖十字形有效区域，减少无效采样
        max_xy = max(self.length/2, self.width/2)
        start_x = -max_xy
        end_x = max_xy
        start_y = -max_xy 
        end_y = max_xy
        start_z = -self.height/2
        end_z = self.height/2
        return start_x, end_x, start_y, end_y, start_z, end_z
    
class BlockObstacle(BaseObstacle):
    """Block障碍物实现"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        super().__init__(obstacle_info, cfg, prev_pos_list)
        # 另外设置的参数
        self.material = self.config.get("material", "Gazebo/Blue")  # 材质

    def generate_sdf(self, idx,   **kwargs):
        # 计算边框位置
        half_total_width = self.length / 2  
        half_total_height = self.height / 2 
        edge_half_width = self.width / 2 
        horizontal_length = self.length - self.width  # 水平边框长度（扣除两侧垂直边）
        # print(Rotate_Angle)
        return f""" 
          <model name="block_{idx}">
          <pose>{self.ox} {self.oy} {self.oz} {self.Roll} {self.Pitch} {1.5708 + self.Yaw}</pose>
          <static>true</static>
          <!-- 右侧垂直边 -->
          <link name="right_vertical_edge">
            <pose>{half_total_width - edge_half_width} 0 0 0 0 0</pose> 
            <visual name="right_visual">
              <geometry><box><size>{self.width} {self.width} {self.height}</size></box></geometry> 
              <material>{self.material}</material>
            </visual>
            <collision name="right_collision">
              <geometry><box><size>{self.width} {self.width} {self.height}</size></box></geometry>
            </collision>
          </link>
          
          <!-- 左侧垂直边 -->
          <link name="left_vertical_edge">
            <pose>{-half_total_width + edge_half_width} 0 0 0 0 0</pose> 
            <visual name="left_visual">
              <geometry><box><size>{self.width} {self.width} {self.height}</size></box></geometry>
              <material>{self.material}</material>
            </visual>
            <collision name="left_collision">
              <geometry><box><size>{self.width} {self.width} {self.height}</size></box></geometry>
            </collision>
          </link>
          
          <!-- 上侧水平边 -->
          <link name="top_horizontal_edge">
            <pose>0 0 {half_total_height - edge_half_width} 0 0 0</pose>
            <visual name="top_visual">
              <geometry><box><size>{horizontal_length} {self.width} {self.width}</size></box></geometry>
              <material>{self.material}</material>
            </visual>
            <collision name="top_collision">
              <geometry><box><size>{horizontal_length} {self.width} {self.width}</size></box></geometry>
            </collision>
          </link>
          
          <!-- 下侧水平边 -->
          <link name="bottom_horizontal_edge">
            <pose>0 0 {-half_total_height + edge_half_width} 0 0 0</pose>
            <visual name="bottom_visual">
              <geometry><box><size>{horizontal_length} {self.width} {self.width}</size></box></geometry>
              <material>{self.material}</material>
            </visual>
            <collision name="bottom_collision">
              <geometry><box><size>{horizontal_length} {self.width} {self.width}</size></box></geometry>
            </collision>
          </link>
          
          <!-- 固定关节（不变） -->
          <joint name="right-top_joint" type="fixed">
            <parent>right_vertical_edge</parent>
            <child>top_horizontal_edge</child>
            <origin xyz="{-horizontal_length/2} 0 0 0 0 0"/>
          </joint>
          <joint name="left-top_joint" type="fixed">
            <parent>left_vertical_edge</parent>
            <child>top_horizontal_edge</child>
            <origin xyz="{horizontal_length/2} 0 0 0 0 0"/>
          </joint>
          <joint name="right-bottom_joint" type="fixed">
            <parent>right_vertical_edge</parent>
            <child>bottom_horizontal_edge</child>
            <origin xyz="{-horizontal_length/2} 0 0 0 0 0"/>
          </joint>
          <joint name="left-bottom_joint" type="fixed">
            <parent>left_vertical_edge</parent>
            <child>bottom_horizontal_edge</child>
            <origin xyz="{horizontal_length/2} 0 0 0 0 0"/>
          </joint>
        </model>
        """

    def get_filter_func(self):
        """实现Block的过滤规则: 局部坐标下4个边框的点均有效"""
        def filter_local(xl, yl, zl):
            # 1. 右侧垂直边：X∈[x0-edge/2, x0+edge/2]，Y∈[-edge/2, edge/2]，Z∈[-H/2, H/2]
            x_right = self.half_total_width - self.edge_half_width
            right_edge = (
                (x_right - self.edge_half_width <= xl <= x_right + self.edge_half_width) and
                (-self.edge_half_width <= yl <= self.edge_half_width) and
                (-self.half_total_height <= zl <= self.half_total_height)
            )
            
            # 2. 左侧垂直边：X∈[x1-edge/2, x1+edge/2]
            x_left = -self.half_total_width + self.edge_half_width
            left_edge = (
                (x_left - self.edge_half_width <= xl <= x_left + self.edge_half_width) and
                (-self.edge_half_width <= yl <= self.edge_half_width) and
                (-self.half_total_height <= zl <= self.half_total_height)
            )
            
            # 3. 上侧水平边：Z∈[z0-edge/2, z0+edge/2]，X∈[-L/2, L/2]
            z_top = self.half_total_height - self.edge_half_width
            top_edge = (
                (-self.horizontal_length/2 <= xl <= self.horizontal_length/2) and
                (-self.edge_half_width <= yl <= self.edge_half_width) and
                (z_top - self.edge_half_width <= zl <= z_top + self.edge_half_width)
            )
            
            # 4. 下侧水平边：Z∈[z1-edge/2, z1+edge/2]
            z_bottom = -self.half_total_height + self.edge_half_width
            bottom_edge = (
                (-self.horizontal_length/2 <= xl <= self.horizontal_length/2) and
                (-self.edge_half_width <= yl <= self.edge_half_width) and
                (z_bottom - self.edge_half_width <= zl <= z_bottom + self.edge_half_width)
            )
            
            return right_edge or left_edge or top_edge or bottom_edge
        return filter_local

    def get_sample_ranges(self):
        """实现Block的局部采样范围（覆盖4个边框的最大延伸）"""
        # X最大延伸：half_total_width（左右垂直边的最外端）
        start_x, end_x = -self.half_total_width, self.half_total_width
        # Y最大延伸：edge_half_width（边框的Y方向厚度）
        start_y, end_y = -self.edge_half_width, self.edge_half_width
        # Z最大延伸：half_total_height（上下水平边的最外端）
        start_z, end_z = -self.half_total_height, self.half_total_height
        return start_x, end_x, start_y, end_y, start_z, end_z  
    
    def sample_points(self,   **kwargs):
        # Block点云：四个边框的点云合并
        half_total_width = self.length / 2
        half_total_height = self.height / 2
        edge_half_width = self.width / 2
        horizontal_length = self.length - self.width

        # 1. 右侧垂直边点云
        right_points = sample_point_cloud(
            start_x= self.ox + (half_total_width - edge_half_width) - edge_half_width,
            end_x= self.ox + (half_total_width - edge_half_width) + edge_half_width,
            start_y = self.oy - edge_half_width,
            end_y = self.oy + edge_half_width,
            start_z = self.oz - half_total_height,
            end_z = self.oz + half_total_height
        )
        # 2. 左侧垂直边点云
        left_points = sample_point_cloud(
            start_x = self.ox - (half_total_width - edge_half_width) - edge_half_width,
            end_x = self.ox - (half_total_width - edge_half_width) + edge_half_width,
            start_y = self.oy - edge_half_width,
            end_y = self.oy + edge_half_width,
            start_z = self.oz - half_total_height,
            end_z = self.oz + half_total_height
        )
        # 3. 上侧水平边点云
        top_points = sample_point_cloud(
            start_x = self.ox - horizontal_length/2,
            end_x = self.ox + horizontal_length/2,
            start_y = self.oy - edge_half_width,
            end_y = self.oy + edge_half_width,
            start_z = self.oz + (half_total_height - edge_half_width) - edge_half_width,
            end_z = self.oz + (half_total_height - edge_half_width) + edge_half_width
        )
        # 4. 下侧水平边点云
        bottom_points = sample_point_cloud(
            start_x = self.ox - horizontal_length/2,
            end_x = self.ox + horizontal_length/2,
            start_y = self.oy - edge_half_width,
            end_y = self.oy + edge_half_width,
            start_z = self.oz - (half_total_height - edge_half_width) - edge_half_width,
            end_z = self.oz - (half_total_height - edge_half_width) + edge_half_width
        )
        return right_points + left_points + top_points + bottom_points

# -------------------------- 工厂函数（管理障碍物类型）--------------------------
class ObstacleFactory:
    """障碍物工厂：根据类型创建对应实例（拓展新类型只需注册）"""
    _obstacle_classes = {
        "box": BoxObstacle,
        "cylinder": CylinderObstacle,
        "block": BlockObstacle,
        "cross": CrossObstacle,
        # 拓展新类型：在这里添加映射
    }

    @classmethod
    def register_obstacle(cls, obstacle_type, obstacle_class):
        """注册新障碍物类型（拓展用）"""
        cls._obstacle_classes[obstacle_type] = obstacle_class

    @classmethod
    def create_obstacle(cls, obstacle_type, obstacle_info, cfg, prev_pos_list):
        """创建障碍物实例"""
        if obstacle_type not in cls._obstacle_classes:
            raise ValueError(f"不支持的障碍物类型：{obstacle_type}")
        return cls._obstacle_classes[obstacle_type](obstacle_info, cfg, prev_pos_list)
    

