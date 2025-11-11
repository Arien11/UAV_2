import numpy as np
import time
from abc import ABCMeta, abstractmethod

Pi = 3.14
# -------------------------- 工具函数（抽取重复逻辑）--------------------------
def sample_point_cloud(start_x, end_x, start_y, end_y, start_z, end_z, filter_func=None):
    """
    通用点云采样工具：生成三维网格点，支持自定义过滤（如圆柱的距离过滤）
    :param filter_func: 过滤函数（输入px,py,pz, 返回是否保留该点）
    :return: 点云列表
    """
    points = []
    # 0.1步长与原代码一致，np.arange左闭右开，需+0.1确保包含终点
    for px in np.arange(start_x, end_x + 0.1, step=0.1):
        for py in np.arange(start_y, end_y + 0.1, step=0.1):
            for pz in np.arange(start_z, end_z + 0.1, step=0.1):
                if filter_func is None or filter_func(px, py, pz):
                    points.append([px, py, pz])
    return points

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
        self.Rotate_range = obstacle_info["Param_ranges"]["Rotation"]
        self.Ratio_range = obstacle_info["Param_ranges"]["Scale_Ratio"] if "Scale_Ratio" in obstacle_info["Param_ranges"] else None
        
        # 个性化参数
        self.config = obstacle_info  # 保存该障碍物的所有配置
        # 运行时参数
        self.curr_obstacle_dist = cfg["initial_obstacle_dist"]  # 初始障碍物间距（需在cfg中定义）

    def _generate_random_pos(self, radius, max_attempts=100, safety_dist=0.5):
        # 环境尺寸判断
        # x_min, x_max, y_min, y_max = -10, 10, -10, 10
        # 步骤3：循环生成候选中心点，直到找到合适位置
        curr_pos = {"center": None, "radius": radius}
        for _ in range(max_attempts):
            # 生成候选中心点（留足半径空间，避免超出场景）
            ox = np.random.uniform(self.range_x[0], self.range_x[1])
            oy = np.random.uniform(self.range_y[0], self.range_y[1])
            oz = np.random.uniform(self.range_z[0], self.range_z[1])
            curr_pos["center"] = np.array([ox, oy, oz])
            collision = False
            for prev_pos in self.prev_pos_list:
              # prev_pos:[{"center": [ox, oy], "radius":radius, size:}]
              obstacle_dist = np.linalg.norm(curr_pos["center"] - prev_pos["center"])
              min_safe_dist = radius + prev_pos["radius"] + safety_dist
              if obstacle_dist < min_safe_dist:
                  collision = True
                  break
            if not collision:
                self.prev_pos_list.append(curr_pos) 
                return True, ox, oy, oz
        return False, 0, 0, 0
            
    def _check_pos_validity(self, curr_pos, start_time):
        """位置有效性检查+超时处理（共性逻辑）"""
        if not self.cfg["even_distribution"]:
            return True
        valid = self._is_pos_valid(curr_pos)
        if not valid:
            curr_time = time.time()
            if curr_time - start_time > 0.1:
                self.curr_obstacle_dist *= 0.8
                start_time = time.time()
        else:
            start_time = time.time()
        return valid, start_time

    def _is_pos_valid(self, curr_pos):
        """判断当前位置是否与已有障碍物重叠（共性逻辑）"""
        x_min, x_max = -10, 10  # 场景X轴范围
        y_min, y_max = -10, 10  # 场景Y轴范围
        if not (x_min <= curr_pos[0] <= x_max and y_min <= curr_pos[1] <= y_max):
          return False

        for prev_pos in self.prev_pos_list:
            if np.linalg.norm(curr_pos - prev_pos) < self.curr_obstacle_dist:
                return False
        return True

    @abstractmethod
    def generate_sdf(self, idx, ox, oy, oz, height, angle, **kwargs):
        """抽象方法：生成该障碍物的SDF（子类必须实现）"""
        pass

    @abstractmethod
    def sample_points(self, ox, oy, oz, height, **kwargs):
        """抽象方法：采样该障碍物的点云（子类必须实现）"""
        pass

    def generate_all(self):
        """生成该类型所有障碍物的SDF和点云"""
        sdfs = []
        points = []
        start_time = time.time()
        for i in range(self.num_obstacles):
            ox, oy, oz = 0, 0, 0
            # 1. 生成随机模型参数
            angle = np.random.uniform(self.Rotate_range[0], self.Rotate_range[1])
            ratio = np.random.uniform(self.Ratio_range[0], self.Ratio_range[1]) if self.Ratio_range else 1

            length = self.config["Base_length"] * ratio
            height = self.config["Base_height"] * ratio
            width = self.config["Base_width"] * ratio
            # 2.对生成模型参数进行有效性检查
            # print(eval(self.config["calc_radius_expr"]))
            curr_model_radius = eval(self.config["calc_radius_expr"])
            Valid, ox, oy, oz = self._generate_random_pos(curr_model_radius)
            if not Valid:
              continue
            # 3. 子类生成SDF和点云（个性化逻辑）
            sdf = self.generate_sdf(idx=i, ox=ox, oy=oy, oz=oz, length=length, width=width, height=height, angle=angle, ratio=ratio)
            obstacle_points = self.sample_points(ox=ox, oy=oy, oz=oz, length=length, width=width, height=height, angle=angle)

            # 4. 收集结果
            sdfs.append(sdf)
            points.extend(obstacle_points)


        return sdfs, points


# -------------------------- 子类实现--------------------------
class BoxObstacle(BaseObstacle):
    """Box障碍物实现"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        super().__init__(obstacle_info, cfg, prev_pos_list)

    def generate_sdf(self, idx, ox, oy, oz, length, width, height, angle, **kwargs):
        # SDF模板（精简，仅保留核心参数）
        return f"""
        <model name='box_{idx}'>
          <static>true</static>
          <pose>{ox} {oy} {oz+height/2.} 0 0 {angle}</pose>
          <link name='link'>
            <visual name='visual'>
              <geometry><box><size>{length:.1f} {width:.1f} {height:.1f}</size></box></geometry>
            </visual>
            <collision name='collision'>
              <geometry><box><size>{length:.1f} {width:.1f} {height:.1f}</size></box></geometry>
            </collision>
          </link>
        </model>
        """

    def sample_points(self, ox, oy, oz, length, width, height, **kwargs):
        # 调用通用点云工具
        return sample_point_cloud(
            start_x=ox - length/2, end_x=ox + length/2,
            start_y=oy - width/2, end_y=oy + width/2,
            start_z=oz, end_z=oz + height
        )

class CylinderObstacle(BaseObstacle):
    """Cylinder障碍物实现"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        super().__init__(obstacle_info, cfg, prev_pos_list)
    #     # 读取Cylinder专属配置
    #     self.radius_range = obstacle_info["radius"]

    # def generate_sdf(self, idx, ox, oy, oz, height, angle, **kwargs):
    #     radius = np.random.uniform(self.radius_range[0], self.radius_range[1])
    #     return f"""
    #     <model name='cylinder_{idx}_{2*radius:.1f}_{2*radius:.1f}_{height:.1f}'>
    #       <static>true</static>
    #       <pose>{ox} {oy} {oz+height/2.} 0 0 0</pose>
    #       <link name='link'>
    #         <visual name='visual'>
    #           <geometry><cylinder><radius>{radius:.1f}</radius><length>{height:.1f}</length></cylinder></geometry>
    #         </visual>
    #         <collision name='collision'>
    #           <geometry><cylinder><radius>{radius:.1f}</radius><length>{height:.1f}</length></cylinder></geometry>
    #         </collision>
    #       </link>
    #     </model>
    #     """

    # def sample_points(self, ox, oy, oz, height, **kwargs):
    #     radius = np.random.uniform(self.radius_range[0], self.radius_range[1])
    #     # 圆柱点云需要过滤：仅保留距离中心<=半径的点
    #     def filter_cylinder(px, py, pz):
    #         return np.linalg.norm([px - ox, py - oy]) < radius

    #     return sample_point_cloud(
    #         start_x=ox - radius, end_x=ox + radius,
    #         start_y=oy - radius, end_y=oy + radius,
    #         start_z=oz, end_z=oz + height,
    #         filter_func=filter_cylinder
    #     )

class CrossObstacle(BaseObstacle):
    """Cross障碍物实现"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        super().__init__(obstacle_info, cfg, prev_pos_list)

    def generate_sdf(self, idx, ox, oy, oz, length, width, height, angle, **kwargs):
        prob = np.random.uniform(0, 1)
        # print(prob)
        if prob >= 0.5:
          _z = 0.2
          _roll = 0
        else:
            _z =  length / 2
            _roll = 1.57
        return f"""
                <model name="Cross_{idx}">
                <!-- 全局位置 -->
                <pose>{ox} {oy} {_z} {_roll} 0 {angle}</pose>
                <static>true</static>
                <!-- 1. 水平横梁 -->
                <link name="horizontal_beam">
                    <visual name="visual">
                    <geometry>
                        <box><size>{length} {height} {width}</size></box>
                    </geometry>
                    <material>
                        <diffuse>1.0 1.0 1.0 1</diffuse>  <!-- 白色 -->
                    </material>
                    <pose>0 0 0 0 0 0</pose>  
                    </visual>
                    <!-- 碰撞体必须与视觉体尺寸完全一致 -->
                    <collision name="collision">
                    <geometry><box><size>{length} {height} {width}</size></box></geometry>
                    <pose>0 0 0 0 0 0</pose>
                    </collision>
                    <mass>20.0</mass>
                </link>

                <!-- 2. 垂直立柱（上下延伸，沿Z轴，加宽厚度） -->
                <link name="vertical_beam">
                    <visual name="visual">
                    <geometry>
                        <box><size>{height} {length} {width} </size></box>
                    </geometry>
                    <material>
                        <diffuse>1.0 1.0 1.0 1</diffuse>  <!-- 白色 -->
                    </material>
                    <pose>0 0 0 0 0 0</pose> 
                    </visual>
                    <collision name="collision">
                    <geometry><box><size>{height} {length} {width} </size></box></geometry>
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


    def sample_points(self, ox, oy, oz, length, width, height, **kwargs):
        """
        十字形障碍物点云采样（与圆柱体采样示例接口完全一致）
        :param ox, oy, oz: 障碍物全局位置（模型原点）
        :param height: 十字的高度参数（横梁y轴方向、立柱x轴方向，对应示例的height）
        :param kwargs: 可选参数（如remove_duplicate=True/False，控制是否去重）
        :return: (N, 3) 点云数组
        """
        # 1. 随机生成十字的核心尺寸（参考示例的radius随机生成逻辑）

        # 2. 嵌套过滤函数（与示例一致，内部直接访问方法局部变量）
        def filter_cross(px, py, pz):
            """过滤函数：保留十字的横梁或立柱范围内的点"""
            # 横梁AABB判断（x长、y中、z薄）
            beam_x_min = ox - length / 2
            beam_x_max = ox + length / 2
            beam_y_min = oy - height / 2
            beam_y_max = oy + height / 2
            beam_z_center = oz + 1.5  # 横梁局部z=1.5，叠加模型原点oz
            beam_z_min = beam_z_center - width / 2
            beam_z_max = beam_z_center + width / 2
            in_beam = (beam_x_min <= px <= beam_x_max) and \
                      (beam_y_min <= py <= beam_y_max) and \
                      (beam_z_min <= pz <= beam_z_max)

            # 立柱AABB判断（x中、y薄、z长）
            column_x_min = ox - height / 2
            column_x_max = ox + height / 2
            column_y_min = oy - width / 2
            column_y_max = oy + width / 2
            column_z_center = oz + 1.5  # 立柱局部z=1.5，叠加模型原点oz
            column_z_min = column_z_center - length / 2
            column_z_max = column_z_center + length / 2
            in_column = (column_x_min <= px <= column_x_max) and \
                        (column_y_min <= py <= column_y_max) and \
                        (column_z_min <= pz <= column_z_max)

            return in_beam or in_column

        # 3. 计算采样范围（基于十字尺寸，留0.1m余量避免漏点）
        max_x_extent = max(length / 2, height / 2)  # x方向最大延伸（横梁/立柱的最大半长）
        max_y_extent = max(height / 2, width / 2)  # y方向最大延伸
        z_min = oz + 1.5 - length / 2 - 0.1  # 立柱最低处（贴地附近）
        z_max = oz + 1.5 + length / 2 + 0.1  # 立柱最高处

        # 4. 调用通用采样工具（与圆柱体示例的调用格式完全对齐）
        pointcloud = sample_point_cloud(
            start_x=ox - max_x_extent, end_x=ox + max_x_extent,
            start_y=oy - max_y_extent, end_y=oy + max_y_extent,
            start_z=z_min, end_z=z_max,
            filter_func=filter_cross
        )
        return pointcloud
    
class BlockObstacle(BaseObstacle):
    """Block障碍物实现"""
    def __init__(self, obstacle_info, cfg, prev_pos_list):
        super().__init__(obstacle_info, cfg, prev_pos_list)
        # 另外设置的参数
        self.material = self.config.get("material", "Gazebo/Blue")  # 材质

    def generate_sdf(self, idx, ox, oy, oz, length, width, height, angle, **kwargs):
        # 计算边框位置
        half_total_width = length / 2  
        half_total_height = height / 2 
        edge_half_width = width / 2 
        horizontal_length = length - width  # 水平边框长度（扣除两侧垂直边）
        # print(Rotate_Angle)
        return f""" 
          <model name="block_{idx}">
          <pose>{ox} {oy} {oz} 0 0 {1.5708 + angle}</pose>
          <static>true</static>
          <!-- 右侧垂直边 -->
          <link name="right_vertical_edge">
            <pose>{half_total_width - edge_half_width} 0 0 0 0 0</pose> 
            <visual name="right_visual">
              <geometry><box><size>{width} {width} {height}</size></box></geometry> 
              <material>{self.material}</material>
            </visual>
            <collision name="right_collision">
              <geometry><box><size>{width} {width} {height}</size></box></geometry>
            </collision>
          </link>
          
          <!-- 左侧垂直边 -->
          <link name="left_vertical_edge">
            <pose>{-half_total_width + edge_half_width} 0 0 0 0 0</pose> 
            <visual name="left_visual">
              <geometry><box><size>{width} {width} {height}</size></box></geometry>
              <material>{self.material}</material>
            </visual>
            <collision name="left_collision">
              <geometry><box><size>{width} {width} {height}</size></box></geometry>
            </collision>
          </link>
          
          <!-- 上侧水平边 -->
          <link name="top_horizontal_edge">
            <pose>0 0 {half_total_height - edge_half_width} 0 0 0</pose>
            <visual name="top_visual">
              <geometry><box><size>{horizontal_length} {width} {width}</size></box></geometry>
              <material>{self.material}</material>
            </visual>
            <collision name="top_collision">
              <geometry><box><size>{horizontal_length} {width} {width}</size></box></geometry>
            </collision>
          </link>
          
          <!-- 下侧水平边 -->
          <link name="bottom_horizontal_edge">
            <pose>0 0 {-half_total_height + edge_half_width} 0 0 0</pose>
            <visual name="bottom_visual">
              <geometry><box><size>{horizontal_length} {width} {width}</size></box></geometry>
              <material>{self.material}</material>
            </visual>
            <collision name="bottom_collision">
              <geometry><box><size>{horizontal_length} {width} {width}</size></box></geometry>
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
    
    def sample_points(self, ox, oy, oz, length, width, height, **kwargs):
        # Block点云：四个边框的点云合并
        half_total_width = length / 2
        half_total_height = height / 2
        edge_half_width = width / 2
        horizontal_length = length - width

        # 1. 右侧垂直边点云
        right_points = sample_point_cloud(
            start_x= ox + (half_total_width - edge_half_width) - edge_half_width,
            end_x= ox + (half_total_width - edge_half_width) + edge_half_width,
            start_y = oy - edge_half_width,
            end_y = oy + edge_half_width,
            start_z = oz - half_total_height,
            end_z = oz + half_total_height
        )
        # 2. 左侧垂直边点云
        left_points = sample_point_cloud(
            start_x = ox - (half_total_width - edge_half_width) - edge_half_width,
            end_x = ox - (half_total_width - edge_half_width) + edge_half_width,
            start_y = oy - edge_half_width,
            end_y = oy + edge_half_width,
            start_z = oz - half_total_height,
            end_z = oz + half_total_height
        )
        # 3. 上侧水平边点云
        top_points = sample_point_cloud(
            start_x = ox - horizontal_length/2,
            end_x = ox + horizontal_length/2,
            start_y = oy - edge_half_width,
            end_y = oy + edge_half_width,
            start_z = oz + (half_total_height - edge_half_width) - edge_half_width,
            end_z = oz + (half_total_height - edge_half_width) + edge_half_width
        )
        # 4. 下侧水平边点云
        bottom_points = sample_point_cloud(
            start_x = ox - horizontal_length/2,
            end_x = ox + horizontal_length/2,
            start_y = oy - edge_half_width,
            end_y = oy + edge_half_width,
            start_z = oz - (half_total_height - edge_half_width) - edge_half_width,
            end_z = oz - (half_total_height - edge_half_width) + edge_half_width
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
    

