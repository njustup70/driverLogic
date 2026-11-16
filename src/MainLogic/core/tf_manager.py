'''
坐标管理类
'''

import asyncio
import math
from typing import cast
import numpy as np
from scipy.optimize import least_squares  
import rclpy.time
from geometry_msgs.msg import Vector3Stamped,Vector3

from MainLogic.Lib.odomVec import Odom,SE3
from MainLogic.link.bytes import turn_to_bytes
from MainLogic.Lib.AsyncTools import AsyncVariable

from MainLogic.link import ros_bridge_node as ros_bridge_module
from MainLogic.tools.Visual import PathVisualInstance
BASE_LINK_ODOM_TOPIC = '/state/base_link_odom'

class TFManager:
    _instance = None  # 存放唯一实例的私有类属性
    # map->base_link 位姿，由 slam 融合计算得到，供上层异步逻辑使用
    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
            cls._instance._is_initialized = False 
        return cls._instance

    def __init__(self):
        if getattr(self, '_is_initialized', False):
            return
        self._is_initialized = True
        # sick纠正选择墙体分边Flag
        self.flag = 0 #（0表示左侧场，1表示右侧场）
        self.baseLinkOdom: AsyncVariable[Odom] = AsyncVariable(Odom(0.0, 0.0, 0.0))
        self.baseLinkOdom.value = Odom(0.0, 0.0, 0.0)
        # 坐标系固定配置
        self.map_frame = 'map'
        self.slam_init_frame = 'slam_init'
        self.odom_frame = 'odom'
        self.base_frame = 'base_link'
        self.slam_odom_frame = 'camera_init'
        self.slam_base_frame = 'aft_mapped'
        # odom->base_link 位姿，由码盘输入更新
        self._odomToBase = Odom(0.0, 0.0, 0.0)
        # slam_init->base_link 位姿，由 slam 直接测量得到，供 sick 修正使用
        self.laser_to_base = Odom(0.0, -0.320, 0.0)
        # map -> slam_init（默认对齐）
        self.mapToBaseInit = Odom(0.250, 0.250, 0.0)
        self._mapToSlamInit = Odom(0.0, 0.0, 0.0)
        # sick -> base_link （根据700x700尺寸限制，雷达不应超出车体边缘过多）
        self.sickToBaseLink = Odom(0.0, 0.320, 0.0)
        # slam_init -> odom
        self._slamInitToOdom = Odom(0.0, 0.0, 0.0)
        self._mapToBase = Odom(0.0, 0.0, 0.0)
        
        # 【修复】预初始化，防止未运行 slam_100ms 时报 AttributeError
        self._slamBaseOdom = Odom(0.0, 0.0, 0.0)
        self._baseinitodom = Odom(0.0, 0.0, 0.0)
        
        # 控制标志
        self._tf_chain_registered = False
        self._has_slam_pose = False
        self.disable_sick_fix = False # 外部状态机门控：在坡道/L2/L1时设为True禁用修正
        
        # sick 修正缓存
        self.sick_lateral_offset = 0.0
        self.sick_buffer_size = 10
        self.right_sick_buffer: list[float] = []
        self.left_sick_buffer: list[float] = []

    def register_tf_chain(self,sick2Base: Odom,map2BaseInit: Odom,Base2laser: Odom,sick_correct_width: float =0.0):
        self.rosBridge = ros_bridge_module.RosBridgeNodeInstance
        assert sick2Base is not None and map2BaseInit is not None and Base2laser is not None, 'TFManager register_tf_chain requires all TFs to be provided!'
        self.laser_to_base = Base2laser.inverse()
        self.mapToBaseInit = map2BaseInit
        self.sickToBaseLink = sick2Base
        self.sick_correct_width = sick_correct_width
        BaseLinktoSick = sick2Base.inverse()
        self.sick_x_in_base = BaseLinktoSick.x
        self.sick_y_in_base = BaseLinktoSick.y
        self.sick_yaw_in_base = math.atan2(BaseLinktoSick.y, BaseLinktoSick.x)
        self.sick_dist_to_base = math.sqrt(BaseLinktoSick.x ** 2 + BaseLinktoSick.y ** 2)
        print(f'{self.sick_x_in_base},{self.sick_y_in_base},{self.sick_yaw_in_base}')
        assert self.rosBridge is not None, 'RosBridgeNodeInstance is not initialized yet!'
        self._mapToSlamInit = self.mapToBaseInit @ self.laser_to_base.inverse()
        self._sickYawCorrection = 0.0
        self._baseinitYaw=(self._mapToSlamInit@self.laser_to_base).yaw
        self._slaminitYaw=self._mapToSlamInit.yaw
        self.rosBridge.publish_static_tf(self.map_frame, self.slam_init_frame, self._mapToSlamInit)
        self._tf_chain_registered = True

    def odom(self, x: float, y: float, yaw: float):
        self._odomToBase = Odom(x, y, yaw)

    def left_sick(self, sick_y: float):
        self.left_sick_buffer.append(float(sick_y) + self.sick_lateral_offset)
        if len(self.left_sick_buffer) > self.sick_buffer_size:
            self.left_sick_buffer.pop(0)

    def right_sick(self, sick_y: float):
        self.right_sick_buffer.append(float(sick_y) + self.sick_lateral_offset)
        if len(self.right_sick_buffer) > self.sick_buffer_size:
            self.right_sick_buffer.pop(0)

    def apply_sick_initial_yaw_correction(self) -> bool:
        """【双雷达方案】持续维护阶段：鲁棒抗干扰 + 单侧降级 + 增量平滑修正"""
        if not self._has_slam_pose or self.disable_sick_fix:
            return False

        # ---------- 局部参数 ----------
        smooth_alpha = 0.1                   # 平滑系数：每次只应用 10% 的解算修正量
        max_single_step = math.radians(0.3)  # 单次最大允许修正量（防突变）
        var_threshold = 0.0001               # 方差阈值（过滤打到箱子/移动物体的脏数据）
        min_dist = 0.5                       # 认为有效墙面的最小距离
        max_dist = 5.5                       # 认为有效墙面的最大距离

        # ---------- 1. 数据有效性校验（抗箱子/运动物体干扰） ----------
        def check_buffer_valid(buffer):
            if len(buffer) < 5:
                return False, 0.0
            mean_val = sum(buffer) / len(buffer)
            var_val = sum((x - mean_val) ** 2 for x in buffer) / len(buffer)
            # 距离合理 且 波动极小，才认为是平墙
            if (min_dist < mean_val < max_dist) and (var_val < var_threshold):
                return True, mean_val
            return False, 0.0

        is_L_valid, self.left_sick_y = check_buffer_valid(self.left_sick_buffer)
        is_R_valid, self.right_sick_y = check_buffer_valid(self.right_sick_buffer)

        # 双盲状态：放弃本次修正，纯靠 SLAM 维持
        if not is_L_valid and not is_R_valid:
            self.left_sick_buffer.clear()
            self.right_sick_buffer.clear()
            return False

        # ---------- 2. 构造几何量 ----------
        baseinit2base = self.laser_to_base.inverse() @ self._slamBaseOdom

        if self.flag == 0:
            psi0 = self._baseinitYaw
            dpsi = self._baseinitodom.yaw
            dx = baseinit2base.x
            dy = baseinit2base.y
            y0 = self.mapToBaseInit.y
            
            # 【修正】场地单侧半场宽度为 5500mm (5.5m)
            WALL_LEFT = 5.5
            WALL_RIGHT = 0.0

            def residuals(theta_arr):
                theta = theta_arr[0]
                y_base = y0 + dx * math.sin(theta + psi0) + dy * math.cos(theta + psi0)
                res = []
                if is_L_valid:
                    L1 = self.sick_dist_to_base + self.left_sick_y
                    proj_L = L1 * math.cos(theta + dpsi + psi0)
                    pred_left = (WALL_LEFT - y_base) - proj_L
                    res.append(pred_left - self.left_sick_y)
                if is_R_valid:
                    L2 = self.sick_dist_to_base + self.right_sick_y
                    proj_R = L2 * math.cos(theta + dpsi + psi0)
                    pred_right = y_base - proj_R - WALL_RIGHT
                    res.append(pred_right - self.right_sick_y)
                return res

            try:
                # 加上 bounds 限制搜索范围，单侧降级时也能稳定收敛，不会跑飞
                result = least_squares(
                    residuals, [0.0],
                    loss='huber', f_scale=0.02,
                    bounds=([-max_single_step], [max_single_step])
                )
                if not result.success:
                    self.left_sick_buffer.clear()
                    self.right_sick_buffer.clear()
                    return False
                dyaw = float(result.x[0])
            except Exception as e:
                print(f"[ERROR] least_squares 异常: {e}")
                self.left_sick_buffer.clear()
                self.right_sick_buffer.clear()
                return False
        else:
            self.left_sick_buffer.clear()
            self.right_sick_buffer.clear()
            return False

        # ---------- 3. 阈值保护（bounds 已限，再加一道保险） ----------
        if abs(dyaw) > max_single_step:
            print(f"[WARN] dyaw={math.degrees(dyaw):.2f}° 超过单次限幅，丢弃")
            self.left_sick_buffer.clear()
            self.right_sick_buffer.clear()
            return False

        print(f"[双雷达修正] 解算 dyaw={math.degrees(dyaw):.2f}°, 平滑应用={math.degrees(dyaw * smooth_alpha):.2f}°")

        # ---------- 4. 增量平滑应用（替代原来的暴力覆盖） ----------
        self._sickYawCorrection += dyaw * smooth_alpha
        self.mapToBaseInit = Odom(
            self.mapToBaseInit.x,
            self.mapToBaseInit.y,
            self._baseinitYaw + self._sickYawCorrection
        )
        self._mapToSlamInit = self.mapToBaseInit @ self.laser_to_base.inverse()

        if self.rosBridge is not None:
            self.rosBridge.publish_static_tf(self.map_frame, self.slam_init_frame, self._mapToSlamInit)

        self.left_sick_buffer.clear()
        self.right_sick_buffer.clear()
        return True

    def odom_10ms(self):
        if not self._tf_chain_registered or self.rosBridge is None:
            print(f"[DEBUG] odom_10ms skip: _tf_chain_registered={self._tf_chain_registered}, rosBridge={self.rosBridge is not None}")
            return
        wheel_pose = cast(Odom, self._odomToBase)
        self.rosBridge.publish_dynamic_tf(self.odom_frame, self.base_frame, wheel_pose)
        fused_base = self._mapToSlamInit @ self._slamInitToOdom @ wheel_pose
        self._mapToBase = fused_base
        self.baseLinkOdom.value = fused_base
        self.rosBridge.writeBytes(b'\xA0' + turn_to_bytes([fused_base.x, fused_base.y, fused_base.yaw]))
        odom_raw=Vector3(x=wheel_pose.x, y=wheel_pose.y, z=wheel_pose.yaw)
        odom_msg = Vector3(x=fused_base.x, y=fused_base.y, z=fused_base.yaw)
        self.rosBridge.publish_ros2(BASE_LINK_ODOM_TOPIC, odom_msg)
        self.rosBridge.publish_ros2('/state/odom_raw',odom_raw)

    def slam_100ms(self):
        if not self._tf_chain_registered or self.rosBridge is None:
            return
        try:
            tf_msg = self.rosBridge._tfBuffer.lookup_transform(
                self.slam_odom_frame,
                self.slam_base_frame,
                rclpy.time.Time(),
            )
        except Exception:
            return
        slam_sensor_pose = Odom.from_transform_stamped(tf_msg)
        slam_base_pose = slam_sensor_pose @ self.laser_to_base
        self._slamBaseOdom = slam_base_pose
        self._baseinitodom = self.laser_to_base.inverse() @ slam_sensor_pose @ self.laser_to_base
        self._has_slam_pose = True
        wheel_pose = cast(Odom, self._odomToBase)
        self._slamInitToOdom = slam_base_pose @ wheel_pose.inverse()
        self.rosBridge.publish_static_tf(self.slam_init_frame, self.odom_frame, self._slamInitToOdom)
        self.rosBridge.publish_static_tf(self.map_frame, self.slam_init_frame, self._mapToSlamInit)
        PathVisualInstance.add_point("/state/base_link_path",self.baseLinkOdom.value)

    async def tf_update_loop(self):
        tick_10ms = 0
        loop = asyncio.get_running_loop()
        t_next = loop.time()
        while True:
            assert self._tf_chain_registered, 'TF chain is not registered yet!'
            try:
                if tick_10ms % 10 == 0:
                    self.slam_100ms()
                    self.odom_10ms()
                else:
                    self.odom_10ms()
            except Exception as e:
                print(e)
            tick_10ms = (tick_10ms + 1) % 10
            t_next += 0.01
            await asyncio.sleep(max(0, t_next - loop.time()))

class TFOdin:
    _instance = None  
    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
            cls._instance._is_initialized = False 
        return cls._instance

    def __init__(self):
        if getattr(self, '_is_initialized', False):
            return
        self._is_initialized = True
        self.flag = 0 
        self.baseLinkOdom: AsyncVariable[Odom] = AsyncVariable(Odom(0.0, 0.0, 0.0))
        self.baseLinkOdom.value = Odom(0.0, 0.0, 0.0)
        self.map_frame = 'rc_map'
        self.base_frame = 'base_link'
        self.odin_map_frame = 'map'
        self.odin_odom_frame = 'odom'
        self.odin_base_frame = 'odin1_base_link'
        self._mapToBase = Odom(0.0, 0.0, 0.0)
        self._tf_chain_registered = False
        self._has_slam_pose = False
        self._is_relocalization = False
        self._transSE=SE3(np.array([0.0,0.0,0.0]))
        self.sick_lateral_offset = 0.0
        self.sick_buffer_size = 10
        self.sick_buffer: list[float] = []
        self._sickYawCorrection = 0.0

    def register_tf_chain(self,Base2odin: Odom,Base2sick: Odom,Map2Base: Odom,Trans:SE3):
        self.rosBridge = ros_bridge_module.RosBridgeNodeInstance
        assert Base2odin is not None and Base2sick is not None and Trans is not None, 'TFManager register_tf_chain requires all TFs to be provided!'
        self._odin_to_base = Base2odin.inverse()
        self._sick_to_base = Base2sick.inverse()
        self._map_to_base = Map2Base
        self._transSE=Trans
        assert self.rosBridge is not None, 'RosBridgeNodeInstance is not initialized yet!'
        self._mapToOdinInit = self._map_to_base @ Base2odin
        self._sickYawCorrection = 0.0
        self.rosBridge.publish_static_tf(self.odin_map_frame, self.map_frame, self._transSE.inverse())
        self._tf_chain_registered = True

    def sick(self, sick_y: float):
        self.sick_buffer.append(float(sick_y) + self.sick_lateral_offset)
        if len(self.sick_buffer) > self.sick_buffer_size:
            self.sick_buffer.pop(0)

    def apply_sick_initial_yaw_correction(self) -> bool:
        if not self.sick_buffer:
            return False
        sick_y = sum(self.sick_buffer) / len(self.sick_buffer)
        base_without_prev = Odom(
            self.baseLinkOdom.value.x,
            self.baseLinkOdom.value.y,
            self.baseLinkOdom.value.yaw - self._sickYawCorrection,
        )
        sick_pose = base_without_prev @ self._sick_to_base
        new_yaw_correction = math.atan2(sick_pose.y - sick_y, sick_pose.x)
        nominal_yaw = self._mapToOdinInit.yaw - self._sickYawCorrection
        self._mapToOdinInit = Odom(
            self._mapToOdinInit.x,
            self._mapToOdinInit.y,
            nominal_yaw + new_yaw_correction,
        )
        self._sickYawCorrection = new_yaw_correction
        if self.rosBridge is not None:
            pass
        self.sick_buffer.clear()
        return True

    def sickInitYCorrect(self):
        if not self.sick_buffer:
            return False
        sick_y = sum(self.sick_buffer) / len(self.sick_buffer)
        map2sick_y=6.0-sick_y-0.12
        self._mapToOdinInit = Odom(
            self._mapToOdinInit.x,map2sick_y+self._sick_to_base.y,self._mapToOdinInit.yaw)
        self.sick_buffer.clear()
        return True
        
    def odom_10ms(self):
        assert self._tf_chain_registered, 'TF chain is not registered yet!'
        try:
            tf_map_base_odin=self.rosBridge._tfBuffer.lookup_transform(
                self.odin_map_frame,
                self.odin_base_frame,
                rclpy.time.Time(),
            )
            self._is_relocalization = True
        except Exception:
            self._is_relocalization = False
        if not self._is_relocalization:
            try:
                tf_odom_base_odin = self.rosBridge._tfBuffer.lookup_transform(
                    self.odin_odom_frame,
                    self.odin_base_frame,
                    rclpy.time.Time(),
                )
            except Exception:
                return
        
        if(self._is_relocalization):
            raw_SE3=SE3.from_transform_stamped(tf_map_base_odin)
            ref_SE3=self._transSE@raw_SE3
            map_to_odin = ref_SE3.to_odom()
            baselink = (map_to_odin @ self._odin_to_base)
        else:
            raw_SE3=SE3.from_transform_stamped(tf_odom_base_odin)
            odom_to_base = raw_SE3.to_odom()
            baselink = self._mapToOdinInit @ odom_to_base @ self._odin_to_base
            if(self._mapToOdinInit!=Odom(0.0,0.0,0.0)):
                print(f"mapToOdinInit: x={self._mapToOdinInit.x:.3f}, y={self._mapToOdinInit.y:.3f}, yaw={self._mapToOdinInit.yaw:.3f}")
                
        self.rosBridge.publish_dynamic_tf(self.map_frame, self.base_frame, baselink)
        self.baseLinkOdom.value = baselink
        odom_msg = Vector3(x=baselink.x, y=baselink.y, z=baselink.yaw)
        self.rosBridge.publish_ros2(BASE_LINK_ODOM_TOPIC, odom_msg)
        self.rosBridge.writeBytes(b'\xA0' + turn_to_bytes([baselink.x, baselink.y, baselink.yaw]))

    async def tf_update_loop(self):
        loop = asyncio.get_running_loop()
        t_next = loop.time()
        while True:
            assert self._tf_chain_registered, 'TF chain is not registered yet!'
            self.odom_10ms()
            t_next += 0.01
            await asyncio.sleep(max(0, t_next - loop.time()))

TFManagerInstance = TFManager()
TFOdinInstance=TFOdin()
