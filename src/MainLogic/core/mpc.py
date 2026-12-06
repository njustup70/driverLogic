"""MPC 接口/适配层。

在 ``mpc_lib.nav.Navigation`` 之上补三件事：
1. 保留 MainLogic 侧稳定的 ``MPCPathFollower`` / ``MPCPathFollowerInstance`` 名字；
2. 注入 MainLogic 的路径可视化；
3. 提供依赖 ROS/TF/串口的 ``mpc_loop``（含 0xBB 速度帧转发）。

mpc_lib 只做计算，不碰 ROS / 串口；控制量必须由本文件转给下位机。
"""

import asyncio
import math
import os
from pathlib import Path

import numpy as np
from geometry_msgs.msg import Twist, Vector3

import mpc_lib.nav as _nav_pkg
from mpc_lib.nav import ALIGN, ARRIVED, TRACK, Navigation as _Navigation
from MainLogic.link import ros_bridge_node as ros_bridge_module
from MainLogic.link.bytes import turn_to_bytes

STATE_MPC_CONTROL_TOPIC = '/state/mpc_control'
CMD_VEL_TOPIC = '/cmd_vel'

# 整车平移速度上限。MPC 库内部仍允许更大的 u，接口层统一做安全限幅。
MAX_LINEAR_SPEED = 0.5
# 自转角速度上限，与 mpc_lib 的 rotate_max 默认值保持一致。
MAX_ANGULAR_SPEED = 1.2
# MPC 控制周期值
DEFAULT_MPC_DT = 0.01

# 需要持续输出控制的阶段；IDLE / ARRIVED 视为已停止。
_FOLLOWING_PHASES = frozenset((TRACK, ALIGN))

# mpc_lib 包目录：用它定位默认地图，避免依赖启动时的 CWD。
_MPC_LIB_DIR = Path(_nav_pkg.__file__).resolve().parents[1]
DEFAULT_MAP_YAML = _MPC_LIB_DIR / 'maps' / 'debug_empty_10m.yaml' # 地图配置


def resolve_map_yaml(path_like: str | os.PathLike[str]) -> str:
    """将相对地图路径解析成绝对路径，并检查文件存在。"""
    p = Path(path_like).expanduser()
    if not p.is_absolute():
        p = _MPC_LIB_DIR / p
    p = p.resolve()
    if not p.is_file():
        raise FileNotFoundError(f'[MPC] map not found: {p}')
    return str(p)


def limit_linear_speed(vx: float, vy: float, max_linear: float = MAX_LINEAR_SPEED):
    """按合速度限幅，保证 sqrt(vx^2 + vy^2) <= max_linear。"""
    norm = float(np.hypot(vx, vy))
    if norm > max_linear and norm > 1e-9:
        scale = max_linear / norm
        return vx * scale, vy * scale
    return vx, vy


def limit_control(u) -> np.ndarray:
    """对 MPC 输出做整车安全限幅（平移按合速度，自转按绝对值）"""
    vx, vy = limit_linear_speed(float(u[0]), float(u[1]))
    wz = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, float(u[2])))
    return np.asarray([vx, vy, wz])


class MPCPathFollower(_Navigation):
    """MainLogic 侧的 MPC 适配器"""

    def __init__(self, map_yaml=DEFAULT_MAP_YAML, *, mpc_dt=DEFAULT_MPC_DT, **kwargs):
        super().__init__(resolve_map_yaml(map_yaml), mpc_dt=mpc_dt, **kwargs)
        self.dt = float(mpc_dt)          # 供 mpc_loop 睡眠
        self.path_visualizer = self._publish_target_path

    @property
    def is_following(self) -> bool:
        """TRACK / ALIGN 期间为 True；IDLE / ARRIVED 为 False"""
        return self.phase in _FOLLOWING_PHASES

    def set_goal(self, x, y, yaw=0.0, pose=None) -> bool:
        """规划到目标；起终点重合时退化为原地朝向对齐。

        mpc_lib 在「起点终点落在同一格」时返回单点路径，SplinePlanner 无法
        拟合会抛 ValueError，这里捕获并兜底，避免异常传给调用方。
        """
        try:
            ok = super().set_goal(x, y, yaw, pose=pose)
        except ValueError:
            cur = pose if pose is not None else self._last_pose
            if cur is None:
                raise
            x, y, yaw = float(x), float(y), float(yaw)
            if math.hypot(x - cur[0], y - cur[1]) < 1e-6:
                # 已经在目标点上，只差朝向：直接进入 ALIGN 自转
                self._goal = (x, y, yaw)
                self._path = np.array([[x, y]])
                self._phase = ALIGN
                self.mpc.following = False
            else:
                pts = np.array([[cur[0], cur[1]], [x, y]])
                self.mpc.set_path(pts, target_yaw=yaw, ref_speed=self.ref_speed)
                self._goal, self._path, self._phase = (x, y, yaw), pts, TRACK
            ok = True

        if ok:
            self._safe_visualize(self.path)
        return ok

    def cancel(self):
        super().cancel()
        self._safe_visualize(None)

    def _safe_visualize(self, path):
        if not callable(self.path_visualizer):
            return
        try:
            self.path_visualizer(path if path is not None else np.empty((0, 2)))
        except Exception as exc:
            print(f"[MPC] path visual skipped: {exc}")

    @staticmethod
    def _publish_target_path(path_points) -> None:
        try:
            from MainLogic.tools.Visual import PathVisualInstance
            PathVisualInstance.publish_points("/state/target_path", path_points)
        except Exception as exc:
            print(f"[MPC] path visual skipped: {exc}")


def create_mpc_follower(map_yaml: str | os.PathLike[str] = DEFAULT_MAP_YAML,
                        **kwargs) -> MPCPathFollower:
    return MPCPathFollower(map_yaml=map_yaml, **kwargs)


MAP_YAML = os.environ.get('MAINLOGIC_MPC_MAP_YAML', DEFAULT_MAP_YAML)

# 惰性单例：第一次真正用到时才构造（acados 编译约 1 s+）
_MPC_INSTANCE: MPCPathFollower | None = None


def get_mpc_follower() -> MPCPathFollower:
    """返回全局唯一的跟随器；首次调用时才构造，import 不构造"""
    global _MPC_INSTANCE
    if _MPC_INSTANCE is None:
        _MPC_INSTANCE = create_mpc_follower(MAP_YAML)
    return _MPC_INSTANCE


def peek_mpc_follower() -> MPCPathFollower | None:
    """返回已创建的跟随器；未创建时返回 None，不会触发构造。

    供状态读取/诊断使用（stage0 不应该因为看一眼 phase 就编译 acados）。
    """
    return _MPC_INSTANCE


class _LazyFollowerProxy:
    """ MPCPathFollowerInstance 惰性代理。

    Move / chassis_test 仍按旧名字使用 ``MPCPathFollowerInstance``；这里保留
    该名字，但把属性访问转发到唯一实例，避免：
    1. import 阶段就编译 acados；
    2. 出现两个跟随器（Move 设目标、mpc_loop 跟另一个）
    """

    def __getattr__(self, name):
        if name.startswith('__') and name.endswith('__'):
            raise AttributeError(name)
        return getattr(get_mpc_follower(), name)

    def __setattr__(self, name, value):
        setattr(get_mpc_follower(), name, value)


MPCPathFollowerInstance = _LazyFollowerProxy()


def _odom_xyz(current_odom):
    """TF 位姿格式转换 -> (x, y, yaw)"""
    p = np.asarray(current_odom).reshape(-1)
    return float(p[0]), float(p[1]), float(p[2])


async def mpc_loop(send_to_mcu: bool = False):
    """MPC 跟随循环"""
    from MainLogic.core.tf_manager import TFManagerInstance
    serial_cmd_prefix = b'\xBB'
    zero_frame = serial_cmd_prefix + turn_to_bytes([0.0, 0.0, 0.0])
    ros_bridge = None

    try:
        follower = get_mpc_follower()
    except Exception as exc:
        print(f"[MPC] init failed: {exc!r}")
        return

    dt = follower.dt
    period = max(float(dt), 1e-3)
    loop = asyncio.get_running_loop()
    next_tick = loop.time()

    def _stop_frame():
        if send_to_mcu and ros_bridge is not None:
            ros_bridge.writeBytes(zero_frame)

    async def _wait_next_tick():
        """固定周期补偿：把 update/发布的耗时算进等待时间。"""
        nonlocal next_tick
        now = loop.time()
        delay = next_tick - now
        if delay > 0:
            await asyncio.sleep(delay)
        else:
            # 如果已经落后超过一个周期，直接重新对齐，避免补帧突发。
            if -delay > period:
                next_tick = now
            await asyncio.sleep(0)

    try:
        while True:
            next_tick += period
            ros_bridge = ros_bridge_module.RosBridgeNodeInstance
            if ros_bridge is None:
                await _wait_next_tick()
                continue

            # TF 链没注册时 baseLinkOdom 还是 (0,0,0)，规划会从地图中心起步
            if not getattr(TFManagerInstance, '_tf_chain_registered', False):
                _stop_frame()
                await _wait_next_tick()
                continue

            try:
                x, y, yaw = _odom_xyz(TFManagerInstance.baseLinkOdom.value)
                u = follower.update(x, y, yaw)
            except Exception as exc:
                print(f"[MPC] step failed: {exc!r}; stop")
                follower.cancel()
                _stop_frame()
                await _wait_next_tick()
                continue

            if not follower.is_following or u is None:
                _stop_frame()
                await _wait_next_tick()
                continue

            u = limit_control(u)

            state_msg = Vector3(x=float(u[0]), y=float(u[1]), z=float(u[2]))
            ros_bridge.publish_ros2(STATE_MPC_CONTROL_TOPIC, state_msg)

            cmd_msg = Twist()
            cmd_msg.linear.x = float(u[0])
            cmd_msg.linear.y = float(u[1])
            cmd_msg.angular.z = float(u[2])
            ros_bridge.publish_ros2(CMD_VEL_TOPIC, cmd_msg)

            if send_to_mcu:
                ros_bridge.writeBytes(
                    serial_cmd_prefix
                    + turn_to_bytes([float(u[0]), float(u[1]), float(u[2])])
                )
            await _wait_next_tick()

    finally:
        # 任务被取消 / 进程退出时，尽量补一帧 0 速，避免 MCU 保持最后速度。
        if send_to_mcu and ros_bridge is not None:
            try:
                ros_bridge.writeBytes(zero_frame)
            except Exception as exc:
                print(f"[MPC] final zero frame failed: {exc!r}")
