"""底盘动作会话。

把「串口 + 0xAA/0xB3 回调 + TF 链 + mpc_loop」收拢成一个可复用对象，
让 MAIN/ 下的入口只关心「目标 + 动作链」，不接触硬件启动细节。

典型用法::

    motion = ChassisMotion(ChassisConfig.from_env())
    await motion.start(ChassisMode.DRIVE)
    try:
        await motion.move_relative(1.0, 0.0, 0.0, ref_speed=0.2, timeout=15)
    finally:
        await motion.shutdown()

边界：
- 本文件属于动作层，负责会话生命周期；
- 具体动作仍由 ``MainLogic.app.Move`` 实现；
- ``0xBB`` 帧仍由 ``MainLogic.core.mpc.mpc_loop`` 发送，本文件不拼字节。
"""

from __future__ import annotations

import asyncio
import os
import time
from dataclasses import dataclass, field
from enum import Enum

from geometry_msgs.msg import Vector3

from MainLogic.Lib.odomVec import Odom
from MainLogic.app import Move
from MainLogic.core import mpc as mpc_module
from MainLogic.core.mpc import (
    MPCPathFollowerInstance,
    STATE_MPC_CONTROL_TOPIC,
    mpc_loop,
)
from MainLogic.core.tf_manager import TFManagerInstance
from MainLogic.link import globalCallback as gcb
from MainLogic.link import ros_bridge_node as ros_bridge_module
from MainLogic.link.serial_node import start_serial_process

DEFAULT_SERIAL_PORT = "/dev/serial_ch340"
DEFAULT_BAUDRATE = 921600
DEFAULT_POSE_TIMEOUT_S = 10.0
DEFAULT_LOG_INTERVAL_S = 2.0


def _env_float(name: str, default: float) -> float:
    raw = os.getenv(name)
    if raw is None or raw.strip() == "":
        return float(default)
    return float(raw)


def _env_int(name: str, default: int) -> int:
    return int(_env_float(name, default))


def _env_odom(name: str, default: Odom) -> Odom:
    raw = os.getenv(name)
    if raw is None or raw.strip() == "":
        return default
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != 3:
        raise ValueError(f"{name} 需要 'x,y,yaw' 三个数，实际: {raw!r}")
    return Odom(*(float(p) for p in parts))


@dataclass
class ChassisConfig:
    """换车/换场地时需要调整的硬件与融合参数。"""

    serial_port: str = DEFAULT_SERIAL_PORT
    baudrate: int = DEFAULT_BAUDRATE
    sick2base: Odom = field(default_factory=lambda: Odom(0.0, -0.3511, 0.0))
    map2base_init: Odom = field(default_factory=lambda: Odom(0.0, 0.0, 0.0))
    base2laser: Odom = field(default_factory=lambda: Odom(0.10, 0.336, 0.0))
    sick_correct_width: float = 0.0
    pose_timeout_s: float = DEFAULT_POSE_TIMEOUT_S
    odom_log_interval_s: float = DEFAULT_LOG_INTERVAL_S
    sick_log_interval_s: float = DEFAULT_LOG_INTERVAL_S

    @classmethod
    def from_env(cls) -> "ChassisConfig":
        return cls(
            serial_port=os.getenv("SERIAL_PORT") or DEFAULT_SERIAL_PORT,
            baudrate=_env_int("SERIAL_BAUDRATE", DEFAULT_BAUDRATE),
            sick2base=_env_odom("SICK2BASE", Odom(0.0, -0.3511, 0.0)),
            map2base_init=_env_odom("MAP2BASEINIT", Odom(0.0, 0.0, 0.0)),
            base2laser=_env_odom("BASE2LASER", Odom(0.10, 0.336, 0.0)),
            sick_correct_width=_env_float("SICK_CORRECT_WIDTH", 0.0),
            pose_timeout_s=_env_float("POSE_TIMEOUT_S", DEFAULT_POSE_TIMEOUT_S),
            odom_log_interval_s=_env_float("ODOM_LOG_INTERVAL_S", DEFAULT_LOG_INTERVAL_S),
            sick_log_interval_s=_env_float("SICK_LOG_INTERVAL_S", DEFAULT_LOG_INTERVAL_S),
        )


class ChassisMode(str, Enum):
    """会话模式。"""

    MONITOR = "monitor"    # 只收数据，不发控制
    DRY_RUN = "dry_run"    # 起 mpc_loop(False)，只发布控制量
    DRIVE = "drive"        # 起 mpc_loop(True)，实车执行动作


@dataclass
class ChassisSnapshot:
    """底盘会话的只读快照，供诊断/上层查询。"""

    pose: Odom
    wheel: Odom
    has_slam: bool
    slam_base: Odom | None
    sick_left: float | None
    sick_right: float | None
    phase: str
    following: bool
    control: tuple[float, float, float] | None


class ChassisMotion:
    """底盘会话：启动数据链、管理 mpc_loop、提供动作 API。"""

    def __init__(self, config: ChassisConfig):
        self.config = config
        self.mode: ChassisMode | None = None
        self._started = False
        self._mpc_task: asyncio.Task | None = None
        self._tf_task: asyncio.Task | None = None
        self._orig_odom = None
        self._odom_count = 0
        self._control: tuple[float, float, float] | None = None

    @property
    def started(self) -> bool:
        return self._started

    @property
    def control(self) -> tuple[float, float, float] | None:
        return self._control

    async def start(self, mode: ChassisMode) -> bool:
        """启动会话；成功返回 True。重复调用相同 mode 幂等。"""
        if self._started:
            if self.mode != mode:
                raise RuntimeError(f"ChassisMotion 已以 {self.mode} 启动，不能切到 {mode}")
            return True

        bridge = ros_bridge_module.RosBridgeNodeInstance
        if bridge is None:
            print("[ChassisMotion] RosBridgeNodeInstance 未初始化", flush=True)
            return False

        self.mode = mode
        gcb._ODOM_LOG_INTERVAL = self.config.odom_log_interval_s
        gcb._SICK_LOG_INTERVAL = self.config.sick_log_interval_s

        # 统计真实 odom 帧：只 await baseLinkOdom 会在没有 odom 时立刻拿到静态位姿。
        self._odom_count = 0
        self._orig_odom = TFManagerInstance.odom

        def _count_odom(x, y, yaw):
            self._odom_count += 1
            self._orig_odom(x, y, yaw)

        TFManagerInstance.odom = _count_odom

        start_serial_process(
            serial_port=self.config.serial_port,
            baudrate=self.config.baudrate,
        )
        bridge.register_serial_sub(gcb.mcu_transmit_callback, gcb.SERIAL_CODE_ODOM)
        bridge.register_serial_sub(gcb.sick_callback, gcb.SERIAL_CODE_SICK)

        TFManagerInstance.register_tf_chain(
            self.config.sick2base,
            self.config.map2base_init,
            self.config.base2laser,
            self.config.sick_correct_width,
        )
        self._tf_task = asyncio.create_task(TFManagerInstance.tf_update_loop())

        if not await self._wait_for_odom(self.config.pose_timeout_s):
            print(
                f"[ChassisMotion] {self.config.pose_timeout_s:.1f}s 内未收到 odom，未启动控制",
                flush=True,
            )
            await self.shutdown()
            return False

        if mode in (ChassisMode.DRY_RUN, ChassisMode.DRIVE):
            bridge.register_ros2_sub(STATE_MPC_CONTROL_TOPIC, self._on_control, Vector3)
            self._mpc_task = asyncio.create_task(
                mpc_loop(send_to_mcu=(mode == ChassisMode.DRIVE))
            )

        self._started = True
        return True

    async def stop(self) -> None:
        """停止当前动作并补 0 速；会话保留，可继续下一个动作。"""
        if not self._started:
            return
        if self.mode in (ChassisMode.DRY_RUN, ChassisMode.DRIVE):
            await Move.stop()
            await asyncio.sleep(0.2)
        if self.mode == ChassisMode.DRIVE:
            await Move.send_test_speed(0.0, 0.0, 0.0)

    async def shutdown(self) -> None:
        """停止动作、取消后台任务、终止串口子进程。可重复调用。"""
        try:
            await self.stop()
        except Exception as exc:
            print(f"[ChassisMotion] stop 失败: {exc!r}", flush=True)
        finally:
            tasks = [t for t in (self._mpc_task, self._tf_task) if t is not None]
            for task in tasks:
                task.cancel()
            if tasks:
                await asyncio.gather(*tasks, return_exceptions=True)
            self._mpc_task = None
            self._tf_task = None

            if self._orig_odom is not None:
                TFManagerInstance.odom = self._orig_odom
                self._orig_odom = None

            try:
                from MainLogic.link import serial_node as serial_module
                if serial_module.SerialProcess is not None:
                    serial_module.SerialProcess.terminate()
                    serial_module.SerialProcess.join(1.0)
                    serial_module.SerialProcess = None
            except Exception as exc:
                print(f"[ChassisMotion] 终止串口子进程失败: {exc!r}", flush=True)

            self._started = False
            self.mode = None
            self._control = None

    async def move_to_point(
        self,
        target,
        ref_speed: float = Move.DEFAULT_REF_SPEED,
        min_distance: float = Move.DEFAULT_MIN_DISTANCE,
        timeout: float = Move.DEFAULT_TIMEOUT_S,
    ) -> bool:
        self._require_mode(ChassisMode.DRIVE, "move_to_point")
        return await Move.mpc_move_to_point(
            target,
            ref_speed=ref_speed,
            min_distance=min_distance,
            timeout=timeout,
        )

    async def move_relative(
        self,
        dx: float,
        dy: float,
        dyaw: float = 0.0,
        ref_speed: float = Move.DEFAULT_REF_SPEED,
        min_distance: float = Move.DEFAULT_MIN_DISTANCE,
        timeout: float = Move.DEFAULT_TIMEOUT_S,
    ) -> bool:
        self._require_mode(ChassisMode.DRIVE, "move_relative")
        return await Move.mpc_move_relative(
            dx,
            dy,
            dyaw,
            ref_speed=ref_speed,
            min_distance=min_distance,
            timeout=timeout,
        )

    async def move_by_path(
        self,
        points,
        yaw: float,
        ref_speed: float = Move.DEFAULT_REF_SPEED,
        min_distance: float = Move.DEFAULT_MIN_DISTANCE,
        timeout: float = 30.0,
    ) -> bool:
        self._require_mode(ChassisMode.DRIVE, "move_by_path")
        return await Move.mpc_by_path_move(
            points,
            yaw,
            ref_speed=ref_speed,
            min_distance=min_distance,
            timeout=timeout,
        )

    async def set_target(
        self,
        x: float,
        y: float,
        yaw: float = 0.0,
        *,
        ref_speed: float = Move.DEFAULT_REF_SPEED,
    ) -> bool:
        """只设目标、不等待；供 DRY_RUN/诊断观察控制量。"""
        if not self._started:
            print("[ChassisMotion] 会话未启动，无法 set_target", flush=True)
            return False
        current = TFManagerInstance.baseLinkOdom.value
        MPCPathFollowerInstance.ref_speed = float(ref_speed)
        return bool(
            MPCPathFollowerInstance.set_goal(
                float(x),
                float(y),
                float(yaw),
                pose=(current.x, current.y, current.yaw),
            )
        )

    async def send_test_speed(self, vx: float, vy: float, wz: float) -> None:
        if not self._started:
            print("[ChassisMotion] 会话未启动，无法发测试速度", flush=True)
            return
        await Move.send_test_speed(vx, vy, wz)

    def snapshot(self) -> ChassisSnapshot:
        """读取当前位姿/融合/雷达/阶段，不触发 MPC 构造。"""
        follower = mpc_module.peek_mpc_follower()
        has_slam = bool(TFManagerInstance._has_slam_pose)
        return ChassisSnapshot(
            pose=TFManagerInstance.baseLinkOdom.value,
            wheel=TFManagerInstance._odomToBase,
            has_slam=has_slam,
            slam_base=getattr(TFManagerInstance, "_slamBaseOdom", None) if has_slam else None,
            sick_left=(
                TFManagerInstance.left_sick_buffer[-1]
                if TFManagerInstance.left_sick_buffer
                else None
            ),
            sick_right=(
                TFManagerInstance.right_sick_buffer[-1]
                if TFManagerInstance.right_sick_buffer
                else None
            ),
            phase=follower.phase if follower is not None else "IDLE",
            following=bool(follower is not None and follower.is_following),
            control=self._control,
        )

    def _on_control(self, msg: Vector3) -> None:
        self._control = (float(msg.x), float(msg.y), float(msg.z))

    async def _wait_for_odom(self, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._odom_count >= 3:
                return True
            await asyncio.sleep(0.05)
        return False

    def _require_mode(self, mode: ChassisMode, action: str) -> None:
        if not self._started:
            raise RuntimeError(f"ChassisMotion 未启动，不能执行 {action}")
        if self.mode != mode:
            raise RuntimeError(
                f"ChassisMotion 当前模式 {self.mode}，{action} 需要 {mode}"
            )
