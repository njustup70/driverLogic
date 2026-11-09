"""底盘分阶段测试入口。

用 CHASSIS_TEST_MODE 选择测试内容：

  stage0     纯数据链：串口/odom/SICK/SLAM，禁用速度发送
  mpc_calc   纯 MPC 计算：假位姿，无串口、TF
  mpc_live   真实位姿 + mpc_loop(send_to_mcu=False)：只算不发
  mpc_drive  真实位姿 + mpc_loop(send_to_mcu=True)：实车短距离移动

示例：
  CHASSIS_TEST_MODE=mpc_calc python3 -m MainLogic.Main \
      --main-module chassis_test --main-func async_main

只有「换车就要改」的参数开放成环境变量（14 个），其余节奏类数字是下面
带注释的普通常量：

  SERIAL_PORT / SERIAL_BAUDRATE
  SICK2BASE / MAP2BASEINIT / BASE2LASER / SICK_CORRECT_WIDTH   "x,y,yaw"
  POSE_TIMEOUT_S
  MPC_CALC_TARGET / MPC_CALC_REF_SPEED
  MPC_LIVE_DELTA / MPC_LIVE_REF_SPEED                          "dx,dy,dyaw"
  MPC_DRIVE_DELTA / MPC_DRIVE_REF_SPEED / MPC_DRIVE_TIMEOUT_S  "dx,dy,dyaw"
"""

import asyncio
import os
import time

from MainLogic.Lib.odomVec import Odom
from MainLogic.core.tf_manager import TFManagerInstance
from MainLogic.link import globalCallback as gcb
from MainLogic.link import ros_bridge_node as ros_bridge_module
from MainLogic.link.serial_node import start_serial_process


def _env_float(name: str, default: float) -> float:
    """读取浮点环境变量；格式错误时直接报错，避免静默用错测试参数。"""
    raw = os.getenv(name)
    if raw is None or raw.strip() == "":
        return float(default)
    return float(raw)


def _env_int(name: str, default: int) -> int:
    return int(_env_float(name, default))


def _env_odom(name: str, default: Odom) -> Odom:
    """读取 "x,y,yaw" 形式的环境变量（外参或相对位移）。"""
    raw = os.getenv(name)
    if raw is None or raw.strip() == "":
        return default
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != 3:
        raise ValueError(f"{name} 需要 'x,y,yaw' 三个数，实际: {raw!r}")
    return Odom(*(float(p) for p in parts))


MODE = os.getenv("CHASSIS_TEST_MODE", "stage0").strip().lower()   # 测试模式，见文件头

# ----------------- 变量 -----------------
# 串口（与 MCU 通信）
SERIAL_PORT = os.getenv("SERIAL_PORT", "/dev/serial_ch340")       # 串口设备
SERIAL_BAUDRATE = _env_int("SERIAL_BAUDRATE", 921600)             # 波特率

# 底盘外参（单位 m / rad，格式 "x,y,yaw"；默认值是旧车占位）
SICK2BASE = _env_odom("SICK2BASE", Odom(0.0, -0.3511, 0.0))       # sick -> base_link
MAP2BASEINIT = _env_odom("MAP2BASEINIT", Odom(0.0, 0.0, 0.0))     # 上电时 map -> base_link
BASE2LASER = _env_odom("BASE2LASER", Odom(0.10, 0.336, 0.0))      # base_link -> 激光雷达
SICK_CORRECT_WIDTH = _env_float("SICK_CORRECT_WIDTH", 0.0)        # sick 纠偏用的场地宽度，0=不纠偏

# 等待与日志
POSE_TIMEOUT_S = _env_float("POSE_TIMEOUT_S", 10.0)  # 等首个 baseLinkOdom 的超时（s）
STAGE0_PERIOD_S = 2.0                               # stage0 每次打印的间隔（s）
CALC_PRINT_PERIOD_S = 0.1                           # mpc_calc 每次假位姿推进的间隔（s）

# mpc_calc：假位姿，无串口/TF
MPC_CALC_START = Odom(0.0, 0.0, 0.0)                            # 假起点 (x,y,yaw)
MPC_CALC_TARGET = _env_odom("MPC_CALC_TARGET", Odom(1.0, 0.0, 0.0))  # 目标点，需在地图上可达
MPC_CALC_REF_SPEED = _env_float("MPC_CALC_REF_SPEED", 0.3)      # 参考推进速度（m/s）
MPC_CALC_STEP = 0.1                                             # 假位姿每步前移（m）
MPC_CALC_SAMPLES = 11                                           # 假位姿采样次数

# mpc_live：真实位姿，只算不发
MPC_LIVE_DELTA = _env_odom("MPC_LIVE_DELTA", Odom(0.5, 0.0, 0.0))  # 相对位姿 (dx,dy,dyaw)
MPC_LIVE_REF_SPEED = _env_float("MPC_LIVE_REF_SPEED", 0.2)         # 参考速度（m/s）
MPC_LIVE_CTRL_PRINT_S = 0.5    # 控制量打印节流（s）
MPC_LIVE_PRINT_S = 2.0         # 位姿/阶段打印周期（s）

# mpc_drive：实车短距离
MPC_DRIVE_DELTA = _env_odom("MPC_DRIVE_DELTA", Odom(0.5, 0.5, 0.0))  # 相对位姿 (dx,dy,dyaw)
MPC_DRIVE_REF_SPEED = _env_float("MPC_DRIVE_REF_SPEED", 0.2)         # 参考速度（m/s）
MPC_DRIVE_TIMEOUT_S = _env_float("MPC_DRIVE_TIMEOUT_S", 15.0)        # 到点超时（s）
MPC_DRIVE_START_DELAY_S = 0.5  # 启动 mpc_loop 后等它稳定（s）
MPC_DRIVE_SETTLE_S = 0.2       # 停车后等待补 0 速（s）
MPC_DRIVE_AFTER_S = 2.0        # 收尾后保持打印的间隔（s）

gcb._ODOM_LOG_INTERVAL = STAGE0_PERIOD_S   # odom 原始日志节流
gcb._SICK_LOG_INTERVAL = STAGE0_PERIOD_S   # SICK 原始日志节流


def _fmt_odom(value) -> str:
    if value is None:
        return "None"
    return f"({value.x:+.3f},{value.y:+.3f},{value.yaw:+.3f})"


def _fmt_sick(value) -> str:
    return "None" if value is None else f"{value:+.3f}"


def _start_data_chain():
    """启动串口、回调、TFManager；只用于 stage0/mpc_live/mpc_drive。"""
    start_serial_process(serial_port=SERIAL_PORT, baudrate=SERIAL_BAUDRATE)

    bridge = ros_bridge_module.RosBridgeNodeInstance
    assert bridge is not None, "RosBridgeNodeInstance 未初始化"

    bridge.register_serial_sub(gcb.mcu_transmit_callback, 0xAA)  # MCU 上行数据
    bridge.register_serial_sub(gcb.sick_callback, 0xB3)           # SICK 测距

    TFManagerInstance.register_tf_chain(
        SICK2BASE,
        MAP2BASEINIT,
        BASE2LASER,
        SICK_CORRECT_WIDTH,
    )
    asyncio.create_task(TFManagerInstance.tf_update_loop())
    return bridge


async def _wait_for_pose(timeout: float = POSE_TIMEOUT_S) -> bool:
    try:
        await asyncio.wait_for(TFManagerInstance.baseLinkOdom, timeout=timeout)
        return True
    except asyncio.TimeoutError:
        print(f"[chassis_test] 等待 baseLinkOdom 超时（{timeout:.0f}s），先检查串口/odom", flush=True)
        return False


async def run_stage0():
    _start_data_chain()

    print(
        f"[stage0] 数据链已启动：只读 odom/SICK/SLAM，不发速度，每 {STAGE0_PERIOD_S:.0f}s 打印一次",
        flush=True,
    )

    while True:
        odom = TFManagerInstance._odomToBase
        base = TFManagerInstance.baseLinkOdom.value
        has_slam = TFManagerInstance._has_slam_pose
        slam_base = getattr(TFManagerInstance, "_slamBaseOdom", None)
        sick_l = (
            TFManagerInstance.left_sick_buffer[-1]
            if TFManagerInstance.left_sick_buffer
            else None
        )
        sick_r = (
            TFManagerInstance.right_sick_buffer[-1]
            if TFManagerInstance.right_sick_buffer
            else None
        )

        print("=" * 72, flush=True)
        print(f"[STAGE0] odom={_fmt_odom(odom)}", flush=True)
        print(f"         base={_fmt_odom(base)}", flush=True)
        print(f"         slam={has_slam} slam_base={_fmt_odom(slam_base)}", flush=True)
        print(
            f"         sickL={_fmt_sick(sick_l)} sickR={_fmt_sick(sick_r)}",
            flush=True,
        )
        await asyncio.sleep(STAGE0_PERIOD_S)


async def run_mpc_calc():
    """假位姿下验证 MPC 求解，无串口、TF、底盘、雷达。"""
    from MainLogic.core.mpc import MPCPathFollowerInstance

    mpc = MPCPathFollowerInstance
    mpc.path_visualizer = None
    mpc.ref_speed = MPC_CALC_REF_SPEED
    ok = mpc.set_goal(
        MPC_CALC_TARGET.x, MPC_CALC_TARGET.y, MPC_CALC_TARGET.yaw,
        pose=(MPC_CALC_START.x, MPC_CALC_START.y, MPC_CALC_START.yaw),
    )
    if not ok:
        print(
            f"[MPC-CALC] set_goal failed target={_fmt_odom(MPC_CALC_TARGET)}"
            "（地图不可达或缺失）",
            flush=True,
        )
        return

    path_len = 0 if mpc.path is None else len(mpc.path)
    print(
        f"[MPC-CALC] start={_fmt_odom(MPC_CALC_START)} "
        f"target={_fmt_odom(MPC_CALC_TARGET)} "
        f"path={path_len} ref_speed={mpc.ref_speed}",
        flush=True,
    )
    for i in range(MPC_CALC_SAMPLES):
        x = MPC_CALC_START.x + MPC_CALC_STEP * i
        y = MPC_CALC_START.y
        u = mpc.update(x, y, MPC_CALC_START.yaw)
        if u is None:
            print(f"[MPC-CALC] x={x:.2f} y={y:.2f} arrived/stopped phase={mpc.phase}", flush=True)
            break
        print(
            f"[MPC-CALC] x={x:.2f} y={y:.2f} "
            f"u=({u[0]:+.3f},{u[1]:+.3f},{u[2]:+.3f}) phase={mpc.phase}",
            flush=True,
        )
        await asyncio.sleep(CALC_PRINT_PERIOD_S)

    mpc.cancel()
    print("[MPC-CALC] done", flush=True)
    while True:
        await asyncio.sleep(1.0)


async def run_mpc_live():
    """真实位姿 + mpc_loop(False)：只发布控制量，不发串口。"""
    from geometry_msgs.msg import Vector3
    from MainLogic.core.mpc import MPCPathFollowerInstance, mpc_loop

    bridge = _start_data_chain()
    if not await _wait_for_pose():
        return

    last_print = [0.0]

    def on_mpc(msg: Vector3):
        now = time.monotonic()
        if now - last_print[0] < MPC_LIVE_CTRL_PRINT_S:
            return
        last_print[0] = now
        print(
            f"[MPC-LIVE] vx={msg.x:+.3f} vy={msg.y:+.3f} wz={msg.z:+.3f}",
            flush=True,
        )

    bridge.register_ros2_sub("/state/mpc_control", on_mpc, Vector3)
    asyncio.create_task(mpc_loop(send_to_mcu=False))

    current = TFManagerInstance.baseLinkOdom.value
    target = current @ MPC_LIVE_DELTA
    MPCPathFollowerInstance.ref_speed = MPC_LIVE_REF_SPEED
    ok = MPCPathFollowerInstance.set_goal(
        target.x, target.y, target.yaw,
        pose=(current.x, current.y, current.yaw),
    )
    print(
        f"[MPC-LIVE] set_goal ok={ok} target=({target.x:.3f},{target.y:.3f}) "
        f"ref_speed={MPC_LIVE_REF_SPEED}",
        flush=True,
    )

    while True:
        cur = TFManagerInstance.baseLinkOdom.value
        print(
            f"[MPC-LIVE] base={_fmt_odom(cur)} "
            f"phase={MPCPathFollowerInstance.phase} "
            f"following={MPCPathFollowerInstance.is_following}",
            flush=True,
        )
        await asyncio.sleep(MPC_LIVE_PRINT_S)


async def run_mpc_drive():
    """真实位姿 + mpc_loop(True)：实车短距离移动，只用于确认能走。"""
    from MainLogic.app import Move
    from MainLogic.core.mpc import mpc_loop

    _start_data_chain()
    if not await _wait_for_pose():
        return

    print(
        f"[MPC-DRIVE] 实车模式：delta={_fmt_odom(MPC_DRIVE_DELTA)} "
        f"ref_speed={MPC_DRIVE_REF_SPEED} timeout={MPC_DRIVE_TIMEOUT_S}s",
        flush=True,
    )
    task = asyncio.create_task(mpc_loop(send_to_mcu=True))
    try:
        await asyncio.sleep(MPC_DRIVE_START_DELAY_S)
        ok = await Move.mpc_move_relative(
            MPC_DRIVE_DELTA.x,
            MPC_DRIVE_DELTA.y,
            MPC_DRIVE_DELTA.yaw,
            ref_speed=MPC_DRIVE_REF_SPEED,
            timeout=MPC_DRIVE_TIMEOUT_S,
        )
        print(f"[MPC-DRIVE] result={ok}", flush=True)
    finally:
        # 不管正常结束、超时还是异常，都清路径并补一帧 0 速。
        await Move.stop()
        await asyncio.sleep(MPC_DRIVE_SETTLE_S)
        await Move.send_test_speed(0.0, 0.0, 0.0)
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        print("[MPC-DRIVE] final stop sent", flush=True)

    await asyncio.sleep(MPC_DRIVE_AFTER_S)

    while True:
        await asyncio.sleep(MPC_DRIVE_AFTER_S)


async def async_main():
    if MODE == "stage0":
        await run_stage0()
    elif MODE == "mpc_calc":
        await run_mpc_calc()
    elif MODE == "mpc_live":
        await run_mpc_live()
    elif MODE == "mpc_drive":
        await run_mpc_drive()
    else:
        raise ValueError(
            f"未知 CHASSIS_TEST_MODE={MODE!r}；可选：stage0 / mpc_calc / mpc_live / mpc_drive"
        )
