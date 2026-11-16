import asyncio
import os

from MainLogic.Lib.odomVec import Odom

"""底盘测试入口（薄入口）。

两种模式：

  mpc_calc   纯 MPC 计算：假位姿，无串口、TF（纯逻辑测试）
  mpc_drive  真实位姿：只发目标 + 动作链，底盘移动

示例：

  CHASSIS_TEST_MODE=mpc_calc python3 -m MainLogic.Main \
      --main-module chassis_test --main-func async_main

  CHASSIS_TEST_MODE=mpc_drive MPC_DRIVE_DELTA=1,0,0 MPC_DRIVE_REF_SPEED=0.2 \
      python3 -m MainLogic.Main --main-module chassis_test --main-func async_main

硬件参数在 MainLogic.app.ChassisMotion.ChassisConfig，可用同名环境变量覆盖：
  SERIAL_PORT / SERIAL_BAUDRATE
  SICK2BASE / MAP2BASEINIT / BASE2LASER / SICK_CORRECT_WIDTH
  POSE_TIMEOUT_S / ODOM_LOG_INTERVAL_S / SICK_LOG_INTERVAL_S
"""

import asyncio
import os

from MainLogic.Lib.odomVec import Odom
from MainLogic.app.ChassisMotion import ChassisConfig, ChassisMode, ChassisMotion


def _env_float(name: str, default: float) -> float:
    raw = os.getenv(name)
    if raw is None or raw.strip() == "":
        return float(default)
    return float(raw)


def _env_odom(name: str, default: Odom) -> Odom:
    """读取 "x,y,yaw" 形式的环境变量（测试目标/相对位移）。"""
    raw = os.getenv(name)
    if raw is None or raw.strip() == "":
        return default
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != 3:
        raise ValueError(f"{name} 需要 'x,y,yaw' 三个数，实际: {raw!r}")
    return Odom(*(float(p) for p in parts))


MODE = os.getenv("CHASSIS_TEST_MODE", "mpc_calc").strip().lower()

# 纯逻辑测试：假位姿，无串口/TF
MPC_CALC_START = Odom(0.0, 0.0, 0.0)
MPC_CALC_TARGET = _env_odom("MPC_CALC_TARGET", Odom(0.0, 1.0, 0.0))  # rc2027 上 (0,1) 可达
MPC_CALC_REF_SPEED = _env_float("MPC_CALC_REF_SPEED", 0.3)
MPC_CALC_STEP = 0.1
MPC_CALC_SAMPLES = 11
CALC_PRINT_PERIOD_S = 0.1

# 实车：目标 + 动作链
MPC_DRIVE_DELTA = _env_odom("MPC_DRIVE_DELTA", Odom(0.5, 0.0, 0.0))
MPC_DRIVE_REF_SPEED = _env_float("MPC_DRIVE_REF_SPEED", 0.2)
MPC_DRIVE_TIMEOUT_S = _env_float("MPC_DRIVE_TIMEOUT_S", 15.0)


def _fmt_odom(value) -> str:
    return f"({value.x:+.3f},{value.y:+.3f},{value.yaw:+.3f})"


async def run_mpc_calc():
    """假位姿下验证 MPC 求解；无串口、TF、底盘、雷达。"""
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


async def run_mpc_drive():
    """实车：只发目标 + 动作链，让底盘移动。"""
    motion = ChassisMotion(ChassisConfig.from_env())
    if not await motion.start(ChassisMode.DRIVE):
        return

    print(
        f"[MPC-DRIVE] delta={_fmt_odom(MPC_DRIVE_DELTA)} "
        f"ref_speed={MPC_DRIVE_REF_SPEED} timeout={MPC_DRIVE_TIMEOUT_S}s",
        flush=True,
    )
    try:
        ok = await motion.move_relative(
            MPC_DRIVE_DELTA.x,
            MPC_DRIVE_DELTA.y,
            MPC_DRIVE_DELTA.yaw,
            ref_speed=MPC_DRIVE_REF_SPEED,
            timeout=MPC_DRIVE_TIMEOUT_S,
        )
        print(f"[MPC-DRIVE] result={ok}", flush=True)
    finally:
        await motion.shutdown()
        print("[MPC-DRIVE] shutdown done", flush=True)

# 动作序列解析
def _env_sequence(name: str, default):
    raw = os.getenv(name, "").strip()
    if not raw:
        return [default]

    result = []
    for part in raw.split(";"):
        values = [float(v.strip()) for v in part.split(",")]
        if len(values) != 3:
            raise ValueError(
                f"{name} 每段必须是 'x,y,yaw'，实际: {part!r}"
            )
        result.append(Odom(*values))
    return result

MPC_DRIVE_SEQUENCE = _env_sequence("MPC_DRIVE_SEQUENCE", MPC_DRIVE_DELTA)

async def run_mpc_sequence():
    """底盘移动序列: 单次顺序执行多段相对移动"""
    motion = ChassisMotion(ChassisConfig.from_env())
    if not await motion.start(ChassisMode.DRIVE):
        return

    print(
        f"[MPC-SEQ] segments={len(MPC_DRIVE_SEQUENCE)} "
        f"ref_speed={MPC_DRIVE_REF_SPEED} "
        f"timeout={MPC_DRIVE_TIMEOUT_S}s",
        flush=True,
    )

    try:
        for i, seg in enumerate(MPC_DRIVE_SEQUENCE, 1):
            print(
                f"[MPC-SEQ] {i}/{len(MPC_DRIVE_SEQUENCE)} "
                f"delta=({seg.x:+.3f},{seg.y:+.3f},{seg.yaw:+.3f})",
                flush=True,
            )

            ok = await motion.move_relative(
                seg.x,
                seg.y,
                seg.yaw,
                ref_speed=MPC_DRIVE_REF_SPEED,
                min_distance=0.01,
                timeout=MPC_DRIVE_TIMEOUT_S,
            )

            print(f"[MPC-SEQ] {i}/{len(MPC_DRIVE_SEQUENCE)} result={ok}",
                  flush=True)

            if not ok:
                print("[MPC-SEQ] 有一段失败，停止后续动作", flush=True)
                break

    finally:
        await motion.shutdown()
        print("[MPC-SEQ] shutdown done", flush=True)

async def async_main():
    if MODE == "mpc_calc":
        await run_mpc_calc()
    elif MODE == "mpc_drive":
        await run_mpc_drive()
    elif MODE == "mpc_sequence":
        await run_mpc_sequence()
    else:
        raise ValueError(f"未知 CHASSIS_TEST_MODE={MODE!r}；可选：mpc_calc / mpc_drive / mpc_sequence")
