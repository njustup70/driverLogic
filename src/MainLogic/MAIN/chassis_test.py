"""底盘测试入口：只保留测试配置和异步调用。

模式：
  mpc_calc     纯 MPC 计算，无串口/底盘
  async_drive  实车异步：位姿 await、移动、可选零速命令并发

具体的并发循环、watchdog 和任务清理在 ChassisMotion.run_async_test() 内，
本文件不展开移动/位姿实现。
"""

import asyncio
import os

from MainLogic.Lib.odomVec import Odom


def _env_float(name: str, default: float) -> float:
    raw = os.getenv(name)
    if raw is None or raw.strip() == "":
        return float(default)
    return float(raw)


def _env_odom(name: str, default: Odom) -> Odom:
    raw = os.getenv(name)
    if raw is None or raw.strip() == "":
        return default
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != 3:
        raise ValueError(f"{name} 需要 'x,y,yaw' 三个数，实际: {raw!r}")
    return Odom(*(float(p) for p in parts))


def _fmt_odom(value) -> str:
    return f"({value.x:+.3f},{value.y:+.3f},{value.yaw:+.3f})"


MODE = os.getenv("CHASSIS_TEST_MODE", "mpc_calc").strip().lower()

MPC_CALC_START = Odom(0.0, 0.0, 0.0)
MPC_CALC_TARGET = _env_odom("MPC_CALC_TARGET", Odom(0.0, 1.0, 0.0))
MPC_CALC_REF_SPEED = _env_float("MPC_CALC_REF_SPEED", 0.3)
MPC_CALC_STEP = 0.1
MPC_CALC_SAMPLES = 11
CALC_PRINT_PERIOD_S = 0.1

ASYNC_DRIVE_DELTA = _env_odom("ASYNC_DRIVE_DELTA", Odom(0.5, 0.0, 0.0))
ASYNC_DRIVE_REF_SPEED = _env_float("ASYNC_DRIVE_REF_SPEED", 0.2)
ASYNC_DRIVE_DURATION = _env_float("ASYNC_DRIVE_DURATION", 15.0)
ASYNC_DRIVE_TIMEOUT = _env_float("ASYNC_DRIVE_TIMEOUT", 15.0)
ASYNC_DRIVE_CONTROL_HZ = _env_float("ASYNC_DRIVE_CONTROL_HZ", 0.0)


async def run_mpc_calc():
    """假位姿下验证 MPC 求解；无串口、TF、底盘。"""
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
            f"[MPC-CALC] set_goal failed target={_fmt_odom(MPC_CALC_TARGET)}",
            flush=True,
        )
        return

    path_len = 0 if mpc.path is None else len(mpc.path)
    print(
        f"[MPC-CALC] start={_fmt_odom(MPC_CALC_START)} "
        f"target={_fmt_odom(MPC_CALC_TARGET)} path={path_len}",
        flush=True,
    )
    for i in range(MPC_CALC_SAMPLES):
        x = MPC_CALC_START.x + MPC_CALC_STEP * i
        y = MPC_CALC_START.y
        u = mpc.update(x, y, MPC_CALC_START.yaw)
        if u is None:
            print(
                f"[MPC-CALC] x={x:.2f} y={y:.2f} "
                f"arrived/stopped phase={mpc.phase}",
                flush=True,
            )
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


async def async_main():
    if MODE == "mpc_calc":
        await run_mpc_calc()
        return

    if MODE != "async_drive":
        raise ValueError(
            f"未知 CHASSIS_TEST_MODE={MODE!r}；可选：mpc_calc / async_drive"
        )

    from MainLogic.app.ChassisMotion import ChassisConfig, ChassisMode, ChassisMotion

    motion = ChassisMotion(ChassisConfig.from_env())
    if not await motion.start(ChassisMode.DRIVE):
        return

    print(
        f"[ASYNC-DRIVE] delta={_fmt_odom(ASYNC_DRIVE_DELTA)} "
        f"duration={ASYNC_DRIVE_DURATION:.1f}s "
        f"control_hz={ASYNC_DRIVE_CONTROL_HZ:.1f}",
        flush=True,
    )
    try:
        stats = await motion.run_async_test(
            ASYNC_DRIVE_DELTA.x,
            ASYNC_DRIVE_DELTA.y,
            ASYNC_DRIVE_DELTA.yaw,
            duration=ASYNC_DRIVE_DURATION,
            control_hz=ASYNC_DRIVE_CONTROL_HZ,
            ref_speed=ASYNC_DRIVE_REF_SPEED,
            timeout=ASYNC_DRIVE_TIMEOUT,
        )
        last = stats.get("last_pose")
        last_text = _fmt_odom(last) if last is not None else "none"
        print(
            f"[ASYNC-DRIVE] awaits={stats.get('awaits', 0)} "
            f"timeouts={stats.get('timeouts', 0)} "
            f"commands={stats.get('commands', 0)} "
            f"last_pose={last_text}",
            flush=True,
        )
    finally:
        await motion.shutdown()
        print("[ASYNC-DRIVE] shutdown done", flush=True)
