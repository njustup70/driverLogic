"""纯定位相对移动测试：不用 MPC/导航，直接发 0xBB 速度帧。

目标点是相对“起步位姿”的 (x, y, yaw)，而不是地图绝对坐标。
适合确认上位机定位、串口、下位机速度执行链路。

环境变量：
  RAW_MOVE_X             相对向前，默认 2.0 m
  RAW_MOVE_Y             相对向左，默认 0.5 m
  RAW_MOVE_YAW           相对转角，默认 0 rad
  RAW_MOVE_SPEED         最大平移速度，默认 0.20 m/s
  RAW_MOVE_YAW_SPEED     最大角速度，默认 0.40 rad/s
  RAW_MOVE_GAIN          平移比例增益，默认 1.5
  RAW_MOVE_YAW_GAIN      角速度比例增益，默认 1.5
  RAW_MOVE_POSITION_TOL  到位位置容差，默认 0.03 m
  RAW_MOVE_YAW_TOL       到位角度容差，默认 0.03 rad
  RAW_MOVE_TIMEOUT       总超时，默认 30 s
  RAW_MOVE_HZ            控制发送频率，默认 50 Hz
  SERIAL_PORT            串口，默认 /dev/serial_ch340
"""

import asyncio
import math
import os
import time

from MainLogic.Lib.odomVec import Odom
from MainLogic.app.ChassisMotion import ChassisConfig, ChassisMode, ChassisMotion


def _env_float(name: str, default: float) -> float:
    raw = os.getenv(name)
    if raw is None or raw.strip() == '':
        return float(default)
    return float(raw)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _fmt(o: Odom) -> str:
    return f'({o.x:+.3f},{o.y:+.3f},{o.yaw:+.3f})'


async def async_main() -> None:
    dx = _env_float('RAW_MOVE_X', 0.0)
    dy = _env_float('RAW_MOVE_Y', 0.0)
    dyaw = _env_float('RAW_MOVE_YAW', 4.7)
    speed = abs(_env_float('RAW_MOVE_SPEED', 1.00))
    yaw_speed = abs(_env_float('RAW_MOVE_YAW_SPEED', 1.00))
    gain = _env_float('RAW_MOVE_GAIN', 1.5)
    yaw_gain = _env_float('RAW_MOVE_YAW_GAIN', 1.5)
    pos_tol = abs(_env_float('RAW_MOVE_POSITION_TOL', 0.01))
    yaw_tol = abs(_env_float('RAW_MOVE_YAW_TOL', 0.03))
    timeout = _env_float('RAW_MOVE_TIMEOUT', 30.0)
    hz = max(_env_float('RAW_MOVE_HZ', 150.0), 1.0)

    motion = ChassisMotion(ChassisConfig.from_env())
    ok = False
    try:
        print('[RAW-MOVE] start chassis session; no MPC target', flush=True)
        # 用 DRY_RUN 启动数据链，避免 mpc_loop 向串口写速度；随后暂停 MPC。
        if not await motion.start(ChassisMode.DRY_RUN):
            print('[RAW-MOVE] motion.start failed', flush=True)
            return

        await motion.pause_mpc()
        await asyncio.sleep(0.2)

        start = motion.snapshot().pose
        target = start @ Odom(dx, dy, dyaw)
        print(
            f'[RAW-MOVE] relative=({dx:+.3f},{dy:+.3f},{dyaw:+.3f}) '
            f'start={_fmt(start)} target={_fmt(target)} '
            f'speed={speed:.3f} yaw_speed={yaw_speed:.3f} hz={hz:.1f}',
            flush=True,
        )

        deadline = time.monotonic() + timeout
        next_tick = time.monotonic()
        period = 1.0 / hz
        last_log = 0.0

        while True:
            now = time.monotonic()
            if now >= deadline:
                print('[RAW-MOVE] timeout', flush=True)
                break

            cur = motion.snapshot().pose
            dx_map = target.x - cur.x
            dy_map = target.y - cur.y
            c, s = math.cos(cur.yaw), math.sin(cur.yaw)
            ex = c * dx_map + s * dy_map      # 车体系：前
            ey = -s * dx_map + c * dy_map     # 车体系：左
            eyaw = _wrap(target.yaw - cur.yaw)

            if math.hypot(ex, ey) <= pos_tol and abs(eyaw) <= yaw_tol:
                ok = True
                print(
                    f'[RAW-MOVE] arrived cur={_fmt(cur)} '
                    f'err=({ex:+.3f},{ey:+.3f},{eyaw:+.3f})',
                    flush=True,
                )
                break

            vx = max(-speed, min(speed, gain * ex))
            vy = max(-speed, min(speed, gain * ey))
            wz = max(-yaw_speed, min(yaw_speed, yaw_gain * eyaw))

            await motion.send_test_speed(vx, vy, wz)

            if now - last_log >= 0.5:
                print(
                    f'[RAW-MOVE] cur={_fmt(cur)} '
                    f'err=({ex:+.3f},{ey:+.3f},{eyaw:+.3f}) '
                    f'cmd=({vx:+.3f},{vy:+.3f},{wz:+.3f})',
                    flush=True,
                )
                last_log = now

            next_tick += period
            delay = next_tick - time.monotonic()
            if delay > 0:
                await asyncio.sleep(delay)
            else:
                if -delay > period:
                    next_tick = time.monotonic()
                await asyncio.sleep(0)

        print(f'[RAW-MOVE] result={ok} final={_fmt(motion.snapshot().pose)}',
              flush=True)
    finally:
        try:
            await motion.send_test_speed(0.0, 0.0, 0.0)
        except Exception:
            pass
        try:
            await motion.shutdown()
        except Exception:
            pass
        print('[RAW-MOVE] cleanup done', flush=True)


if __name__ == '__main__':
    asyncio.run(async_main())
