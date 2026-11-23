"""RGB-D 只读链路测试入口。

用途
    在不启动串口、底盘和动作链的情况下，验证主逻辑能持续读取视觉候选：
    ``/rgbd_side/candidates`` -> ``MainLogic.core.rgbd.RgbdAdapter`` -> 快照。

与业务转送对齐
    业务侧通常在 50 Hz 循环里调用 ``snapshot()``，这里也用固定周期轮询，
    但只以较低频率打印，避免日志本身干扰数据链路。测试会显示：
    status、age、frame、候选数量、类别、颜色、置信度、位置和法向。

启动方式::

    python3 -m MainLogic.Main --main-module rgbd_test --main-func async_main

可选环境变量::

    RGBD_TEST_TOPIC        默认 /rgbd_side/candidates
    RGBD_TEST_MAX_AGE_S    默认 0.5
    RGBD_TEST_POLL_HZ      默认 50
    RGBD_TEST_PRINT_HZ     默认 1
"""

import asyncio
import os

from MainLogic.core.rgbd import RgbdAdapter

DEFAULT_TOPIC = '/rgbd_side/candidates'
DEFAULT_MAX_AGE_S = 0.5
DEFAULT_POLL_HZ = 50.0
DEFAULT_PRINT_HZ = 1.0

_COLOR_NAMES = {
    0: 'unknown',
    1: 'red',
    2: 'blue',
    3: 'mixed',
}


def _env_float(name: str, default: float) -> float:
    """读取正数环境变量；空值用默认值，非法值直接报错"""
    raw = os.getenv(name)
    if raw is None or not raw.strip():
        return float(default)
    value = float(raw)
    if value <= 0:
        raise ValueError(f'{name}={value!r}; expected a positive number')
    return value


def _fmt_vec(values) -> str:
    """格式化三元组，便于和主逻辑日志对齐"""
    return '(' + ','.join(f'{float(v):+.3f}' for v in values) + ')'


def _print_snapshot(snapshot, invalid_total: int) -> None:
    """打印一帧主逻辑可读取的数据；只在 active 时展开候选"""
    age = '-' if snapshot.age_s is None else f'{snapshot.age_s:.3f}s'
    print(
        f'[RGBD] status={snapshot.status} age={age} '
        f'frame={snapshot.frame_id!r} stamp_ns={snapshot.stamp_ns} '
        f'n={len(snapshot.candidates)} invalid_total={invalid_total}',
        flush=True,
    )
    for index, item in enumerate(snapshot.candidates):
        color = _COLOR_NAMES.get(item.color_id, f'id={item.color_id}')
        class_name = item.class_name or f'id={item.class_id}'
        print(
            f'[RGBD]   [{index}] class={class_name} color={color} '
            f'score={item.score:.3f} pos={_fmt_vec(item.position_m)} '
            f'normal={_fmt_vec(item.normal)}',
            flush=True,
        )


async def async_main():
    """持续读取视觉快照；不启动串口、相机或动作链"""
    from MainLogic.link.ros_bridge_node import RosBridgeNodeInstance

    topic = os.getenv('RGBD_TEST_TOPIC', DEFAULT_TOPIC).strip() or DEFAULT_TOPIC
    max_age_s = _env_float('RGBD_TEST_MAX_AGE_S', DEFAULT_MAX_AGE_S)
    poll_hz = _env_float('RGBD_TEST_POLL_HZ', DEFAULT_POLL_HZ)
    print_hz = _env_float('RGBD_TEST_PRINT_HZ', DEFAULT_PRINT_HZ)

    print(
        f'[RGBD] start topic={topic!r} max_age={max_age_s:.3f}s '
        f'poll={poll_hz:.1f}Hz print={print_hz:.1f}Hz',
        flush=True,
    )

    try:
        adapter = RgbdAdapter(
            RosBridgeNodeInstance,
            topic=topic,
            max_age_s=max_age_s,
        )
    except Exception as exc:
        print(f'[RGBD] adapter init failed: {exc!r}', flush=True)
        return

    poll_period = 1.0 / poll_hz
    print_period = 1.0 / print_hz
    loop = asyncio.get_running_loop()
    next_print = loop.time()
    last_status = None
    last_count = None
    last_invalid = 0
    status_counts = {}

    try:
        while True:
            snapshot = adapter.snapshot()
            status_counts[snapshot.status] = status_counts.get(snapshot.status, 0) + 1

            # 状态或候选数量变化时立即打印；其余时间按 print_hz 汇总。
            changed = (snapshot.status != last_status
                       or len(snapshot.candidates) != last_count)
            now = loop.time()
            if changed or now >= next_print:
                invalid_total = adapter.invalid_candidates
                _print_snapshot(snapshot, invalid_total)
                last_status = snapshot.status
                last_count = len(snapshot.candidates)
                last_invalid = invalid_total
                next_print = now + print_period
            elif adapter.invalid_candidates != last_invalid:
                last_invalid = adapter.invalid_candidates
                print(
                    f'[RGBD] invalid candidates total={last_invalid}',
                    flush=True,
                )

            await asyncio.sleep(poll_period)
    finally:
        adapter.close()
        print(f'[RGBD] stop status_counts={status_counts}', flush=True)
