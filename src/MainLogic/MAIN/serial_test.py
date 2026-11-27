"""串口/ROS 话题轻量诊断入口。

按角色运行，避免同 ROS 节点自发自收，便于做真正的跨容器测试：

    SERIAL_TEST_MODE=serial      # 只占串口，启动 serial_node
    SERIAL_TEST_MODE=serial-sub  # 只订阅 /serial_rx、/serial_tx
    SERIAL_TEST_MODE=load-pub    # 只发布 /serial_test/load
    SERIAL_TEST_MODE=load-sub    # 只订阅 /serial_test/load
    SERIAL_TEST_MODE=monitor     # serial + serial-sub，单个容器诊断用
    SERIAL_TEST_MODE=cpu-load    # 只制造 CPU 负载，不碰串口/ROS 话题

测试话题只用于链路压测，不进入生产。

示例：
    python3 -m MainLogic.Main --main-module serial_test --main-func async_main

    SERIAL_TEST_MODE=serial \
      python3 -m MainLogic.Main --main-module serial_test --main-func async_main

环境变量：
    SERIAL_TEST_MODE         默认 monitor
    SERIAL_TEST_PORT         默认 /dev/serial_ch340
    SERIAL_TEST_BAUD         默认 921600
    SERIAL_TEST_PRINT_HZ     默认 1.0
    SERIAL_TEST_ROS_HZ       默认 100.0（仅 load-pub）
    SERIAL_TEST_ROS_PAYLOAD  默认 256 字节
    SERIAL_TEST_CPU_WORKERS  默认 1
    SERIAL_TEST_CPU_SECONDS  默认 0（一直跑，由外部 timeout/停止）
"""

import asyncio
import multiprocessing
import os
import struct
import threading
import time

from std_msgs.msg import UInt8MultiArray

DEFAULT_PORT = "/dev/serial_ch340"
DEFAULT_BAUD = 921600
DEFAULT_PRINT_HZ = 1.0
DEFAULT_ROS_HZ = 100.0
DEFAULT_ROS_PAYLOAD = 256
DEFAULT_CPU_WORKERS = 1
DEFAULT_CPU_SECONDS = 0.0

SERIAL_RX_TOPIC = "/serial_rx"
SERIAL_TX_TOPIC = "/serial_tx"
LOAD_TOPIC = "/serial_test/load"

MODES = ("serial", "serial-sub", "load-pub", "load-sub", "monitor", "cpu-load")


def _env_float(name: str, default: float, positive: bool = False) -> float:
    raw = os.getenv(name)
    value = float(default) if raw is None or not raw.strip() else float(raw)
    if positive and value <= 0:
        raise ValueError(f"{name}={value!r}; expected a positive number")
    if not positive and value < 0:
        raise ValueError(f"{name}={value!r}; expected a non-negative number")
    return value


def _env_int(name: str, default: int, positive: bool = True) -> int:
    raw = os.getenv(name)
    value = int(default) if raw is None or not raw.strip() else int(raw)
    if positive and value <= 0:
        raise ValueError(f"{name}={value!r}; expected a positive integer")
    if not positive and value < 0:
        raise ValueError(f"{name}={value!r}; expected a non-negative integer")
    return value


def _cpu_burner():
    """独立进程空转，用于制造 CPU 竞争。"""
    while True:
        pass


class _SerialStats:
    """串口话题的线程安全计数。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._rx_frames = 0
        self._rx_bytes = 0
        self._tx_frames = 0
        self._first_code = None

    def on_rx(self, msg):
        try:
            data = bytes(msg.data)
        except (TypeError, ValueError):
            return
        with self._lock:
            self._rx_frames += 1
            self._rx_bytes += len(data)
            # serial_node 发的是 [0xFF] + payload；payload[0] 是协议 code。
            if self._first_code is None and len(data) >= 2:
                self._first_code = data[1]

    def on_tx(self, msg):
        with self._lock:
            self._tx_frames += 1

    def snapshot(self):
        with self._lock:
            return self._rx_frames, self._rx_bytes, self._tx_frames, self._first_code


class _LoadSender:
    """只负责发布，不订阅，避免同节点自发自收。"""

    def __init__(self, publisher, payload_size: int):
        self._publisher = publisher
        self._payload = max(8, int(payload_size))
        self._lock = threading.Lock()
        self._seq = 0
        self._sent = 0

    def publish(self):
        data = bytearray(self._payload)
        struct.pack_into("<Q", data, 0, self._seq)
        msg = UInt8MultiArray()
        msg.data = list(data)
        self._publisher.publish(msg)
        with self._lock:
            self._seq += 1
            self._sent += 1

    def snapshot(self):
        with self._lock:
            return self._sent


class _LoadReceiver:
    """只负责订阅，不发布。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._recv = 0
        self._lost = 0
        self._last_seq = None

    def on_rx(self, msg):
        try:
            data = bytes(msg.data)
        except (TypeError, ValueError):
            return
        if len(data) < 8:
            return
        seq = struct.unpack_from("<Q", data, 0)[0]
        with self._lock:
            self._recv += 1
            if self._last_seq is not None and seq > self._last_seq + 1:
                self._lost += seq - self._last_seq - 1
            if self._last_seq is None or seq > self._last_seq:
                self._last_seq = seq

    def snapshot(self):
        with self._lock:
            return self._recv, self._lost


def _print_serial(stats: _SerialStats, last, now: float, period: float):
    frames, nbytes, tx_frames, code = stats.snapshot()
    dt = now - last[0]
    if dt <= 0:
        dt = period
    rx_hz = (frames - last[1]) / dt
    rx_bps = (nbytes - last[2]) / dt
    tx_hz = (tx_frames - last[3]) / dt
    avg_len = (nbytes / frames) if frames else 0.0
    code_text = "-" if code is None else f"0x{code:02X}"
    print(
        f"[SERIAL] rx_frames={frames} rx={rx_hz:.1f}Hz "
        f"rx_bytes={nbytes} rx_bps={rx_bps:.0f} "
        f"avg_len={avg_len:.1f} code={code_text} "
        f"tx_frames={tx_frames} tx={tx_hz:.1f}Hz",
        flush=True,
    )
    return (now, frames, nbytes, tx_frames)


def _serial_subscriber(node):
    stats = _SerialStats()
    rx_sub = node.create_subscription(UInt8MultiArray, SERIAL_RX_TOPIC, stats.on_rx, 10)
    tx_sub = node.create_subscription(UInt8MultiArray, SERIAL_TX_TOPIC, stats.on_tx, 10)
    return stats, rx_sub, tx_sub


async def _run_serial(port: str, baud: int, print_hz: float):
    from MainLogic.link.serial_node import start_serial_process

    start_serial_process(serial_port=port, baudrate=baud)
    period = 1.0 / print_hz
    print(f"[SERIAL] mode=serial port={port!r} baud={baud}", flush=True)
    try:
        while True:
            await asyncio.sleep(period)
            print("[SERIAL] serial owner running", flush=True)
    finally:
        print("[SERIAL] stop serial owner", flush=True)


async def _run_serial_sub(node, print_hz: float):
    stats, rx_sub, tx_sub = _serial_subscriber(node)
    period = 1.0 / print_hz
    print("[SERIAL] mode=serial-sub", flush=True)
    last = (time.monotonic(), 0, 0, 0)
    try:
        while True:
            await asyncio.sleep(period)
            last = _print_serial(stats, last, time.monotonic(), period)
    finally:
        node.destroy_subscription(rx_sub)
        node.destroy_subscription(tx_sub)
        print("[SERIAL] stop serial-sub", flush=True)


async def _run_monitor(node, port: str, baud: int, print_hz: float):
    from MainLogic.link.serial_node import start_serial_process

    start_serial_process(serial_port=port, baudrate=baud)
    stats, rx_sub, tx_sub = _serial_subscriber(node)
    period = 1.0 / print_hz
    print(f"[SERIAL] mode=monitor port={port!r} baud={baud}", flush=True)
    last = (time.monotonic(), 0, 0, 0)
    try:
        while True:
            await asyncio.sleep(period)
            last = _print_serial(stats, last, time.monotonic(), period)
    finally:
        node.destroy_subscription(rx_sub)
        node.destroy_subscription(tx_sub)
        print("[SERIAL] stop monitor", flush=True)


async def _run_load_pub(node, load_hz: float, payload: int, print_hz: float):
    publisher = node.create_publisher(UInt8MultiArray, LOAD_TOPIC, 10)
    sender = _LoadSender(publisher, payload)
    timer = node.create_timer(1.0 / load_hz, sender.publish)
    period = 1.0 / print_hz
    print(f"[LOAD] mode=load-pub hz={load_hz:.1f} payload={payload}B", flush=True)
    last = 0
    last_time = time.monotonic()
    try:
        while True:
            await asyncio.sleep(period)
            now = time.monotonic()
            sent = sender.snapshot()
            dt = now - last_time or period
            print(
                f"[LOAD] sent={sent} rate={(sent - last) / dt:.1f}Hz",
                flush=True,
            )
            last, last_time = sent, now
    finally:
        node.destroy_timer(timer)
        node.destroy_publisher(publisher)
        print("[LOAD] stop load-pub", flush=True)


async def _run_load_sub(node, print_hz: float):
    receiver = _LoadReceiver()
    sub = node.create_subscription(UInt8MultiArray, LOAD_TOPIC, receiver.on_rx, 10)
    period = 1.0 / print_hz
    print("[LOAD] mode=load-sub", flush=True)
    last = (0, 0)
    last_time = time.monotonic()
    try:
        while True:
            await asyncio.sleep(period)
            now = time.monotonic()
            recv, lost = receiver.snapshot()
            dt = now - last_time or period
            print(
                f"[LOAD] recv={recv} lost={lost} rate={(recv - last[0]) / dt:.1f}Hz",
                flush=True,
            )
            last, last_time = (recv, lost), now
    finally:
        node.destroy_subscription(sub)
        print("[LOAD] stop load-sub", flush=True)


async def _run_cpu_load(workers: int, seconds: float):
    procs = [multiprocessing.Process(target=_cpu_burner, daemon=True) for _ in range(workers)]
    print(f"[CPU] start workers={workers} seconds={seconds}", flush=True)
    for proc in procs:
        proc.start()
    try:
        if seconds > 0:
            await asyncio.sleep(seconds)
        else:
            while True:
                await asyncio.sleep(1.0)
    finally:
        for proc in procs:
            if proc.is_alive():
                proc.terminate()
        for proc in procs:
            proc.join(timeout=1.0)
        print("[CPU] stop", flush=True)


async def async_main():
    mode = os.getenv("SERIAL_TEST_MODE", "monitor").strip().lower()
    if mode not in MODES:
        print(f"[SERIAL] unknown mode={mode!r}; expected {MODES}", flush=True)
        return

    from MainLogic.link.ros_bridge_node import RosBridgeNodeInstance
    if RosBridgeNodeInstance is None:
        print("[SERIAL] RosBridgeNodeInstance is None", flush=True)
        return

    node = RosBridgeNodeInstance
    print_hz = _env_float("SERIAL_TEST_PRINT_HZ", DEFAULT_PRINT_HZ, positive=True)
    port = os.getenv("SERIAL_TEST_PORT", DEFAULT_PORT).strip() or DEFAULT_PORT
    baud = _env_int("SERIAL_TEST_BAUD", DEFAULT_BAUD)

    if mode == "serial":
        await _run_serial(port, baud, print_hz)
    elif mode == "serial-sub":
        await _run_serial_sub(node, print_hz)
    elif mode == "monitor":
        await _run_monitor(node, port, baud, print_hz)
    elif mode == "load-pub":
        load_hz = _env_float("SERIAL_TEST_ROS_HZ", DEFAULT_ROS_HZ, positive=True)
        payload = _env_int("SERIAL_TEST_ROS_PAYLOAD", DEFAULT_ROS_PAYLOAD)
        await _run_load_pub(node, load_hz, payload, print_hz)
    elif mode == "load-sub":
        await _run_load_sub(node, print_hz)
    elif mode == "cpu-load":
        workers = _env_int("SERIAL_TEST_CPU_WORKERS", DEFAULT_CPU_WORKERS)
        seconds = _env_float("SERIAL_TEST_CPU_SECONDS", DEFAULT_CPU_SECONDS)
        await _run_cpu_load(workers, seconds)
