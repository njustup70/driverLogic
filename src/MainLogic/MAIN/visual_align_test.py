"""视觉微调实车测试入口。

测试流程
    1. 用 VISUAL_TEST_POINT 设置 V 系粗移动点；
    2. 粗移动结束后暂停 VISUAL_TEST_PAUSE_S 秒并反馈位姿；
    3. 开启视觉，读取识别结果并反馈候选/所选面；
    4. 按识别到的面做微调，让该面尽量落在相机画面中心；
    5. 关闭视觉并停车。

V 系定义
    起步时 base_link 为原点，+X 为起步车头方向，+Y 为车体左侧。
    物块由人工放在粗目标附近；本测试不做边走边识别。

环境变量
    VISUAL_TEST_MODE              both / coarse / fine，默认 both
    VISUAL_TEST_POINT             "x,y,z"，默认 "1.5,0,0"，单位米
    VISUAL_TEST_YAW               粗目标车头朝向，默认 0，单位弧度
    VISUAL_TEST_PAUSE_S           粗移动后暂停，默认 3.0
    VISUAL_TEST_MAX_ALIGN         最多微调次数，默认 3
    VISUAL_TEST_FINAL_DISTANCE    相机光心到面的目标距离，默认 0.55
    VISUAL_TEST_CANDIDATE_CLASS   默认 block
    VISUAL_TEST_CANDIDATE_COLOR   默认 1（红）
"""

import asyncio
import os

from geometry_msgs.msg import Vector3

from MainLogic.app.ChassisMotion import ChassisConfig, ChassisMode, ChassisMotion
from MainLogic.app.VisualAlign import (
    CameraExtrinsics,
    VehicleGeometry,
    VisualAlignConfig,
    VisualAligner,
)
from MainLogic.core.rgbd import RgbdAdapter
from MainLogic.core.tf_manager import TFManagerInstance
from MainLogic.link import ros_bridge_node as ros_bridge_module
from MainLogic.Lib.odomVec import Odom


# 注册 ROS 回调后只保存最近位姿，阶段反馈时读取，不在回调里驱动动作。
POSE_STATE = {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'valid': False}


def _on_base_pose(msg: Vector3) -> None:
    POSE_STATE['x'] = float(msg.x)
    POSE_STATE['y'] = float(msg.y)
    POSE_STATE['yaw'] = float(msg.z)
    POSE_STATE['valid'] = True


def _env_float(name: str, default: float) -> float:
    raw = os.getenv(name)
    if raw is None or not raw.strip():
        return float(default)
    return float(raw)


def _env_int(name: str, default: int) -> int:
    return int(_env_float(name, default))


def _parse_point(raw: str) -> Odom:
    parts = [part.strip() for part in raw.split(',')]
    if len(parts) != 3:
        raise ValueError(f'VISUAL_TEST_POINT must be x,y,yaw; got {raw!r}')
    return Odom(*(float(part) for part in parts))


def _pose_text() -> str:
    if not POSE_STATE['valid']:
        return 'pose=not-ready'
    return (
        f"pose=({POSE_STATE['x']:+.3f},"
        f"{POSE_STATE['y']:+.3f},"
        f"{POSE_STATE['yaw']:+.3f})"
    )


def _print_candidates(aligner: VisualAligner, snapshot) -> None:
    print(
        f'[VISUAL-TEST][CAMERA] status={snapshot.status} '
        f'n={len(snapshot.candidates)} age={snapshot.age_s}',
        flush=True,
    )
    for index, candidate in enumerate(snapshot.candidates):
        angle = aligner.face_angle_rad(candidate)
        print(
            f'[VISUAL-TEST][CAMERA] [{index}] '
            f'class={candidate.class_name} color={candidate.color_id} '
            f'score={candidate.score:.3f} '
            f'pos=({candidate.position_m[0]:+.3f},'
            f'{candidate.position_m[1]:+.3f},'
            f'{candidate.position_m[2]:+.3f}) '
            f'normal=({candidate.normal[0]:+.3f},'
            f'{candidate.normal[1]:+.3f},'
            f'{candidate.normal[2]:+.3f}) '
            f'face_angle={angle:.3f}rad',
            flush=True,
        )
    selected = aligner.select_candidate(snapshot)
    if selected is None:
        print('[VISUAL-TEST][CAMERA] selected=None', flush=True)
        return
    print(
        f'[VISUAL-TEST][CAMERA] selected class={selected.class_name} '
        f'color={selected.color_id} score={selected.score:.3f} '
        f'face_angle={aligner.face_angle_rad(selected):.3f}rad',
        flush=True,
    )


async def async_main():
    point = _parse_point(os.getenv('VISUAL_TEST_POINT', '1.5,0,0'))
    pause_s = _env_float('VISUAL_TEST_PAUSE_S', 3.0)
    max_align = max(1, _env_int('VISUAL_TEST_MAX_ALIGN', 3))
    final_distance = _env_float('VISUAL_TEST_FINAL_DISTANCE', 0.55)
    coarse_timeout = _env_float('VISUAL_TEST_COARSE_TIMEOUT_S', 120.0)
    fine_timeout = _env_float('VISUAL_TEST_FINE_TIMEOUT_S', 60.0)
    candidate_class = os.getenv('VISUAL_TEST_CANDIDATE_CLASS', 'block').strip() or 'block'
    candidate_color = _env_int('VISUAL_TEST_CANDIDATE_COLOR', 1)
    mode = os.getenv('VISUAL_TEST_MODE', 'both').strip().lower()
    if mode not in ('both', 'coarse', 'fine'):
        raise ValueError(f'VISUAL_TEST_MODE must be both/coarse/fine; got {mode!r}')

    bridge = ros_bridge_module.RosBridgeNodeInstance
    if bridge is None:
        print('[VISUAL-TEST] RosBridgeNodeInstance not initialized', flush=True)
        return
    bridge.register_ros2_sub('/state/base_link_odom', _on_base_pose, Vector3)

    motion = ChassisMotion(ChassisConfig.from_env())
    adapter = None
    try:
        print(
            f'[VISUAL-TEST][STAGE] start mode={mode} coarse_point='
            f'({point.x:+.3f},{point.y:+.3f},{point.yaw:+.3f}) '
            f'final_camera_distance={final_distance:.3f}',
            flush=True,
        )
        if not await motion.start(ChassisMode.DRIVE):
            print('[VISUAL-TEST] motion.start failed', flush=True)
            return

        adapter = RgbdAdapter(bridge)
        config = VisualAlignConfig(
            final_distance=final_distance,
            coarse_timeout_s=coarse_timeout,
            fine_timeout_s=fine_timeout,
            candidate_class=candidate_class,
            candidate_color=candidate_color,
        )
        aligner = VisualAligner(
            motion, adapter, TFManagerInstance, config,
            camera=CameraExtrinsics(),
            vehicle=VehicleGeometry(),
        )

        if not await aligner.lock_start_pose():
            print('[VISUAL-TEST] localization not ready', flush=True)
            return
        print(
            f'[VISUAL-TEST][STAGE] start locked {_pose_text()} '
            f'virtual_origin={aligner.start_pose}',
            flush=True,
        )

        if mode in ('both', 'coarse'):
            if not await aligner.move_coarse(point):
                print('[VISUAL-TEST][STAGE] coarse move failed', flush=True)
                return
            print(
                f'[VISUAL-TEST][STAGE] coarse done; pause {pause_s:.1f}s '
                f'{_pose_text()}',
                flush=True,
            )
            await asyncio.sleep(max(0.0, pause_s))
            print(
                f'[VISUAL-TEST][STAGE] pause done {_pose_text()}',
                flush=True,
            )
            if mode == 'coarse':
                print('[VISUAL-TEST][STAGE] coarse-only done', flush=True)
                return

        if not await adapter.enable():
            print('[VISUAL-TEST][STAGE] vision enable failed', flush=True)
            return
        print('[VISUAL-TEST][STAGE] vision enabled', flush=True)

        snapshot = await aligner.wait_candidate()
        if snapshot is None:
            print('[VISUAL-TEST][CAMERA] no candidate before fine align', flush=True)
            return
        _print_candidates(aligner, snapshot)

        last = None
        for index in range(1, max_align + 1):
            print(
                f'[VISUAL-TEST][STAGE] fine align attempt {index}/{max_align}',
                flush=True,
            )
            last = await aligner.align_once()
            print(
                f'[VISUAL-TEST][FINE] ok={last.ok} reason={last.reason} '
                f'pose={_pose_text()} target={last.target} '
                f'distance_error={last.distance_error_m} '
                f'yaw_error={last.yaw_error_rad} '
                f'face_angle={last.face_angle_rad} '
                f'iterations={last.iterations}',
                flush=True,
            )
            if last.ok:
                break

        if last is None:
            print('[VISUAL-TEST][STAGE] no fine align result', flush=True)
        else:
            print(
                f'[VISUAL-TEST][STAGE] final ok={last.ok} reason={last.reason}',
                flush=True,
            )
    finally:
        if adapter is not None:
            try:
                await adapter.disable()
            except Exception:
                pass
        try:
            await motion.stop()
        except Exception:
            pass
        try:
            await motion.shutdown()
        except Exception:
            pass
        print('[VISUAL-TEST][STAGE] cleanup done', flush=True)
