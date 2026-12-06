"""视觉位置校准的异步应用层封装。

本文件只做“视觉 + 定位 + 导航”的组合动作，不初始化 ROS、不打开串口、
不创建 executor。典型用法::

    aligner = VisualAligner(motion, rgbd, TFManagerInstance, config)
    result = await aligner.approach_and_align(
        TargetHint(2.0, 0.0, 0.25, 0.25),
    )

坐标约定
    车体虚拟系 V：
        原点 = 起步时 base_link 位置
        +X   = 起步时车头正方向
        +Y   = 车体左侧

    TargetHint 的 right_bottom_* 仍是 V 系右下角，物块默认向
    +X / +Y 延伸；如果实际摆放约定不同，调用方传入正确的尺寸和 yaw。

相机外参
    CameraExtrinsics 描述“相机在 base_link 下的安装位姿”：
        p_base = R_base_camera @ p_camera + t_base_camera
    当前车体以中心为原点、+X 车前、+Y 车左，深度相机安装在前方
    350mm 处，因此默认 x=0.35, y=0, z=0。相机光学系的 x 向右、
    y 向下、z 向前，默认姿态按该光学系转换到 base_link。

    z 轴安装高度不影响平面校准，测试默认忽略。
"""

from __future__ import annotations

import asyncio
import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

from MainLogic.Lib.odomVec import Odom
from MainLogic.core.rgbd import RgbdCandidate, RgbdSnapshot


def _finite(value: float) -> bool:
    return math.isfinite(float(value))


def _rotation_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _rotation_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rotation_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class CameraExtrinsics:
    """相机在 base_link 下的安装位姿；roll/pitch/yaw 为相机系的姿态。

    默认对应“相机在车体中心前方 350mm、光轴朝前”：
        x=0.35, y=0, z=0
        光学系 x 右、y 下、z 前 -> base x 前、y 左、z 上
    """

    x: float = 0.35
    y: float = 0.0
    z: float = 0.0
    roll: float = -math.pi / 2.0
    pitch: float = 0.0
    yaw: float = -math.pi / 2.0

    def base_from_camera(self) -> tuple[np.ndarray, np.ndarray]:
        """返回 p_base = R @ p_camera + t 的 R(3x3) 和 t(3)。"""
        rotation = (
            _rotation_z(self.yaw)
            @ _rotation_y(self.pitch)
            @ _rotation_x(self.roll)
        )
        translation = np.array([self.x, self.y, self.z], dtype=float)
        return rotation, translation


@dataclass(frozen=True)
class VehicleGeometry:
    """车体尺寸与 base_link 在 V 系中的位置。"""

    length: float = 0.7
    width: float = 0.7
    # None 表示 base_link 位于车体中心；非中心车体直接给出 V 系坐标。
    base_in_v_x: float | None = None
    base_in_v_y: float | None = None

    def base_in_v(self) -> Odom:
        x = self.length / 2.0 if self.base_in_v_x is None else self.base_in_v_x
        y = self.width / 2.0 if self.base_in_v_y is None else self.base_in_v_y
        return Odom(float(x), float(y), 0.0)


@dataclass(frozen=True)
class TargetHint:
    """物块在 V 系中的右下角、尺寸和朝向。

    默认物块向 +X / +Y 延伸，前表面是 x = right_bottom_x 的那一面。
    """

    right_bottom_x: float
    right_bottom_y: float
    length: float
    width: float
    yaw: float = 0.0

    def front_face_v(self) -> Odom:
        block = Odom(self.right_bottom_x, self.right_bottom_y, self.yaw)
        local_front_center = Odom(0.0, self.width / 2.0, 0.0)
        return block @ local_front_center

    def front_normal_v(self) -> tuple[float, float]:
        # 物块 +X 方向为 yaw，前表面法向指向 -X（朝向车体）。
        return (-math.cos(self.yaw), -math.sin(self.yaw))


@dataclass(frozen=True)
class VisualAlignConfig:
    """视觉校准参数；所有距离单位米，角度单位弧度。"""

    coarse_distance: float = 1.2
    # 相机光心到物块可见面的距离；不是 base_link 到面的距离。
    final_distance: float = 0.55
    max_iterations: int = 3

    candidate_class: str = 'block'
    candidate_color: int = 1
    candidate_min_score: float = 0.5
    candidate_max_age_s: float = 0.5
    # 两个侧面都能看到时，优先选择更正对相机的面。
    prefer_frontal_face: bool = True
    face_angle_tie_rad: float = 0.05

    candidate_timeout_s: float = 2.0
    settle_s: float = 0.35
    poll_hz: float = 20.0
    stable_samples: int = 3

    position_tolerance_m: float = 0.03
    yaw_tolerance_rad: float = 0.05

    coarse_ref_speed: float = 0.30
    fine_ref_speed: float = 0.08
    coarse_min_distance: float = 0.05
    fine_min_distance: float = 0.02
    coarse_timeout_s: float = 120.0
    fine_timeout_s: float = 60.0

    # 微调不走导航/MPC，使用短脉冲直接速度。
    fine_direct_speed: float = 0.08
    fine_direct_gain_xy: float = 0.8
    fine_direct_gain_yaw: float = 1.2
    fine_direct_min_duration_s: float = 0.08
    fine_direct_max_duration_s: float = 0.25
    fine_direct_hz: float = 20.0

    require_slam: bool = True


@dataclass(frozen=True)
class AlignResult:
    """一次校准的结构化结果；失败也返回，不靠异常表达正常超时。"""

    ok: bool
    reason: str
    pose: Odom | None = None
    target: Odom | None = None
    candidate: RgbdCandidate | None = None
    distance_error_m: float | None = None
    yaw_error_rad: float | None = None
    face_angle_rad: float | None = None
    iterations: int = 0


class VisualAligner:
    """在 ChassisMotion 和 RgbdAdapter 之上组合出视觉校准动作。"""

    def __init__(
        self,
        motion,
        rgbd,
        tf,
        config: VisualAlignConfig | None = None,
        camera: CameraExtrinsics | None = None,
        vehicle: VehicleGeometry | None = None,
    ):
        self.motion = motion
        self.rgbd = rgbd
        self.tf = tf
        self.config = config or VisualAlignConfig()
        self.camera = camera or CameraExtrinsics()
        self.vehicle = vehicle or VehicleGeometry()

        self.start_pose: Odom | None = None
        self._map_to_v: Odom | None = None
        self._motion_lock = asyncio.Lock()

        # 仅缓存最近一次视觉样本，便于调用方诊断。
        self.last_snapshot: RgbdSnapshot | None = None
        self.last_candidate: RgbdCandidate | None = None

    # ------------------------------------------------------------------
    # 基础读取与等待
    # ------------------------------------------------------------------
    def _current_pose(self) -> Odom:
        pose = self.tf.baseLinkOdom.value
        if not all(_finite(v) for v in (pose.x, pose.y, pose.yaw)):
            raise RuntimeError(f'invalid base pose: {pose!r}')
        return Odom(float(pose.x), float(pose.y), float(pose.yaw))

    async def wait_ready(self, timeout_s: float = 10.0) -> bool:
        """等待底盘位姿可用；默认同时要求已有 SLAM 位姿。"""
        loop = asyncio.get_running_loop()
        deadline = loop.time() + max(0.0, float(timeout_s))
        while loop.time() < deadline:
            try:
                self._current_pose()
                if self.config.require_slam:
                    snapshot = self.motion.snapshot() if hasattr(self.motion, 'snapshot') else None
                    if snapshot is not None and not bool(getattr(snapshot, 'has_slam', True)):
                        await asyncio.sleep(0.1)
                        continue
                return True
            except Exception:
                pass
            await asyncio.sleep(0.1)
        return False

    async def wait_pose_stable(
        self,
        timeout_s: float = 2.0,
        position_tolerance_m: float = 0.01,
        yaw_tolerance_rad: float = 0.02,
        samples: int = 5,
    ) -> bool:
        """等待连续若干帧位姿变化足够小。"""
        if samples < 2:
            raise ValueError('samples must be >= 2')
        loop = asyncio.get_running_loop()
        deadline = loop.time() + max(0.0, float(timeout_s))
        history: list[Odom] = []
        while loop.time() < deadline:
            try:
                history.append(self._current_pose())
            except Exception:
                history.clear()
                await asyncio.sleep(0.05)
                continue
            if len(history) >= samples:
                first = history[-samples]
                current = history[-1]
                distance = math.hypot(current.x - first.x, current.y - first.y)
                yaw_error = abs(math.atan2(
                    math.sin(current.yaw - first.yaw),
                    math.cos(current.yaw - first.yaw),
                ))
                if distance <= position_tolerance_m and yaw_error <= yaw_tolerance_rad:
                    return True
            await asyncio.sleep(0.05)
        return False

    async def lock_start_pose(self, timeout_s: float = 10.0) -> bool:
        """锁定 V 系：记录起步 base 位姿并计算 V -> map。

        起步帧必须在锁定前稳定；否则 SLAM/odom 的初始跳变会让后续
        V->map 目标整体偏移，表现为车走错方向或超出设定距离。
        """
        if not await self.wait_ready(timeout_s):
            return False
        stable_timeout = max(2.0, min(float(timeout_s), 8.0))
        if not await self.wait_pose_stable(
                stable_timeout,
                position_tolerance_m=0.02,
                yaw_tolerance_rad=0.03,
                samples=8):
            print('[VisualAlign] start pose is not stable; refuse to lock', flush=True)
            return False
        self.start_pose = self._current_pose()
        # V 系原点就是起步时 base_link；测试点 x/y 直接相对起步位姿。
        # 不再用 VehicleGeometry 的右下角偏移，避免“相对坐标又叠加一次偏移”。
        self._map_to_v = self.start_pose
        return True

    def virtual_to_map(self, pose_v: Odom) -> Odom:
        """V 系位姿转地图系；调用前必须先 lock_start_pose。"""
        if self._map_to_v is None:
            raise RuntimeError('start pose is not locked; call lock_start_pose first')
        return self._map_to_v @ pose_v

    async def wait_candidate(
        self,
        timeout_s: float | None = None,
        poll_hz: float | None = None,
    ) -> RgbdSnapshot | None:
        """等待一份含合格候选的视觉快照；超时返回 None。"""
        timeout = self.config.candidate_timeout_s if timeout_s is None else float(timeout_s)
        hz = self.config.poll_hz if poll_hz is None else float(poll_hz)
        period = 1.0 / max(hz, 1e-3)
        loop = asyncio.get_running_loop()
        deadline = loop.time() + max(0.0, timeout)
        while loop.time() < deadline:
            snapshot = self.rgbd.snapshot()
            self.last_snapshot = snapshot
            candidate = self.select_candidate(snapshot)
            if candidate is not None:
                self.last_candidate = candidate
                return snapshot
            await asyncio.sleep(period)
        return None

    # ------------------------------------------------------------------
    # 视觉候选
    # ------------------------------------------------------------------
    def face_angle_rad(self, candidate: RgbdCandidate) -> float:
        """可见面相对相机光轴的偏转角；越小表示面更正对相机。"""
        n = np.asarray(candidate.normal, dtype=float)
        length = float(np.linalg.norm(n))
        if length <= 1e-9 or not np.isfinite(n).all():
            return math.pi
        # 视觉侧已把法向调整为朝向相机，光轴方向为 -z。
        cosine = max(-1.0, min(1.0, float(-(n / length)[2])))
        return math.acos(cosine)

    def select_candidate(self, snapshot: RgbdSnapshot) -> RgbdCandidate | None:
        """按状态、类别、颜色、分数筛选，并优先选择更正对相机的面。"""
        if snapshot.status != 'active' or not snapshot.candidates:
            return None
        valid: list[RgbdCandidate] = []
        for candidate in snapshot.candidates:
            if self.config.candidate_class and candidate.class_name != self.config.candidate_class:
                continue
            if self.config.candidate_color is not None and candidate.color_id != self.config.candidate_color:
                continue
            if not _finite(candidate.score) or candidate.score < self.config.candidate_min_score:
                continue
            if snapshot.age_s is None or snapshot.age_s > self.config.candidate_max_age_s:
                continue
            valid.append(candidate)
        if not valid:
            return None
        if not self.config.prefer_frontal_face:
            return max(valid, key=lambda item: item.score)

        # 两个侧面同时可见时先按偏转角分组；角度接近时再按置信度决胜。
        angles = [self.face_angle_rad(item) for item in valid]
        best_angle = min(angles)
        frontal = [
            item for item, angle in zip(valid, angles)
            if angle <= best_angle + self.config.face_angle_tie_rad
        ]
        return max(frontal, key=lambda item: item.score)

    def stable_candidate(self, samples: Sequence[RgbdCandidate]) -> RgbdCandidate | None:
        """对多帧候选取位置/法向中位数，降低单帧抖动。"""
        if not samples:
            return None
        positions = np.array([item.position_m for item in samples], dtype=float)
        normals = np.array([item.normal for item in samples], dtype=float)
        position = np.median(positions, axis=0)
        normal = np.median(normals, axis=0)
        length = float(np.linalg.norm(normal))
        if length <= 1e-9:
            return None
        normal = normal / length
        best = max(samples, key=lambda item: item.score)
        return RgbdCandidate(
            class_id=best.class_id,
            color_id=best.color_id,
            class_name=best.class_name,
            score=float(np.median([item.score for item in samples])),
            position_m=tuple(float(v) for v in position),
            normal=tuple(float(v) for v in normal),
        )

    def camera_to_map(self, candidate: RgbdCandidate) -> tuple[Odom, tuple[float, float]]:
        """相机光学系候选 -> 地图系位置和水平法向。

        候选是当前帧相对“当前 base_link”的观测，必须使用当前位姿，
        不能用 lock_start_pose 时的 start_pose。
        """
        base_pose = self._current_pose()

        rotation, translation = self.camera.base_from_camera()
        p_camera = np.asarray(candidate.position_m, dtype=float)
        n_camera = np.asarray(candidate.normal, dtype=float)
        p_base = rotation @ p_camera + translation
        n_base = rotation @ n_camera

        p_map = base_pose @ Odom(float(p_base[0]), float(p_base[1]), 0.0)
        c, s = math.cos(base_pose.yaw), math.sin(base_pose.yaw)
        nx = c * float(n_base[0]) - s * float(n_base[1])
        ny = s * float(n_base[0]) + c * float(n_base[1])
        norm = math.hypot(nx, ny)
        if norm <= 1e-9:
            raise ValueError('candidate normal has no horizontal component')
        return p_map, (nx / norm, ny / norm)

    def camera_standoff_target(
        self,
        face: Odom,
        normal: tuple[float, float],
        camera_distance: float,
    ) -> Odom:
        """让相机光心距面 camera_distance，并让相机正对该面。

        目标点不是 base_link 直接退 camera_distance，而是先求相机目标位置，
        再减去相机相对 base_link 的安装平移。
        """
        nx, ny = float(normal[0]), float(normal[1])
        norm = math.hypot(nx, ny)
        if norm <= 1e-9 or not _finite(camera_distance) or camera_distance <= 0:
            raise ValueError('invalid normal or camera standoff distance')
        nx, ny = nx / norm, ny / norm

        # 相机目标位置：从面中心沿“朝向车体”的法向退 camera_distance。
        camera_x = face.x + nx * camera_distance
        camera_y = face.y + ny * camera_distance
        heading = math.atan2(-ny, -nx)

        # base 系相机安装平移，旋转到目标车头方向。
        offset_x = float(self.camera.x)
        offset_y = float(self.camera.y)
        c, s = math.cos(heading), math.sin(heading)
        base_x = camera_x - (c * offset_x - s * offset_y)
        base_y = camera_y - (s * offset_x + c * offset_y)
        return Odom(base_x, base_y, heading)

    @staticmethod
    def standoff_target(
        face: Odom,
        normal: tuple[float, float],
        distance: float,
    ) -> Odom:
        """在面中心沿“朝向车体”的法向退 distance，车头朝向面。"""
        nx, ny = float(normal[0]), float(normal[1])
        norm = math.hypot(nx, ny)
        if norm <= 1e-9 or not _finite(distance):
            raise ValueError('invalid normal or standoff distance')
        nx, ny = nx / norm, ny / norm
        yaw = math.atan2(-ny, -nx)
        return Odom(face.x + nx * distance, face.y + ny * distance, yaw)

    def coarse_target(self, hint: TargetHint) -> Odom:
        """由物块右下角计算 V 系粗目标。"""
        face = hint.front_face_v()
        normal = hint.front_normal_v()
        return self.standoff_target(face, normal, self.config.coarse_distance)

    # ------------------------------------------------------------------
    # 动作
    # ------------------------------------------------------------------
    @staticmethod
    def _target_error(current: Odom, target: Odom) -> tuple[float, float]:
        distance = math.hypot(current.x - target.x, current.y - target.y)
        yaw_error = abs(math.atan2(
            math.sin(current.yaw - target.yaw),
            math.cos(current.yaw - target.yaw),
        ))
        return distance, yaw_error

    async def _move_to(self, target: Odom, *, coarse: bool) -> bool:
        cfg = self.config
        async with self._motion_lock:
            if coarse:
                ref_speed = cfg.coarse_ref_speed
                min_distance = cfg.coarse_min_distance
                timeout = cfg.coarse_timeout_s
            else:
                ref_speed = cfg.fine_ref_speed
                min_distance = cfg.fine_min_distance
                timeout = cfg.fine_timeout_s
            return await self.motion.move_to_point(
                [target.x, target.y, target.yaw],
                ref_speed=ref_speed,
                min_distance=min_distance,
                timeout=timeout,
            )

    async def move_coarse(self, pose_v: Odom) -> bool:
        """移动到 V 系中的指定相对点；粗移动仍使用 MPC/导航。"""
        if self.start_pose is None:
            if not await self.lock_start_pose():
                return False
        target = self.virtual_to_map(pose_v)
        print(
            f'[VisualAlign] coarse relative={pose_v} '
            f'target=({target.x:+.3f},{target.y:+.3f},{target.yaw:+.3f}) '
            f'ref_speed={self.config.coarse_ref_speed:.3f}',
            flush=True,
        )
        return await self._move_to(target, coarse=True)

    async def _fine_direct_step(self, target: Odom) -> bool:
        """短距离微调：不走 MPC/导航，直接用 base 系速度脉冲。"""
        cfg = self.config
        await self.motion.pause_mpc()

        current = self._current_pose()
        dx_map = target.x - current.x
        dy_map = target.y - current.y
        c, s = math.cos(current.yaw), math.sin(current.yaw)
        dx_base = c * dx_map + s * dy_map
        dy_base = -s * dx_map + c * dy_map
        dyaw = math.atan2(
            math.sin(target.yaw - current.yaw),
            math.cos(target.yaw - current.yaw),
        )

        if (math.hypot(dx_base, dy_base) <= cfg.position_tolerance_m
                and abs(dyaw) <= cfg.yaw_tolerance_rad):
            return True

        speed = cfg.fine_direct_speed
        vx = max(-speed, min(speed, cfg.fine_direct_gain_xy * dx_base))
        vy = max(-speed, min(speed, cfg.fine_direct_gain_xy * dy_base))
        wz = max(-speed, min(speed, cfg.fine_direct_gain_yaw * dyaw))

        # 以最大误差决定脉冲时间，但始终限制在短脉冲范围内。
        error_norm = max(abs(dx_base), abs(dy_base), abs(dyaw))
        duration = error_norm / max(speed, 1e-6)
        duration = max(cfg.fine_direct_min_duration_s,
                       min(cfg.fine_direct_max_duration_s, duration))

        await self.motion.manual_velocity(
            vx, vy, wz,
            duration=duration,
            hz=cfg.fine_direct_hz,
        )
        await asyncio.sleep(cfg.settle_s)
        return True

    async def align_once(self, timeout_s: float | None = None) -> AlignResult:
        """开启状态下执行一次“看图 -> 算目标 -> 移动”。"""
        snapshot = await self.wait_candidate(timeout_s)
        if snapshot is None:
            return AlignResult(False, 'candidate timeout', pose=self._current_pose())
        candidate = self.select_candidate(snapshot)
        if candidate is None:
            return AlignResult(False, 'no acceptable candidate', pose=self._current_pose())

        try:
            face, normal = self.camera_to_map(candidate)
            target = self.camera_standoff_target(
                face, normal, self.config.final_distance)
        except ValueError as exc:
            return AlignResult(False, f'geometry error: {exc}', pose=self._current_pose())

        ok = await self._fine_direct_step(target)
        await asyncio.sleep(self.config.settle_s)
        pose = self._current_pose()
        distance, yaw_error = self._target_error(pose, target)
        return AlignResult(
            bool(ok),
            'ok' if ok else 'move failed',
            pose=pose,
            target=target,
            candidate=candidate,
            distance_error_m=distance,
            yaw_error_rad=yaw_error,
            face_angle_rad=self.face_angle_rad(candidate),
            iterations=1,
        )

    async def approach_and_align(
        self,
        hint: TargetHint,
        *,
        coarse_distance: float | None = None,
        final_distance: float | None = None,
    ) -> AlignResult:
        """粗导航到物块前方，再开视觉做最多 N 次精调。"""
        cfg = self.config
        if coarse_distance is not None:
            cfg = cfg.__class__(**{**cfg.__dict__, 'coarse_distance': float(coarse_distance)})
        if final_distance is not None:
            cfg = cfg.__class__(**{**cfg.__dict__, 'final_distance': float(final_distance)})
        self.config = cfg

        if not await self.lock_start_pose():
            return AlignResult(False, 'localization not ready')

        coarse_v = self.coarse_target(hint)
        coarse_map = self.virtual_to_map(coarse_v)
        if not await self._move_to(coarse_map, coarse=True):
            return AlignResult(False, 'coarse move failed', pose=self._current_pose())

        enabled = False
        last_candidate = None
        last_target = None
        last_pose = self._current_pose()
        distance = None
        yaw_error = None
        iterations = 0

        try:
            if not await self.rgbd.enable():
                return AlignResult(False, 'vision enable failed', pose=last_pose)
            enabled = True

            for index in range(1, max(1, cfg.max_iterations) + 1):
                snapshot = await self.wait_candidate()
                if snapshot is None:
                    return AlignResult(
                        False, 'candidate timeout', pose=self._current_pose(),
                        target=last_target, candidate=last_candidate,
                        distance_error_m=distance, yaw_error_rad=yaw_error,
                        iterations=iterations,
                    )
                candidate = self.select_candidate(snapshot)
                if candidate is None:
                    return AlignResult(
                        False, 'no acceptable candidate', pose=self._current_pose(),
                        target=last_target, candidate=last_candidate,
                        distance_error_m=distance, yaw_error_rad=yaw_error,
                        iterations=iterations,
                    )
                last_candidate = candidate

                try:
                    face, normal = self.camera_to_map(candidate)
                    target = self.camera_standoff_target(
                        face, normal, cfg.final_distance)
                except ValueError as exc:
                    return AlignResult(
                        False, f'geometry error: {exc}', pose=self._current_pose(),
                        candidate=candidate, iterations=iterations,
                    )
                last_target = target

                current = self._current_pose()
                distance, yaw_error = self._target_error(current, target)
                if distance <= cfg.position_tolerance_m and yaw_error <= cfg.yaw_tolerance_rad:
                    return AlignResult(
                        True, 'ok', pose=current, target=target, candidate=candidate,
                        distance_error_m=distance, yaw_error_rad=yaw_error,
                        iterations=iterations,
                    )

                if not await self._fine_direct_step(target):
                    return AlignResult(
                        False, 'fine move failed', pose=self._current_pose(),
                        target=target, candidate=candidate,
                        distance_error_m=distance, yaw_error_rad=yaw_error,
                        iterations=iterations,
                    )
                iterations = index
                await asyncio.sleep(cfg.settle_s)
                last_pose = self._current_pose()
                distance, yaw_error = self._target_error(last_pose, target)
                if distance <= cfg.position_tolerance_m and yaw_error <= cfg.yaw_tolerance_rad:
                    return AlignResult(
                        True, 'ok', pose=last_pose, target=target, candidate=candidate,
                        distance_error_m=distance, yaw_error_rad=yaw_error,
                        iterations=iterations,
                    )

            return AlignResult(
                False, 'max iterations reached', pose=last_pose,
                target=last_target, candidate=last_candidate,
                distance_error_m=distance, yaw_error_rad=yaw_error,
                iterations=iterations,
            )
        finally:
            if enabled:
                try:
                    await self.rgbd.disable()
                except Exception:
                    pass

    async def backoff(self, distance: float = 0.3) -> bool:
        """沿当前车头反方向后退，用于目标太近/丢失后重新观察。"""
        if distance <= 0 or not _finite(distance):
            raise ValueError('distance must be positive')
        await self.motion.pause_mpc()
        speed = self.config.fine_direct_speed
        duration = min(
            self.config.fine_direct_max_duration_s,
            max(self.config.fine_direct_min_duration_s, float(distance) / max(speed, 1e-6)),
        )
        await self.motion.manual_velocity(
            -speed, 0.0, 0.0,
            duration=duration,
            hz=self.config.fine_direct_hz,
        )
        await asyncio.sleep(self.config.settle_s)
        return True

    async def search_object(
        self,
        rotate_step: float = 0.3,
        max_steps: int = 6,
        timeout_s: float | None = None,
    ) -> RgbdCandidate | None:
        """原地小角度扫描，直到出现合格候选。"""
        if max_steps < 0:
            raise ValueError('max_steps must be >= 0')
        candidate = self.select_candidate(self.rgbd.snapshot())
        if candidate is not None:
            return candidate
        for _ in range(int(max_steps)):
            ok = await self.motion.move_relative(
                0.0, 0.0, float(rotate_step),
                ref_speed=self.config.fine_ref_speed,
                min_distance=self.config.fine_min_distance,
                timeout=self.config.fine_timeout_s,
            )
            if not ok:
                return None
            snapshot = await self.wait_candidate(timeout_s)
            if snapshot is None:
                continue
            candidate = self.select_candidate(snapshot)
            if candidate is not None:
                return candidate
        return None

    async def safe_stop(self) -> None:
        """失败/取消路径统一调用；尽量停止动作并关闭视觉。"""
        try:
            await self.motion.stop()
        except Exception:
            pass
        try:
            await self.rgbd.disable()
        except Exception:
            pass
