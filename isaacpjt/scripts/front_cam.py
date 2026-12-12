"""로봇 머리 앞쪽 카메라 (컬러 + 깊이): 요구조자 탐지와, 라이다가 놓치는 낮은 잔해 · 얇은 프레임 감지용.

  /<ns>/front_camera/image        sensor_msgs/Image rgb8       ┐ 같은 stamp, frame <ns>/front_camera_optical_frame
  /<ns>/front_camera/depth        sensor_msgs/Image 32FC1 [m]  │ (z 앞, x 오른쪽, y 아래). 영상 둘은 구독자가 있을 때만
  /<ns>/front_camera/camera_info  sensor_msgs/CameraInfo       ┘ 보낸다. 깊이 = 광축 방향 거리
  /<ns>/front_camera/scan         sensor_msgs/LaserScan        깊이에서 로봇 몸 높이에 걸리는 가장 가까운 물체 (Nav2 장애물용),
                                                               frame <ns>/front_camera_link (몸과 나란함)

렌더 부하를 줄이려고 필요할 때만 그린다. 영상은 몇 프레임 늦게 오므로 그동안 카메라 prim 을 세워 두고 그때의 시각을 stamp 로
쓴다 → 자세와 영상이 어긋나지 않는다. 그림이 앞의 것과 똑같으면 (갱신 안 됨) 보내지 않는다.
PixelRays · depth_to_scan 은 Isaac 없이 쓸 수 있다 (tests/test_front_cam.py).
"""
import array
import math

import numpy as np

MOUNT = (0.36, 0.0, 0.05)   # base 기준 [m]: 머리 앞, 바닥에서 약 0.41
PITCH = math.radians(15)    # 아래로 숙인 각도: 앞 0.45 m 바닥부터 보인다
WARMUP = 50                 # 처음 이 프레임 동안은 계속 그린다
ON_FRAMES, READ_AFTER = 3, 6    # 화면 표시 모드 실측: 1 프레임만 켜면 새 영상이 오지 않고, 3 프레임 켜고 6 프레임째 읽으면 온다
SCAN_BINS = 360


class PixelRays:
    """픽셀 방향표 (base 기준, 광축 방향 성분이 1) 와 방위 칸"""

    def __init__(self, w, h, hfov=math.pi / 2, pitch=PITCH, bins=SCAN_BINS):
        self.w, self.h, self.f, self.half, self.bins = w, h, w / 2 / math.tan(hfov / 2), hfov / 2, bins
        down, right = np.meshgrid((np.arange(h) + 0.5 - h / 2) / self.f, (np.arange(w) + 0.5 - w / 2) / self.f, indexing="ij")
        c, s = math.cos(pitch), math.sin(pitch)
        x, y, z = c - s * down, -right, -s - c * down
        k = np.floor((np.arctan2(y, x) + self.half) / hfov * bins).astype(int).ravel()
        keep = np.flatnonzero((k >= 0) & (k < bins) & (x.ravel() > 0))
        self.order = keep[np.argsort(k[keep], kind="stable")]         # 방위 칸 순서로 늘어놓은 픽셀
        self.cells, self.start = np.unique(k[self.order], return_index=True)
        self.x, self.y, self.z = (a.ravel()[self.order].astype(np.float32) for a in (x, y, z))
        self.flat = np.hypot(self.x, self.y)


def depth_to_scan(depth, rays, rot, cam_z, z_min, z_max, range_max, own_x=0.06):
    """깊이 (H, W) → 방위 칸별 가장 가까운 장애물의 수평 거리 (bins,), 각도 오름차순 (오른쪽 → 왼쪽), 없으면 inf.

    rot: base → 월드 3x3, cam_z: 카메라의 바닥 위 높이. 바닥에서 z_min ~ z_max 에 있고 카메라보다 own_x 넘게 앞인 점만 본다.
    """
    d = depth.ravel()[rays.order]
    with np.errstate(invalid="ignore", over="ignore"):
        z = cam_z + d * (float(rot[2][0]) * rays.x + float(rot[2][1]) * rays.y + float(rot[2][2]) * rays.z)
        r = d * rays.flat
        ok = np.isfinite(d) & (z > z_min) & (z < z_max) & (r < range_max) & (d * rays.x > own_x)
    out = np.full(rays.bins, np.inf, np.float32)
    out[rays.cells] = np.minimum.reduceat(np.where(ok, r, np.inf), rays.start)
    return out


def static_transforms(ns, base_frame):
    """[(부모, 자식, 위치, 쿼터니언 xyzw)]: base → 카메라 (몸과 나란함) → 광학 프레임"""
    x1, y1, z1, w1 = 0.0, math.sin(PITCH / 2), 0.0, math.cos(PITCH / 2)      # y 축 + 회전 = 아래로 숙임
    x2, y2, z2, w2 = -0.5, 0.5, -0.5, 0.5                                   # 몸 (x 앞) → 광학 (z 앞)
    q = (w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
         w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2)
    link = f"{ns}/front_camera_link"
    return [(base_frame, link, MOUNT, (0.0, 0.0, 0.0, 1.0)), (link, f"{ns}/front_camera_optical_frame", (0.0, 0.0, 0.0), q)]


class FrontCam:
    """카메라 하나: prim · 렌더 · ROS 발행. 렌더 프레임마다 앞에서 before(), 뒤에서 after() 를 부른다."""

    def __init__(self, stage, node, unit, res, every, phase, floor_z, z_min, z_max, range_max):
        import omni.replicator.core as rep
        from pxr import Gf, UsdGeom
        from sensor_msgs.msg import CameraInfo, Image, LaserScan
        self.Gf, self.Image, self.LaserScan, self.CameraInfo = Gf, Image, LaserScan, CameraInfo
        self.unit, self.every, self.phase = unit, every, phase
        self.floor_z, self.z_min, self.z_max, self.range_max = floor_z, z_min, z_max, range_max
        self.rays = PixelRays(*res)
        path = f"/World/FrontCam/{unit.ns}"
        cam = UsdGeom.Camera.Define(stage, path)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 100.0))
        ap = 20.955
        cam.CreateHorizontalApertureAttr(ap)
        cam.CreateVerticalApertureAttr(ap * res[1] / res[0])
        cam.CreateFocalLengthAttr(ap * self.rays.f / res[0])
        self.op = UsdGeom.Xformable(cam).AddTransformOp()
        c, s = math.cos(unit.spawn_yaw), math.sin(unit.spawn_yaw)
        self._move(np.asarray(unit.spawn_pos, float), np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]))
        self.rp = rep.create.render_product(path, res)
        self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.dist = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        self.rgb.attach(self.rp)
        self.dist.attach(self.rp)
        top = f"/{unit.ns}/front_camera"
        self.pub_rgb = node.create_publisher(Image, f"{top}/image", 2)
        self.pub_depth = node.create_publisher(Image, f"{top}/depth", 2)
        self.pub_info = node.create_publisher(CameraInfo, f"{top}/camera_info", 2)
        self.pub_scan = node.create_publisher(LaserScan, f"{top}/scan", 5)
        self.shot, self.count, self.stale, self.last = None, 0, 0, None

    def _move(self, pos, rot):
        c, s = math.cos(PITCH), math.sin(PITCH)
        eye = pos + rot @ np.asarray(MOUNT)
        right, up, back = rot @ np.array([0, -1.0, 0]), rot @ np.array([s, 0, c]), rot @ np.array([-c, 0, s])   # USD 카메라 +X +Y +Z
        self.op.Set(self.Gf.Matrix4d(*(float(v) for v in (*right, 0, *up, 0, *back, 0, *eye, 1))))
        return float(eye[2])

    def before(self, n, stamp, pos, rot):
        """rot: base → 월드 3x3. 찍을 차례면 카메라를 지금 자세로 옮기고 그리기를 켠다"""
        if n < WARMUP:
            return
        k = (n - self.phase) % self.every
        if k == 0:
            cam_z = self._move(np.asarray(pos, float), rot) - self.floor_z
            self.shot = (n, stamp, np.array(rot, float), cam_z)
            self.rp.hydra_texture.set_updates_enabled(True)
        elif k == ON_FRAMES:
            self.rp.hydra_texture.set_updates_enabled(False)

    def after(self, n):
        if self.shot is None or n - self.shot[0] != READ_AFTER:
            return False
        _, stamp, rot, cam_z = self.shot
        d = np.asarray(self.dist.get_data())
        if d.shape != (self.rays.h, self.rays.w):
            return False
        key = d[::7, ::7].tobytes()                          # 옛 영상을 새 자세로 내보내면 가짜 장애물이 된다
        if key == self.last:
            self.stale += 1
            if self.stale in (1, 10, 100) or self.stale % 1000 == 0:
                print(f"[FrontCam] {self.unit.ns} 영상이 갱신되지 않음 ({self.stale}번째, 보냄 {self.count}): 이번 것은 보내지 않음", flush=True)
            return False
        self.last = key
        r = depth_to_scan(d, self.rays, rot, cam_z, self.z_min, self.z_max, self.range_max)
        m = self.LaserScan()
        m.header.stamp.sec, m.header.stamp.nanosec = stamp
        m.header.frame_id = f"{self.unit.ns}/front_camera_link"
        inc = 2 * self.rays.half / self.rays.bins
        m.angle_min, m.angle_max, m.angle_increment = -self.rays.half + inc / 2, self.rays.half - inc / 2, inc
        m.range_min, m.range_max = 0.05, float(self.range_max)
        m.ranges = array.array("f", r.tobytes())
        self.pub_scan.publish(m)
        if self.pub_rgb.get_subscription_count():
            self._image(self.pub_rgb, stamp, np.ascontiguousarray(np.asarray(self.rgb.get_data())[..., :3]), "rgb8", 3)
        if self.pub_depth.get_subscription_count():
            self._image(self.pub_depth, stamp, d.astype(np.float32), "32FC1", 4)
        if self.pub_info.get_subscription_count():
            i, f = self.CameraInfo(), float(self.rays.f)
            i.header.stamp, i.header.frame_id = m.header.stamp, f"{self.unit.ns}/front_camera_optical_frame"
            i.width, i.height, i.distortion_model, i.d = self.rays.w, self.rays.h, "plumb_bob", [0.0] * 5
            cx, cy = self.rays.w / 2, self.rays.h / 2
            i.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
            i.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            i.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.pub_info.publish(i)
        self.count += 1
        return True

    def _image(self, pub, stamp, a, enc, px):
        m = self.Image()
        m.header.stamp.sec, m.header.stamp.nanosec = stamp
        m.header.frame_id = f"{self.unit.ns}/front_camera_optical_frame"
        m.height, m.width, m.encoding, m.step = self.rays.h, self.rays.w, enc, self.rays.w * px
        m.data = array.array("B", a.tobytes())
        pub.publish(m)
