"""사람 탐지용 앞 카메라 (컬러만, 로봇마다 1대). 브리지 --person-cam.

  /<ns>/camera/image_raw     sensor_msgs/Image rgb8   ┐ 같은 stamp, frame <ns>/camera_optical_frame (z 앞, x 오른쪽, y 아래)
  /<ns>/camera/camera_info   sensor_msgs/CameraInfo   ┘
  TF <ns>/base_link → <ns>/camera (몸과 나란함) → <ns>/camera_optical_frame

위치: 공식 go2.usd 에는 front_camera 링크가 없어 몸통 앞쪽에 직접 붙인다. Go2 URDF 의 front_camera 자리 (0.327, 0, 0.043) 는
머리 껍데기 안쪽이라 3 cm 앞으로 내었다. 수평을 보며 가로 화각 90도, 세로 74도 (바닥은 앞 0.55 m 부터 보인다).
그리는 방식 (몇 프레임만 켜고, 늦게 읽고, 찍은 시각을 stamp 로) 은 front_cam.py 와 같다.
"""
import array
import math

import numpy as np
from front_cam import ON_FRAMES, READ_AFTER, WARMUP

MOUNT = (0.36, 0.0, 0.05)        # base 기준 [m]
HFOV = math.pi / 2


def static_transforms(ns, base_frame):
    """[(부모, 자식, 위치, 쿼터니언 xyzw)]"""
    return [(base_frame, f"{ns}/camera", MOUNT, (0.0, 0.0, 0.0, 1.0)),
            (f"{ns}/camera", f"{ns}/camera_optical_frame", (0.0, 0.0, 0.0), (-0.5, 0.5, -0.5, 0.5))]


def info_k(res):
    f = res[0] / 2 / math.tan(HFOV / 2)
    return [f, 0.0, res[0] / 2, 0.0, f, res[1] / 2, 0.0, 0.0, 1.0]


class PersonCam:
    """카메라 하나. 렌더 프레임마다 앞에서 before(), 뒤에서 after() 를 부른다 (front_cam.FrontCam 과 같은 사용법)."""

    def __init__(self, stage, node, unit, res, every, phase):
        import omni.replicator.core as rep
        from pxr import Gf, UsdGeom
        from sensor_msgs.msg import CameraInfo, Image
        self.Gf, self.Image, self.CameraInfo = Gf, Image, CameraInfo
        self.unit, self.res, self.every, self.phase = unit, res, every, phase
        path = f"/World/PersonCam/{unit.ns}"
        cam = UsdGeom.Camera.Define(stage, path)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 100.0))
        ap = 20.955
        cam.CreateHorizontalApertureAttr(ap)
        cam.CreateVerticalApertureAttr(ap * res[1] / res[0])
        cam.CreateFocalLengthAttr(ap / 2 / math.tan(HFOV / 2))
        self.op = UsdGeom.Xformable(cam).AddTransformOp()
        c, s = math.cos(unit.spawn_yaw), math.sin(unit.spawn_yaw)
        self._move(np.asarray(unit.spawn_pos, float), np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]))
        self.rp = rep.create.render_product(path, res)
        self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.rgb.attach(self.rp)
        self.pub = node.create_publisher(Image, f"/{unit.ns}/camera/image_raw", 2)
        self.pub_info = node.create_publisher(CameraInfo, f"/{unit.ns}/camera/camera_info", 2)
        self.shot, self.count, self.stale, self.last = None, 0, 0, None

    def _move(self, pos, rot):
        eye = pos + rot @ np.asarray(MOUNT)
        rows = (*(-rot[:, 1]), 0, *rot[:, 2], 0, *(-rot[:, 0]), 0, *eye, 1)      # USD 카메라 +X 오른쪽, +Y 위, +Z 뒤
        self.op.Set(self.Gf.Matrix4d(*(float(v) for v in rows)))

    def before(self, n, stamp, pos, rot):
        if n < WARMUP:
            return
        k = (n - self.phase) % self.every
        if k == 0:
            self._move(np.asarray(pos, float), rot)
            self.shot = (n, stamp)
            self.rp.hydra_texture.set_updates_enabled(True)
        elif k == ON_FRAMES:
            self.rp.hydra_texture.set_updates_enabled(False)

    def after(self, n):
        if self.shot is None or n - self.shot[0] != READ_AFTER:
            return False
        a = np.asarray(self.rgb.get_data())
        if a.shape[:2] != (self.res[1], self.res[0]):
            return False
        key = a[::7, ::7, :3].tobytes()
        if key == self.last:                  # 갱신되지 않은 옛 영상은 보내지 않는다
            self.stale += 1
            if self.stale in (1, 10, 100) or self.stale % 1000 == 0:
                print(f"[PersonCam] {self.unit.ns} 영상이 갱신되지 않음 ({self.stale}번째, 보냄 {self.count})", flush=True)
            return False
        self.last = key
        m = self.Image()
        m.header.stamp.sec, m.header.stamp.nanosec = self.shot[1]
        m.header.frame_id = f"{self.unit.ns}/camera_optical_frame"
        m.height, m.width, m.encoding, m.step = self.res[1], self.res[0], "rgb8", self.res[0] * 3
        m.data = array.array("B", np.ascontiguousarray(a[..., :3]).tobytes())
        self.pub.publish(m)
        i = self.CameraInfo(header=m.header, width=self.res[0], height=self.res[1], distortion_model="plumb_bob", d=[0.0] * 5)
        k = info_k(self.res)
        i.k, i.r = k, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        i.p = [k[0], 0.0, k[2], 0.0, 0.0, k[4], k[5], 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_info.publish(i)
        self.count += 1
        return True
