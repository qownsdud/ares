"""Sample the top of the bed mesh in bed-local metres, independently of its pose."""

import numpy as np
from pxr import Usd, UsdGeom


class BedSurface:
    def __init__(self, stage, path):
        self.bed = UsdGeom.Xformable(stage.GetPrimAtPath(path))
        mesh = UsdGeom.Mesh.Get(stage, path + "/SM_HospitalBed_01b/Section1")
        if not self.bed or not mesh:
            raise RuntimeError(f"Missing hospital bed surface at {path}")
        self.refresh()
        relative = np.asarray(
            mesh.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        ) @ np.linalg.inv(self.matrix)
        pts = (
            np.asarray(mesh.GetPointsAttr().Get()) @ relative[:3, :3] + relative[3, :3]
        )
        # Cast vertical rays on a 1 cm grid. Keep the highest triangle at each cell.
        self.top = np.full((81, 201), -np.inf)
        idx = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        start = 0
        for count in mesh.GetFaceVertexCountsAttr().Get():
            face = pts[idx[start : start + count]]
            start += count
            for j in range(1, count - 1):
                self.raster(face[[0, j, j + 1]])
        if not np.isfinite(self.top).all():
            raise RuntimeError("Bed surface does not cover the requested ignition area")
        print("BED surface z", self.top.min(), self.top.max(), flush=True)

    def raster(self, tri):
        p = tri[:, :2] * 100 + [40, 100]
        a, b = p[1:] - p[0]
        det = a[0] * b[1] - a[1] * b[0]
        if abs(det) < 1e-8:
            return
        x, y = np.maximum(0, np.ceil(p.min(0)).astype(int))
        X, Y = np.minimum(np.array(self.top.shape) - 1, np.floor(p.max(0)).astype(int))
        if x > X or y > Y:
            return
        u, v = np.ogrid[x : X + 1, y : Y + 1]
        u, v = u - p[0, 0], v - p[0, 1]
        f = (u * b[1] - v * b[0]) / det
        g = (v * a[0] - u * a[1]) / det
        hit = (f >= -1e-6) & (g >= -1e-6) & (f + g <= 1.000001)
        z = tri[0, 2] + f * (tri[1, 2] - tri[0, 2]) + g * (tri[2, 2] - tri[0, 2])
        patch = self.top[x : X + 1, y : Y + 1]
        np.maximum(patch, z, out=patch, where=hit)

    def refresh(self):
        self.matrix = np.array(
            self.bed.ComputeLocalToWorldTransform(Usd.TimeCode.Default()), dtype="f"
        )

    def project(self, points, origin):
        # Flame local X follows the bed's long axis, local Y points away from Go2.
        u, v, h = (points - origin).T
        x, y = -v + 0.105, u
        a = np.clip(np.rint(100 * x + 40).astype(int), 0, 80)
        b = np.clip(np.rint(100 * y + 100).astype(int), 0, 200)
        local = np.column_stack((x, y, self.top[a, b] + np.maximum(h + 0.19, 0)))
        return (local @ self.matrix[:3, :3] + self.matrix[3, :3]).astype("f")
