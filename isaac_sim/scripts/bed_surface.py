"""Sample the top of a hospital bed mesh in bed-local metres."""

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
        points = (
            np.asarray(mesh.GetPointsAttr().Get()) @ relative[:3, :3]
            + relative[3, :3]
        )
        self.top = np.full((81, 201), -np.inf)
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        start = 0
        for count in mesh.GetFaceVertexCountsAttr().Get():
            face = points[indices[start : start + count]]
            start += count
            for index in range(1, count - 1):
                self.raster(face[[0, index, index + 1]])
        if not np.isfinite(self.top).all():
            raise RuntimeError("Bed surface does not cover the requested ignition area")

    def raster(self, triangle):
        points = triangle[:, :2] * 100 + [40, 100]
        a, b = points[1:] - points[0]
        determinant = a[0] * b[1] - a[1] * b[0]
        if abs(determinant) < 1e-8:
            return
        x, y = np.maximum(0, np.ceil(points.min(0)).astype(int))
        X, Y = np.minimum(
            np.array(self.top.shape) - 1, np.floor(points.max(0)).astype(int)
        )
        if x > X or y > Y:
            return
        u, v = np.ogrid[x : X + 1, y : Y + 1]
        u, v = u - points[0, 0], v - points[0, 1]
        f = (u * b[1] - v * b[0]) / determinant
        g = (v * a[0] - u * a[1]) / determinant
        hit = (f >= -1e-6) & (g >= -1e-6) & (f + g <= 1.000001)
        z = triangle[0, 2] + f * (triangle[1, 2] - triangle[0, 2]) + g * (
            triangle[2, 2] - triangle[0, 2]
        )
        patch = self.top[x : X + 1, y : Y + 1]
        np.maximum(patch, z, out=patch, where=hit)

    def refresh(self):
        self.matrix = np.array(
            self.bed.ComputeLocalToWorldTransform(Usd.TimeCode.Default()), dtype="f"
        )

    def project(self, points, origin):
        u, v, height = (points - origin).T
        x, y = -v + 0.105, u
        a = np.clip(np.rint(100 * x + 40).astype(int), 0, 80)
        b = np.clip(np.rint(100 * y + 100).astype(int), 0, 200)
        local = np.column_stack(
            (x, y, self.top[a, b] + np.maximum(height + 0.19, 0))
        )
        return (local @ self.matrix[:3, :3] + self.matrix[3, :3]).astype("f")
