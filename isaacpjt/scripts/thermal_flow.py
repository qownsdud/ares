"""Transfer the moving Flow emitter samples into the robot's optical frame."""

import numpy as np


class FlowSamples:
    """One organized point cloud row per WispyFire emitter, stamped in sim time."""

    def __init__(self, node, camera, pitch, stage):
        from sensor_msgs.msg import PointCloud2, PointField

        self.actors = self.actor_cloud(stage)
        self.actor_pub = node.create_publisher(
            PointCloud2, camera + "/thermal/actors", 1
        )
        self.pub = node.create_publisher(PointCloud2, camera + "/thermal/emitters", 1)
        self.msg = PointCloud2()
        self.msg.header.frame_id = "robot1/FrontCamera"
        self.msg.point_step = 16
        self.msg.fields = [
            PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
            for i, name in enumerate(("x", "y", "z", "intensity"))
        ]
        # Base +X forward, +Y left, +Z up. Optical +X right, +Y down, +Z forward.
        c, s = np.cos(np.deg2rad(pitch)), np.sin(np.deg2rad(pitch))
        self.optical = np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]], np.float32)

    @staticmethod
    def actor_cloud(stage):
        # Survivor meshes are static in this mission. Sample the USD triangles once.
        from pxr import Usd, UsdGeom

        root = stage.GetPrimAtPath("/World/HospitalPeople")
        rows = []
        cache = UsdGeom.XformCache()
        for i, actor in enumerate(root.GetChildren() if root else [], 1):
            clouds = []
            for prim in Usd.PrimRange(actor.GetChild("Character")):
                if not prim.IsA(UsdGeom.Mesh):
                    continue
                mesh = UsdGeom.Mesh(prim)
                points = np.asarray(mesh.GetPointsAttr().Get())
                if not points.size:
                    continue
                mat = np.asarray(cache.GetLocalToWorldTransform(prim))
                world = points @ mat[:3, :3] + mat[3, :3]
                indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
                counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
                begin = np.cumsum(counts) - counts
                centres = (
                    np.add.reduceat(world[indices], begin, axis=0) / counts[:, None]
                )
                clouds.extend((world, centres))
            if not clouds:
                continue
            points = (
                np.unique(np.rint(np.vstack(clouds) / 0.025).astype(int), axis=0)
                * 0.025
            )
            print(
                "[THERMAL] actor",
                i,
                len(points),
                points.min(0),
                points.max(0),
                flush=True,
            )
            rows.append(np.column_stack((points, np.full(len(points), i))))
        return np.vstack(rows).astype("<f4")[None] if rows else None

    def publish(self, effects, robot, stamp):
        if not self.pub.get_subscription_count():
            return
        rows = []
        for effect in effects:
            source = effect["strands"]
            xyz = np.asarray(source.GetAttribute("pointPositions").Get())
            strength = np.asarray(source.GetAttribute("pointTemperatures").Get())
            rows.append(np.column_stack((xyz, strength)))
        self.send(self.pub, np.asarray(rows, dtype="<f4"), robot, stamp)
        if self.actors is not None:
            self.send(self.actor_pub, self.actors.copy(), robot, stamp)

    def send(self, publisher, cloud, robot, stamp):
        base = (cloud[:, :, :3] - robot.pos) @ robot.R
        cloud[:, :, :3] = (base - (0.32, 0, 0.06)) @ self.optical
        msg = self.msg
        msg.header.stamp = stamp
        msg.height, msg.width = cloud.shape[:2]
        msg.row_step = msg.width * msg.point_step
        msg.data = cloud.tobytes()
        publisher.publish(msg)
