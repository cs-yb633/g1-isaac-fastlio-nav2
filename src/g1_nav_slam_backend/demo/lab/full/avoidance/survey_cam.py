"""Render route annotations on the replay scene, without modifying the physics model."""

import os

os.environ.setdefault("MUJOCO_GL", "egl")
import itertools

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation as R


class World:
    def __init__(self, root):
        # Align the displayed map with the floor using only the survey's first IMU.
        imu = np.load(root / "survey" / "evaluation_only.npy", mmap_mode="r")[0]
        self.origin = imu[1:3].copy()
        self.rot = R.from_euler(
            "z", R.from_quat(imu[4:8]).as_euler("xyz")[2]
        ).as_matrix()[:2, :2]

    def to_lab(self, xy):
        return np.asarray(xy) @ self.rot.T + self.origin

    def to_map(self, xy):
        return (np.asarray(xy) - self.origin) @ self.rot

    def xyz(self, pts):
        out = np.array(pts, float)
        out[..., :2] = self.to_lab(out[..., :2])
        return out


class View:
    def __init__(self, root, width=1600):
        run = root / "nav"
        self.world = World(root)
        self.model = m = mj.MjModel.from_xml_path(str(run / "scene.xml"))
        self.data = mj.MjData(m)
        self.cid = m.camera("ldt_lane").id
        with np.load(run / "walk.npz") as z:
            self.t = z["time"]
            self.q = z["qpos"]
        self.r = mj.Renderer(m, height=width * 9 // 16, width=width, max_geom=10000)
        self.opt = mj.MjvOption()
        self.opt.geomgroup[:] = [1, 1, 1, 1, 0, 0]
        self.opt.sitegroup[:] = 0

    def sample(self, i):
        self.data.qpos[:] = self.q[i]
        mj.mj_forward(self.model, self.data)

    def aim(self, eye, target, fov):
        eye = self.world.xyz(eye)
        target = self.world.xyz(target)
        f = target - eye
        f /= np.linalg.norm(f)
        r = np.cross(f, [0.0, 0.0, 1.0])
        r /= np.linalg.norm(r)
        q = R.from_matrix(np.column_stack([r, np.cross(r, f), -f])).as_quat()
        self.model.cam_pos[self.cid] = eye
        self.model.cam_quat[self.cid] = q[[3, 0, 1, 2]]
        self.model.cam_fovy[self.cid] = fov
        mj.mj_camlight(self.model, self.data)
        self.r.update_scene(self.data, camera=self.cid, scene_option=self.opt)
        self.r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 1

    def path(self, xy, color, width=0.04, height=0.005):
        pts = self.world.to_lab(xy)
        scene = self.r.scene
        size = np.array([0.001, width * 0.5, 0.0008])
        rgba = np.asarray([*color, 255], np.float32) / 255
        for p, q in itertools.pairwise(pts):
            v = q - p
            length = np.linalg.norm(v)
            if length < 1e-4:
                continue
            nx, ny = v / length
            size[0] = length * 0.5 + 0.001
            geom = scene.geoms[scene.ngeom]
            mat = np.array([nx, -ny, 0, ny, nx, 0, 0, 0, 1.0])
            mj.mjv_initGeom(
                geom,
                mj.mjtGeom.mjGEOM_BOX,
                size,
                np.array([*(0.5 * (p + q)), height]),
                mat,
                rgba,
            )
            geom.emission = 0.08
            geom.category = mj.mjtCatBit.mjCAT_DECOR
            scene.ngeom += 1

        # Round the joins so small changes of heading do not leave wedges.
        cap = np.array([width * 0.5, 0.0008, 0.0])
        for x, y in pts[1:-1]:
            geom = scene.geoms[scene.ngeom]
            mj.mjv_initGeom(
                geom,
                mj.mjtGeom.mjGEOM_CYLINDER,
                cap,
                np.array([x, y, height]),
                np.eye(3).ravel(),
                rgba,
            )
            geom.emission = 0.08
            geom.category = mj.mjtCatBit.mjCAT_DECOR
            scene.ngeom += 1

    def close(self):
        self.r.close()
