"""Third-person cameras for the furnished lab. All shots use the simulated qpos."""

import os

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco as mj
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation


class Camera:
    def __init__(self, scene, trace, width=1600):
        self.m = m = mj.MjModel.from_xml_path(str(scene))
        self.d = mj.MjData(m)
        self.width = width
        self.height = width * 9 // 16
        self.r = mj.Renderer(m, height=self.height, width=width, max_geom=10000)
        self.opt = mj.MjvOption()
        self.opt.geomgroup[:] = [1, 1, 1, 1, 0, 0]
        self.opt.sitegroup[:] = 0
        self.cid = m.camera("ldt_lane").id
        self.data = np.load(trace)
        self.q = self.data["qpos"]
        self.t = self.data["time"]
        rate = 1 / np.median(np.diff(self.t))
        self.xy = gaussian_filter1d(self.q[:, :2], 0.19 * rate, axis=0)
        yaw = np.unwrap(
            Rotation.from_quat(self.q[:, [4, 5, 6, 3]]).as_euler("xyz")[:, 2]
        )
        self.yaw = gaussian_filter1d(yaw, 0.31 * rate)
        print(
            "poses",
            len(self.q),
            self.t[-1],
            "dims",
            self.width,
            self.height,
            flush=True,
        )

    def shot(self, i, theta=30, dist=2.6, height=1.42, target=0.80, fovy=44, lead=0.20):
        m, d = self.m, self.d
        d.qpos[:] = self.q[i]
        mj.mj_forward(m, d)
        a = self.yaw[i]
        b = a + np.deg2rad(theta)
        eye = np.r_[self.xy[i] - dist * np.array([np.cos(b), np.sin(b)]), height]
        at = np.r_[self.xy[i] + lead * np.array([np.cos(a), np.sin(a)]), target]
        forward = at - eye
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, [0, 0, 1])
        right /= np.linalg.norm(right)
        R = np.column_stack([right, np.cross(right, forward), -forward])
        q = Rotation.from_matrix(R).as_quat()
        cid = self.cid
        m.cam_pos[cid] = eye
        m.cam_quat[cid] = q[[3, 0, 1, 2]]
        m.cam_fovy[cid] = fovy
        mj.mj_camlight(m, d)
        self.r.update_scene(d, camera=cid, scene_option=self.opt)
        self.r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 1
        return self.r.render()

    def close(self):
        self.r.close()
