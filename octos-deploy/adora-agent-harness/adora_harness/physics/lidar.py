"""Planar time-of-flight scan in the base frame, with a world-frame point cloud."""
import json
import math
import gzip

import mujoco
import numpy as np


class PlanarLidar:
    count = 450
    period = .1
    half_footprint = np.array([.205, .345])

    def __init__(self, model, directory):
        self.site = model.site('lidar').id
        self.body = model.body('mobile').id
        angles = np.arange(self.count) * (2 * math.pi / self.count)
        self.axes = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(self.count)))
        self.ids = np.empty(self.count, dtype=np.int32)
        self.ranges = np.empty(self.count)
        self.points = np.empty((0, 2))
        self.distances = np.empty(0)
        self.time = -1.
        self.log = gzip.open(directory/'lidar-scans.jsonl.gz', 'wt', encoding='utf8')

    def update(self, model, data):
        if data.time - self.time < self.period - 1e-8:
            return
        origin = data.site_xpos[self.site]
        orientation = data.site_xmat[self.site].reshape(3, 3)
        directions = np.ascontiguousarray(self.axes @ orientation.T)
        mujoco.mj_multiRay(model, data, origin, directions.ravel(), None, True,
                           self.body, self.ids, self.ranges, None, self.count, 4.)
        valid = (self.ranges > .10) & (self.ranges <= 4.)
        self.distances = self.ranges[valid]
        self.points = origin[:2] + directions[valid, :2] * self.distances[:, None]
        self.time = float(data.time)
        self.log.write(json.dumps({'t':round(self.time,3),'origin':origin.tolist(),
                                   'yaw':math.atan2(orientation[1,0],orientation[0,0]),
                                   'mm':np.where(valid,np.rint(self.ranges*1000),0).astype(int).tolist()},
                                  separators=(',', ':'))+'\n')

    def blocking_return(self, pose, displacement):
        """Sweep the rectangular base over its next translation (continuous segment)."""
        c,s = math.cos(pose[2]),math.sin(pose[2])
        axes = np.array([[c,-s],[s,c]])
        points = (self.points - pose[:2]) @ axes
        move = displacement @ axes
        lo = np.zeros(len(points))
        hi = np.ones(len(points))
        for dim,half in enumerate(self.half_footprint):
            if abs(move[dim]) < 1e-8:
                hi[np.abs(points[:,dim]) > half] = -1
            else:
                t1 = (points[:,dim]-half)/move[dim]
                t2 = (points[:,dim]+half)/move[dim]
                lo = np.maximum(lo, np.minimum(t1,t2))
                hi = np.minimum(hi, np.maximum(t1,t2))
        hits = np.flatnonzero(lo <= hi)
        if not len(hits):
            return None
        first = hits[np.argmin(lo[hits])]
        return self.points[first].copy(), float(self.distances[first])

    def close(self):
        self.log.close()
