"""Collect synchronized MuJoCo RGB, q(t) and the geometric teacher's command at t+0.1s."""
import argparse
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from adora_harness.physics.scene import WAYPOINTS, shift_docks, offsets
from adora_harness.physics.skills import PhysicalSkills
from adora_harness.physics.world import World


class Demonstration(World):
    def start_capture(self, phase):
        self.phase_name = phase
        self.samples = []
        self.frames_in_phase = 0
        self.sensor_renderer = mujoco.Renderer(self.model, height=240, width=320)

    def _step(self):
        if getattr(self, 'sensor_renderer', None) is not None:
            if self.frames_in_phase % 50 == 0:
                if self.samples:
                    self.samples[-1]['action'] = self.data.ctrl[[*self.arm_u,self.grip_u]].copy()
                row = dict(q=np.r_[self.arm(),self.data.qpos[self.grip_q]],time=float(self.data.time))
                for camera in ('chest','wrist'):
                    self.sensor_renderer.update_scene(self.data,camera=camera)
                    row[camera] = np.array(Image.fromarray(self.sensor_renderer.render()).resize((224,168),Image.Resampling.BILINEAR))
                self.samples.append(row)
            self.frames_in_phase += 1
        super()._step()

    def finish_capture(self):
        self.sensor_renderer.close()
        self.sensor_renderer = None
        return {k:np.stack([r[k] for r in self.samples[:-1]]) for k in ('time','q','action','chest','wrist')}


def collect(root, seed):
    delta = offsets(seed)
    original = shift_docks(delta)
    w = Demonstration(root/f'world-{seed}',speed=0)
    try:
        goal=np.array(WAYPOINTS['point3'])
        for i, joint in enumerate(('base_x','base_y','base_yaw')):
            w.data.qpos[w.model.joint(joint).qposadr[0]]=goal[i]-WAYPOINTS['start'][i]
        mujoco.mj_forward(w.model,w.data)
        w.dock_pose=goal
        w.advance(.5)
        skills=PhysicalSkills(w)
        w.start_capture('pick')
        skills.pick()
        pick=w.finish_capture()
        if not w.holds_screwdriver():
            raise ValueError('teacher failed to hold')
        skills.navigation('point4')
        if not w.holds_screwdriver():
            raise ValueError('teacher dropped in transport')
        w.start_capture('place')
        skills.place()
        place=w.finish_capture()
        pos=w.state()['object_position']
        from adora_harness.physics.scene import STATIONS
        if w.holds_screwdriver() or not np.all(np.abs(np.array(pos[:2])-STATIONS['point4']) < [.105,.13]) or not .46<pos[2]<.60:
            raise ValueError('teacher failed to place')
        for phase,rows in [('pick',pick),('place',place)]:
            np.savez_compressed(root/f'ep{seed:03d}-{phase}.npz',seed=seed,dock_offsets=delta,phase=phase,**rows)
    finally:
        if getattr(w,'sensor_renderer',None) is not None:
            w.sensor_renderer.close()
        w.close()
        WAYPOINTS.update(original)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--directory',type=Path,required=True)
    p.add_argument('--episodes',type=int,default=12)
    p.add_argument('--first-seed',type=int,default=0)
    args=p.parse_args()
    args.directory.mkdir(parents=True,exist_ok=True)
    for seed in range(args.first_seed,args.first_seed+args.episodes):
        try:
            collect(args.directory,seed)
            print('episode saved',seed,flush=True)
        except (RuntimeError,ValueError) as e:
            print('episode rejected',seed,str(e),flush=True)
