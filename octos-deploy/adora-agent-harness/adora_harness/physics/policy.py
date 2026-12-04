"""Closed-loop, six-axis policy execution in MuJoCo. The harness owns success."""
import base64
import io
import time

import httpx
import numpy as np
from PIL import Image

from .scene import ARM_NAMES, STATIONS

JOINTS = [*ARM_NAMES, 'gripper']
PERIOD = .1
MAX_STEP = np.array([.15] * 5 + [.3])
TASK = {'pick': 'Grasp the red and yellow screwdriver by its handle and lift it.',
        'place': 'Release the screwdriver inside the green basket.'}


def parse_action(reply, backend, observation_id, current, limits):
    if not isinstance(reply, dict) or reply.get('id') != observation_id or reply.get('backend') != backend:
        raise ValueError('policy_response_mismatch')
    raw = reply.get('actions')
    if not isinstance(raw, list) or not 1 <= len(raw) <= 64:
        raise ValueError('policy_action_chunk_length')
    actions = np.asarray(raw)
    if actions.shape != (len(raw), 6) or actions.dtype.kind not in 'fiu' or not np.isfinite(actions).all():
        raise ValueError('policy_actions_must_be_finite_Hx6')
    target = actions[0]
    if (target < limits[:, 0]).any() or (target > limits[:, 1]).any():
        raise ValueError('policy_joint_limit')
    if (np.abs(target-current) > MAX_STEP).any():
        raise ValueError('policy_step_too_large')
    return target


def thumbnail(image):
    return np.asarray(image.convert('RGB').resize((64, 48)), dtype=np.float32) / 255.


def run_policy(skills, phase, backend, url, operation_id):
    world = skills.w
    limits = world.model.actuator_ctrlrange[[*world.arm_u, world.grip_u]]
    if phase == 'place' and not world.holds_screwdriver():
        raise ValueError('no_verified_payload')
    if phase == 'pick':
        skills.grasped = False
        world.grip(.70)  # Match the open, empty starting gripper used in the demonstrations.
    prediction = None
    with httpx.Client(timeout=15, trust_env=False) as client:
        for step in range(120):
            if world.cancelled():
                raise InterruptedError('simulation stopped')
            frames = {name: world.frame(name) for name in ('chest', 'wrist')}
            if prediction is not None:
                # Descriptive pixel error, not evidence of a grasp.
                actual = thumbnail(Image.fromarray(frames['wrist']['rgb']))
                world.event('wam_forecast', step=step, wrist_rgb_mae=float(np.abs(actual-prediction).mean()))
            if step:
                if phase == 'pick' and world.holds_screwdriver():
                    try:
                        lifted = np.median(world.locate('driver')[:, 2]) > .62
                    except ValueError:
                        lifted = False
                    if lifted:
                        world.move_arm([0,-1.35,1,.8,0], duration=1.3)
                        world.advance(.8)
                        skills.grasped = world.holds_screwdriver()
                        if skills.grasped:
                            world.capture('grasp-retention')
                            return
                        raise RuntimeError('policy_payload_lost')
                if phase == 'place' and not world.holds_screwdriver():
                    with world.lock:
                        pos = world.data.body('screwdriver').xpos.copy()
                        open_gripper = world.data.qpos[world.grip_q] > .32
                    if open_gripper and np.all(np.abs(np.array(pos[:2])-STATIONS['point4']) < [.105,.13]) and .46 < pos[2] < .60:
                        world.advance(.5)
                        world.move_arm(world.home)
                        skills.grasped = False
                        return
            with world.lock:
                q = np.r_[world.arm(), world.data.qpos[world.grip_q]]
            identity = f'{operation_id}/{step}'
            payload = dict(version=1, id=identity, backend=backend, phase=phase, instruction=TASK[phase],
                           joint_names=JOINTS, q_rad=q.tolist(), dt_s=PERIOD,
                           image_sim_time_s={k:f['sim_time'] for k,f in frames.items()},
                           images={k:base64.b64encode(f['jpeg']).decode('ascii') for k,f in frames.items()})
            start = time.monotonic()
            response = client.post(url, json=payload)
            response.raise_for_status()
            reply = response.json()
            target = parse_action(reply, backend, identity, q, limits)
            if backend == 'wam':
                data = base64.b64decode(reply['next_wrist_jpeg'], validate=True)
                with Image.open(io.BytesIO(data)) as img:
                    prediction = thumbnail(img)
            if world.cancelled() or world.collision_error:
                raise RuntimeError('policy_motion_interrupted')
            with world.lock:
                current = np.r_[world.arm(), world.data.qpos[world.grip_q]]
                if np.any(np.abs(target-current) > MAX_STEP):
                    raise RuntimeError('policy_observation_stale')
                if phase == 'pick' and target[-1] < current[-1]-.01:
                    skills.inject_grip_fault()
                world.data.ctrl[world.arm_u] = target[:-1]
                world.data.ctrl[world.grip_u] = target[-1]
            world.event('policy_action', backend=backend, phase=phase, id=identity,
                        q_target_rad=target.tolist(), inference_ms=round(1000*(time.monotonic()-start)))
            world.advance(PERIOD)
    if phase == 'pick' and np.max(np.abs(world.model.actuator_forcerange[world.grip_u])) <= .004 and not world.holds_screwdriver():
        raise RuntimeError('grip_force_insufficient')
    raise RuntimeError('policy_step_budget_exhausted')
