# -*- coding: utf-8 -*-
"""G8 hold forensic: name what pries the v9 clamp joints open during accel.
Teleport init (declared) + settle 1 s + the accel phase (5 s) of the hold cycle,
with a full contact watch (ALL tray contacts, not just non-row) and per-0.5 s
dump of retainer qpos + pad world positions. Read-only; no reports dir."""
import json
import sys
from pathlib import Path

ROOT = Path('/home/ziling/projects/010_heterogeneous_robot_workcell')
sys.path[:0] = [str(ROOT / 'src'), str(ROOT / 'experiments')]

import argparse
import mujoco
import numpy as np

from probe_vehicle_rgbd import scene
from w4_plant import LogisticsPlant

_ap = argparse.ArgumentParser()
_ap.add_argument('--world', default=str(ROOT / 'assets/world_p5_candidate_v9_lowclamp.xml'))
_args = _ap.parse_args()
V9 = Path(_args.world)

CLOSED = -0.025
CATCH = 1.9412

model, data, _t, _f, _ = scene(shift=(0., 0.), tray_yaw=0., source_contacts=True,
                               world_path=V9, tray_pos_x=4.55)
plant = LogisticsPlant(model=model, data=data, world=V9)
idx = dict(
    j_slide_x=int(model.jnt_qposadr[model.joint('n_slide_x').id]),
    shoe_drives=[model.actuator(n).id for n in
                 ('c_retainer_-1_drive', 'c_retainer_1_drive')],
    j_ret=[int(model.jnt_qposadr[model.joint(n + '_joint').id])
           for n in ('c_retainer_-1', 'c_retainer_1')],
    pad_geoms=[model.geom(n).id for n in ('c_retainer_-1_shoe', 'c_retainer_1_shoe')],
)
tray_body = model.body('c_payload').id
tj = int(model.jnt_qposadr[int(model.body_jntadr[tray_body])])
tv = int(model.jnt_dofadr[tray_body])


def base_ctrl():
    ctrl = plant.park_control()
    for side, act in plant.wheel_actuators.items():
        ctrl[act] = plant._wheel_rate_torque(side, 0.0)
    return ctrl


def drive_ctrl(v_cmd):
    ctrl = plant.park_control()
    for side, act in plant.wheel_actuators.items():
        ctrl[act] = plant._wheel_rate_torque(side, (v_cmd / 0.04) * signs[side])
    return ctrl


signs = plant._wheel_signs()


def step(ctrl, shoe=CLOSED):
    for a in idx['shoe_drives']:
        ctrl[a] = shoe
    data.ctrl[:] = ctrl
    mujoco.mj_step(model, data)


def geom_name(g):
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(g)) or ('gid_%d' % g)


# teleport init
data.qpos[idx['j_slide_x']] += (6.5 - plant.chassis_x())
mujoco.mj_forward(model, data)
chassis = plant.chassis_x()
g0 = model.geom('c_deck_roller_0').id
ride_z = float(data.geom_xpos[g0][2] + model.geom_size[g0][0])
data.qpos[tj + 0] = chassis + CATCH
data.qpos[tj + 1] = 0.0
data.qpos[tj + 2] = ride_z + 0.05
data.qpos[tj + 3:tj + 7] = (0., 0., 0., 1.)
data.qvel[tv:tv + 6] = 0.
mujoco.mj_forward(model, data)

seen = set()
contacts = []


def watch(phase, t_rel):
    for i in range(data.ncon):
        con = data.contact[i]
        g1, g2 = int(con.geom[0]), int(con.geom[1])
        if tray_body not in (int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])):
            continue
        pair = tuple(sorted((geom_name(g1), geom_name(g2))))
        key = (phase, pair)
        if key in seen:
            continue
        seen.add(key)
        contacts.append(dict(phase=phase, sim_s=round(t_rel, 3),
                             tray_x=round(float(data.qpos[tj + 0]), 4),
                             tray_y=round(float(data.qpos[tj + 1]), 4),
                             g1=pair[0], g2=pair[1], dist=round(float(con.dist), 5)))


def dump(phase, t_rel):
    row = dict(phase=phase, t=round(t_rel, 2),
               tray_x=round(float(data.qpos[tj + 0]), 4),
               tray_y=round(float(data.qpos[tj + 1]), 4),
               ret=[round(float(data.qpos[a]), 4) for a in idx['j_ret']],
               pads=[[round(float(v), 4) for v in data.geom_xpos[g]]
                     for g in idx['pad_geoms']],
               support=plant.tray_support())
    print(json.dumps(row))


# settle 1 s
t0 = float(data.time)
while float(data.time) - t0 < 1.0:
    step(base_ctrl())
    watch('settle', float(data.time) - t0)
dump('settle_end', float(data.time) - t0)
print(json.dumps(dict(contacts=contacts)))
seen.clear()
contacts.clear()

# accel phase 5 s (hold cycle phase 1: 0.02 -> 0.08 m/s ramp)
t0 = float(data.time)
next_sample = 0.0
while float(data.time) - t0 < 5.0:
    t_rel = float(data.time) - t0
    step(drive_ctrl(min(0.08, 0.02 * (t_rel + 0.05))))
    watch('accel', t_rel)
    if t_rel >= next_sample:
        dump('accel', t_rel)
        next_sample += 0.5
print(json.dumps(dict(contacts=contacts)))
print('HOLD_FORENSIC_DONE')
