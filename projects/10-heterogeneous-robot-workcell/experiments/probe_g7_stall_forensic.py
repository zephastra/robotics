# -*- coding: utf-8 -*-
"""G7 stall forensic: NAME the geometry that blocks the tray during unload.

Read-only diagnostic. Runs the V1 production sequence (EMBARK 0.240, shoes open,
unload rollers 5.0, 12 s) at the recv dock and, during unload, records every NEW
contact the tray makes with a geom that is NOT a roller-row member (rows:
c_deck_roller / c_recv_roller), then dumps the full tray contact list at the
final stalled state plus the tray pose. Purpose: turn "tray stalls at ~11.71"
into "tray stalls against <named geom> at <contact position>"."""
import json
import sys
from pathlib import Path

ROOT = Path('/home/ziling/projects/010_heterogeneous_robot_workcell')
sys.path[:0] = [str(ROOT / 'src'), str(ROOT / 'experiments')]

import mujoco

from probe_vehicle_rgbd import scene
from w4_plant import LogisticsPlant
from probe_c_full_chain import (UNLOAD_ROLLER_SPEED, DECK_SPEED, DECK_TRAVEL,
                                EMBARK_DECK_ROLLER_SPEED, EMBARK_BUDGET,
                                UNLOAD_BUDGET)

import argparse
_ap = argparse.ArgumentParser()
_ap.add_argument('--world', default=str(ROOT / 'assets/world_p5_candidate_v7_hinged_retainer.xml'))
_args = _ap.parse_args()
V7 = Path(_args.world)
DOCK_X = 9.6237
CATCH = 1.9412
OPEN_TARGET = 1.5708

ROW_PREFIXES = ('c_deck_roller', 'c_recv_roller')


def prefix_geoms(model, prefix):
    return [g for g in range(model.ngeom)
            if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or '').startswith(prefix)]


model, data, _t, _f, _ = scene(shift=(0., 0.), tray_yaw=0., source_contacts=True,
                               world_path=V7, tray_pos_x=4.55)
plant = LogisticsPlant(model=model, data=data, world=V7)
idx = dict(
    j_slide_x=int(model.jnt_qposadr[model.joint('n_slide_x').id]),
    j_deck_slide=int(model.jnt_qposadr[model.joint('c_deck_slide').id]),
    deck_drive=model.actuator('c_deck_drive').id,
    deck_gids=prefix_geoms(model, 'c_deck_roller'),
    unload_ids=[i for i in range(model.nu)
                if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or ''
                    ).startswith(ROW_PREFIXES)],
    shoe_drives=[model.actuator(n).id for n in
                 ('c_retainer_-1_drive', 'c_retainer_1_drive')],
)
tray_body = model.body('c_payload').id


def base_ctrl():
    ctrl = plant.park_control()
    for side, act in plant.wheel_actuators.items():
        ctrl[act] = plant._wheel_rate_torque(side, 0.0)
    return ctrl


def step(shoe=None, rollers=None, deck=None):
    ctrl = base_ctrl()
    if shoe is not None:
        for a in idx['shoe_drives']:
            ctrl[a] = shoe
    if rollers is not None:
        for a in idx['unload_ids']:
            ctrl[a] = rollers
    if deck is not None:
        ctrl[idx['deck_drive']] = deck
    data.ctrl[:] = ctrl
    mujoco.mj_step(model, data)


def geom_name(g):
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(g)) or ('gid_%d' % g)


def tray_pos():
    return float(data.qpos[int(model.jnt_qposadr[int(model.body_jntadr[tray_body])])])


# teleport init
data.qpos[idx['j_slide_x']] += (DOCK_X - plant.chassis_x())
mujoco.mj_forward(model, data)
chassis = plant.chassis_x()
g0 = idx['deck_gids'][0]
ride_z = float(data.geom_xpos[g0][2] + model.geom_size[g0][0])
tj = int(model.jnt_qposadr[int(model.body_jntadr[tray_body])])
tv = int(model.jnt_dofadr[int(model.body_jntadr[tray_body])])
data.qpos[tj + 0] = chassis + CATCH
data.qpos[tj + 1] = 0.0
data.qpos[tj + 2] = ride_z + 0.05
data.qpos[tj + 3:tj + 7] = (0., 0., 0., 1.)
data.qvel[tv:tv + 6] = 0.
mujoco.mj_forward(model, data)

# shoes open convergence
for _ in range(6000):
    step(shoe=OPEN_TARGET)
    if all(float(data.qpos[int(model.jnt_qposadr[model.joint(n + '_joint').id])]) >= 1.5
           for n in ('c_retainer_-1', 'c_retainer_1')):
        break

# embark 0.240
e0 = float(data.qpos[idx['j_deck_slide']])
t0 = float(data.time)
while True:
    el = float(data.time) - t0
    step(shoe=OPEN_TARGET, rollers=float(EMBARK_DECK_ROLLER_SPEED),
         deck=min(DECK_TRAVEL, DECK_SPEED * el))
    if ((float(data.qpos[idx['j_deck_slide']]) - e0) >= DECK_TRAVEL - 1e-6
            or el > EMBARK_BUDGET):
        break
print(json.dumps(dict(embark_actual=round(float(data.qpos[idx['j_deck_slide']]) - e0, 5))))

# unload with contact watch
t0 = float(data.time)
seen_pairs = set()
new_contacts = []
trace = []
next_sample = 0.0
while float(data.time) - t0 < UNLOAD_BUDGET:
    step(shoe=OPEN_TARGET, rollers=float(UNLOAD_ROLLER_SPEED), deck=DECK_TRAVEL)
    for i in range(data.ncon):
        con = data.contact[i]
        g1, g2 = int(con.geom[0]), int(con.geom[1])
        b1, b2 = int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])
        if tray_body not in (b1, b2):
            continue
        n1, n2 = geom_name(g1), geom_name(g2)
        if n1.startswith(ROW_PREFIXES) and n2.startswith(ROW_PREFIXES):
            continue
        one_is_row = n1.startswith(ROW_PREFIXES) or n2.startswith(ROW_PREFIXES)
        other = n2 if n1.startswith(ROW_PREFIXES) else (n1 if n2.startswith(ROW_PREFIXES) else None)
        if not one_is_row:
            pair = tuple(sorted((n1, n2)))
            if pair not in seen_pairs:
                seen_pairs.add(pair)
                new_contacts.append(dict(sim_s=round(float(data.time) - t0, 3),
                                         tray_x=round(tray_pos(), 4),
                                         g1=n1, g2=n2,
                                         dist=round(float(con.dist), 5)))
    t = float(data.time) - t0
    if t >= next_sample:
        trace.append(dict(t=round(t, 2), tray_x=round(tray_pos(), 4),
                          support=plant.tray_support()))
        next_sample += 1.0
print(json.dumps(dict(new_non_row_contacts=new_contacts)))
print(json.dumps(dict(unload_trace=trace)))
final = []
for i in range(data.ncon):
    con = data.contact[i]
    g1, g2 = int(con.geom[0]), int(con.geom[1])
    if tray_body not in (int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])):
        continue
    final.append(dict(g1=geom_name(g1), g2=geom_name(g2),
                      pos=[round(float(v), 4) for v in con.pos],
                      dist=round(float(con.dist), 5)))
quat = data.qpos[tj + 3:tj + 7]
print(json.dumps(dict(final_state=dict(tray_x=round(tray_pos(), 4),
                                       tray_quat=[round(float(v), 4) for v in quat],
                                       support=plant.tray_support()),
                       final_contacts=final)))
print('STALL_DIAG_DONE')
