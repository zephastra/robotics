# -*- coding: utf-8 -*-
"""G8 transfer forensic (driven state): WHY does the v8 unload crawl stall at
tray center ~11.69 (recv-05: 2.2 mm/s vs v7's clean 14.4 mm/s)?

Full recv sequence on v8 (teleport x=6.5, dock law VERBATIM, EMBARK 0.240,
unload rollers 5.0, 40 s observation), with a contact watch from dock onward:
every NEW tray contact with a NON-roller-row geom is named, plus a per-0.5 s
trace of tray x/y/z, deck slide/y, retainer qpos. Read-only diagnostic; no
reports dir; declared teleport init."""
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
from probe_c_full_chain import (UNLOAD_ROLLER_SPEED, DECK_SPEED, DECK_TRAVEL,
                                EMBARK_DECK_ROLLER_SPEED, EMBARK_BUDGET,
                                UNLOAD_BUDGET)

_ap = argparse.ArgumentParser()
_ap.add_argument('--world', default=str(ROOT / 'assets/world_p5_candidate_v8_clear_unload.xml'))
_args = _ap.parse_args()
V8 = Path(_args.world)

START_X = 6.5
CATCH = 1.9412
OPEN_TARGET = 1.5708
OBS_S = 40.0
ROW_PREFIXES = ('c_deck_roller', 'c_recv_roller')


def prefix_geoms(model, prefix):
    return [g for g in range(model.ngeom)
            if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or '').startswith(prefix)]


model, data, _t, _f, _ = scene(shift=(0., 0.), tray_yaw=0., source_contacts=True,
                               world_path=V8, tray_pos_x=4.55)
plant = LogisticsPlant(model=model, data=data, world=V8)
DOCK_X = float(plant.stations['station_b']['dock_x_m'])
signs = plant._wheel_signs()
idx = dict(
    j_slide_x=int(model.jnt_qposadr[model.joint('n_slide_x').id]),
    j_slide_y=int(model.jnt_qposadr[model.joint('n_slide_y').id]),
    j_deck_y=int(model.jnt_qposadr[model.joint('c_deck_slide_y').id]),
    deck_drive=model.actuator('c_deck_drive').id,
    j_deck_slide=int(model.jnt_qposadr[model.joint('c_deck_slide').id]),
    unload_ids=[i for i in range(model.nu)
                if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or ''
                    ).startswith(ROW_PREFIXES)],
    shoe_drives=[model.actuator(n).id for n in
                 ('c_retainer_-1_drive', 'c_retainer_1_drive')],
    j_ret=[int(model.jnt_qposadr[model.joint(n + '_joint').id])
           for n in ('c_retainer_-1', 'c_retainer_1')],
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


def step(ctrl, shoe=None, rollers=None, deck=None):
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


def tray_state():
    return float(data.qpos[tj + 0]), float(data.qpos[tj + 1]), float(data.qpos[tj + 2])


# teleport init (declared, same as pair probe)
data.qpos[idx['j_slide_x']] += (START_X - plant.chassis_x())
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
new_contacts = []
trace = []
next_sample = 0.0


def watch(t_rel, phase):
    for i in range(data.ncon):
        con = data.contact[i]
        g1, g2 = int(con.geom[0]), int(con.geom[1])
        if tray_body not in (int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])):
            continue
        n1, n2 = geom_name(g1), geom_name(g2)
        if n1.startswith(ROW_PREFIXES) and n2.startswith(ROW_PREFIXES):
            continue
        if n1.startswith(ROW_PREFIXES):
            other = n2
        elif n2.startswith(ROW_PREFIXES):
            other = n1
        else:
            other = n1 + '|' + n2
        if other not in seen:
            seen.add(other)
            new_contacts.append(dict(phase=phase, sim_s=round(t_rel, 3),
                                     tray_x=round(float(data.qpos[tj + 0]), 4),
                                     tray_y=round(float(data.qpos[tj + 1]), 4),
                                     geom=other, dist=round(float(con.dist), 5)))




# dial-skeleton phase 1: settle 1 s with shoe-close re-assertion -- LOAD-BEARING.
# The first g8 forensic run dropped this (recv-01/02 fault re-committed): at
# t=0 the shoes are at home-open (1.5708, ~0.5 s to close) and the drive-start
# torque step threw the still-settling tray rearward off the deck.
t_s = float(data.time)
while float(data.time) - t_s < 1.0:
    step(base_ctrl(), shoe=-0.025)
    watch(float(data.time) - t_s, 'settle')

# approach: dock law VERBATIM
t0 = float(data.time)
while abs(plant.chassis_x() - DOCK_X) > 0.02:
    if float(data.time) - t0 > 180.0:
        print(json.dumps(dict(verdict='DRIVE_DEADLINE')))
        sys.exit(1)
    err = DOCK_X - plant.chassis_x()
    if abs(err) > 0.5:
        cmd = np.sign(err) * min(0.15, abs(err) / .4 + .01)
    else:
        cmd = np.sign(err) * min(0.05, abs(err) / .4 + .005)
    step(drive_ctrl(cmd), shoe=-0.025)
    watch(float(data.time) - t0, 'approach')
print(json.dumps(dict(dock=True, chassis_x=round(plant.chassis_x(), 4))))

# shoes open convergence
for _ in range(6000):
    step(base_ctrl(), shoe=OPEN_TARGET)
    if all(float(data.qpos[a]) >= 1.5 for a in idx['j_ret']):
        break

# EMBARK
e0 = float(data.qpos[idx['j_deck_slide']])
t_e = float(data.time)
while True:
    el = float(data.time) - t_e
    step(base_ctrl(), shoe=OPEN_TARGET, rollers=float(EMBARK_DECK_ROLLER_SPEED),
         deck=min(DECK_TRAVEL, DECK_SPEED * el))
    watch(el, 'embark')
    if ((float(data.qpos[idx['j_deck_slide']]) - e0) >= DECK_TRAVEL - 1e-6
            or el > EMBARK_BUDGET):
        break
print(json.dumps(dict(embark_actual=round(float(data.qpos[idx['j_deck_slide']]) - e0, 5))))

# UNLOAD with trace
t_u = float(data.time)
lost = False
while float(data.time) - t_u < OBS_S:
    step(base_ctrl(), shoe=OPEN_TARGET, rollers=float(UNLOAD_ROLLER_SPEED),
         deck=DECK_TRAVEL)
    t_rel = float(data.time) - t_u
    watch(t_rel, 'unload')
    if t_rel >= next_sample:
        tx, ty, tz = tray_state()
        trace.append(dict(t=round(t_rel, 1), tray_x=round(tx, 4), tray_y=round(ty, 4),
                          tray_z=round(tz, 4),
                          deck_y=round(float(data.qpos[idx['j_deck_y']]), 5),
                          ret=[round(float(data.qpos[a]), 4) for a in idx['j_ret']],
                          support=plant.tray_support()))
        next_sample += 0.5
    if plant.tray_support() == ['receiver_band']:
        break
    if t_rel > 2.0 and plant.tray_support() == []:
        lost = True
        break
print(json.dumps(dict(new_non_row_contacts=new_contacts)))
print(json.dumps(dict(tray_lost=lost)))
print(json.dumps(dict(unload_trace=trace)))
print(json.dumps(dict(final=dict(tray_x=round(float(data.qpos[tj + 0]), 4),
                                 support=plant.tray_support()))))
print('TRANSFER_FORENSIC_DONE')
