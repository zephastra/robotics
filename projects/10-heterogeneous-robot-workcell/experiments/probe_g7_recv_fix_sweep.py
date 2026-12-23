# -*- coding: utf-8 -*-
"""G7 recv fix sweep: is the deck->receiver handover repairable by CONFIG only?

READ-ONLY diagnostic chain (declared teleport init at the recv-03/04 dock x
9.6237, no world/code-of-record changes, no reports directory). Evidence so far
(gap diag 72bfeb3a): production unload (EMBARK 0.240 idle-rollers, shoes open,
12 s) cannot deliver the tray -- deck-extension recoil backs the chassis up
0.218 m (park does not hold against the deck servo reaction), the tray crawls at
~14 mm/s (needs ~30+ s to clear), and larger travels make it WORSE (tray slides
off the deck's rear while embark rollers idle). This sweep tests the config-only
fix candidates, production verdict criterion (trailing edge clears deck's last
crown by 10 mm) unchanged:

  V1_prod         travel 0.240, shoes open, embark rollers idle, budget 12   (cross-check)
  V2_shoe_embark  travel 0.240, shoes CLOSED through embark (rear guards hold
                  the tray against the recoil slip), open at unload, budget 45
  V3_carry_closed travel 0.240, shoes CLOSED throughout, embark rollers spun
                  at the deck extension surface speed so the tray rides WITH the
                  deck, budget 45
  V4_no_embark    no extension at all, shoes CLOSED throughout, unload rollers
                  only, budget 45 -- tests whether the 0.11 m gap (tray 0.13 m)
                  is bridgeable at crawl speed without any extension.

Budget 45 s is a diagnostic observation window, not a threshold change: the
commissioned family budget stays 12 s and any fix that needs >12 s must say so.
"""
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
                                UNLOAD_BUDGET, RECEIVED_CLEAR_MARGIN)

V7 = ROOT / 'assets/world_p5_candidate_v7_hinged_retainer.xml'
DOCK_X = 9.6237
CATCH = 1.9412
OPEN_TARGET = 1.5708
CLOSE_TARGET = -0.025
OBS_WINDOW_S = 45.0


def prefix_geoms(model, prefix):
    return [g for g in range(model.ngeom)
            if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or '').startswith(prefix)]


def build():
    model, data, _t, _f, _ = scene(shift=(0., 0.), tray_yaw=0., source_contacts=True,
                                   world_path=V7, tray_pos_x=4.55)
    plant = LogisticsPlant(model=model, data=data, world=V7)
    idx = dict(
        j_slide_x=int(model.jnt_qposadr[model.joint('n_slide_x').id]),
        j_deck_slide=int(model.jnt_qposadr[model.joint('c_deck_slide').id]),
        deck_drive=model.actuator('c_deck_drive').id,
        deck_gids=prefix_geoms(model, 'c_deck_roller'),
        recv_gids=prefix_geoms(model, 'c_recv_roller'),
        unload_ids=[i for i in range(model.nu)
                    if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or ''
                        ).startswith(('c_deck_roller', 'c_recv_roller'))],
        j_ret=[int(model.jnt_qposadr[model.joint(n + '_joint').id])
               for n in ('c_retainer_-1', 'c_retainer_1')],
        shoe_drives=[model.actuator(n).id for n in
                     ('c_retainer_-1_drive', 'c_retainer_1_drive')],
    )
    return model, data, plant, idx


def base_ctrl(plant):
    ctrl = plant.park_control()
    for side, act in plant.wheel_actuators.items():
        ctrl[act] = plant._wheel_rate_torque(side, 0.0)
    return ctrl


def step(model, data, plant, idx, shoe=None, rollers=None, deck=None):
    ctrl = base_ctrl(plant)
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


def init_at_dock(model, data, plant, idx):
    data.qpos[idx['j_slide_x']] += (DOCK_X - plant.chassis_x())
    mujoco.mj_forward(model, data)
    chassis = plant.chassis_x()
    g0 = idx['deck_gids'][0]
    ride_z = float(data.geom_xpos[g0][2] + model.geom_size[g0][0])
    tray_jid = int(model.body_jntadr[model.body('c_payload').id])
    tj = int(model.jnt_qposadr[tray_jid])
    tv = int(model.jnt_dofadr[tray_jid])
    data.qpos[tj + 0] = chassis + CATCH
    data.qpos[tj + 1] = 0.0
    data.qpos[tj + 2] = ride_z + 0.05
    data.qpos[tj + 3:tj + 7] = (0., 0., 0., 1.)
    data.qvel[tv:tv + 6] = 0.
    mujoco.mj_forward(model, data)


def open_shoes(model, data, plant, idx):
    for _ in range(6000):
        step(model, data, plant, idx, shoe=OPEN_TARGET)
        if all(float(data.qpos[a]) >= 1.5 for a in idx['j_ret']):
            break
    return [round(float(data.qpos[a]), 4) for a in idx['j_ret']]


def close_shoes(model, data, plant, idx, hold_s=2.0):
    t0 = float(data.time)
    while float(data.time) - t0 < hold_s:
        step(model, data, plant, idx, shoe=CLOSE_TARGET)
    return [round(float(data.qpos[a]), 4) for a in idx['j_ret']]


def deck_roller_rate_for(model, idx, surface_mps):
    r = float(model.geom_size[idx['deck_gids'][len(idx['deck_gids']) // 2]][0])
    return surface_mps / r if r > 0 else 0.0


def embark(model, data, plant, idx, travel, shoe, roller_rate):
    e0 = float(data.qpos[idx['j_deck_slide']])
    c0 = plant.chassis_x()
    t0 = float(data.time)
    while True:
        el = float(data.time) - t0
        step(model, data, plant, idx, shoe=shoe, rollers=roller_rate,
             deck=min(travel, DECK_SPEED * el))
        if ((float(data.qpos[idx['j_deck_slide']]) - e0) >= travel - 1e-6
                or el > EMBARK_BUDGET):
            break
    return dict(travel_actual=round(float(data.qpos[idx['j_deck_slide']]) - e0, 5),
                chassis_recoil_m=round(plant.chassis_x() - c0, 4),
                embark_sim_s=round(float(data.time) - t0, 3))


def unload_run(model, data, plant, idx, travel, shoe, budget):
    t0 = float(data.time)
    c0 = plant.chassis_x()
    received, fell, min_clear = None, None, None
    while float(data.time) - t0 < budget:
        step(model, data, plant, idx, shoe=shoe,
             rollers=float(UNLOAD_ROLLER_SPEED),
             deck=(travel if travel > 0 else None))
        ts = plant.tray_state()
        deck_last = max(float(data.geom_xpos[g][0]) for g in idx['deck_gids'])
        clear = round(deck_last - ts['x_trailing_m'], 4)
        min_clear = clear if min_clear is None else min(min_clear, clear)
        if ts['z_bottom_m'] < 0.5:
            fell = dict(sim_s=round(float(data.time) - t0, 3),
                        tray_x=round(ts['x_m'], 4), z=round(ts['z_bottom_m'], 4))
            break
        if ts['x_trailing_m'] >= deck_last + RECEIVED_CLEAR_MARGIN:
            received = dict(sim_s=round(float(data.time) - t0, 3),
                            support=ts['supported_by'])
            break
    ts = plant.tray_state()
    return dict(received=received, fell=fell, min_trailing_clearance_m=min_clear,
                chassis_drift_m=round(plant.chassis_x() - c0, 4),
                end_tray_x=round(ts['x_m'], 4), end_z=round(ts['z_bottom_m'], 4),
                end_support=ts['supported_by'])


def variant(name, travel, shoe_embark, embark_roller_rate, shoe_unload, budget):
    model, data, plant, idx = build()
    init_at_dock(model, data, plant, idx)
    shoes0 = open_shoes(model, data, plant, idx)
    if shoe_embark == CLOSE_TARGET:
        shoes0 = close_shoes(model, data, plant, idx)
    emb = (embark(model, data, plant, idx, travel, shoe_embark, embark_roller_rate)
           if travel > 0 else dict(travel_actual=0.0, chassis_recoil_m=0.0,
                                   embark_sim_s=0.0))
    res = unload_run(model, data, plant, idx, travel, shoe_unload, budget)
    row = dict(variant=name, shoes_at_start=shoes0, embark=emb, unload=res,
               verdict=('RECEIVED' if res['received']
                        else ('FELL' if res['fell'] else 'NO_TRANSFER_IN_WINDOW')))
    print(json.dumps(row))
    return row


def main():
    print(json.dumps(dict(constants=dict(DECK_TRAVEL=DECK_TRAVEL, DECK_SPEED=DECK_SPEED,
                                         UNLOAD_ROLLER_SPEED=UNLOAD_ROLLER_SPEED,
                                         EMBARK_DECK_ROLLER_SPEED=EMBARK_DECK_ROLLER_SPEED,
                                         UNLOAD_BUDGET=UNLOAD_BUDGET,
                                         OBS_WINDOW_S=OBS_WINDOW_S,
                                         RECEIVED_CLEAR_MARGIN=RECEIVED_CLEAR_MARGIN))))
    carry = None
    model, data, plant, idx = build()
    init_at_dock(model, data, plant, idx)
    carry = round(deck_roller_rate_for(model, idx, DECK_SPEED), 3)
    print(json.dumps(dict(embark_carry_rate_rad_s=carry)))
    variant('V1_prod', DECK_TRAVEL, OPEN_TARGET, float(EMBARK_DECK_ROLLER_SPEED),
            OPEN_TARGET, UNLOAD_BUDGET)
    variant('V2_shoe_embark', DECK_TRAVEL, CLOSE_TARGET, float(EMBARK_DECK_ROLLER_SPEED),
            OPEN_TARGET, OBS_WINDOW_S)
    variant('V3_carry_closed', DECK_TRAVEL, CLOSE_TARGET, float(carry),
            CLOSE_TARGET, OBS_WINDOW_S)
    variant('V4_no_embark', 0.0, CLOSE_TARGET, 0.0, CLOSE_TARGET, OBS_WINDOW_S)
    print('FIX_SWEEP_DONE')


if __name__ == '__main__':
    main()
