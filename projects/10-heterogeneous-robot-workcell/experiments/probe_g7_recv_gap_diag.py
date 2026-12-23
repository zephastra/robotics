# -*- coding: utf-8 -*-
"""G7 recv-04 forensic: quantify the deck->receiver transfer gap at station_b.

READ-ONLY diagnostic (declared teleport init, no world/code-of-record changes, no
reports directory): recv-04 showed the production-verbatim unload (EMBARK deck
extension 0.240 + rollers 5.0) dropping the tray onto the floor at the commissioned
dock (end_support=[] tray_z 0.035). This probe measures WHY and whether a
deck-travel configuration could bridge the transfer, vs a world change:
  stage 1  geometry dump before/after the production EMBARK (0.240), then the
           production unload with travel 0.240 -- cross-checks recv-04;
  stage 2  DECK_TRAVEL sweep {0.40, 0.60, 0.90}, each on a FRESH instance, same
           sequence except the travel value.
No thresholds invented: RECEIVED is probe_c_full_chain's own criterion (trailing
edge clears the deck's last crown by 10 mm); fell = tray bottom < 0.5 m (deck
crown ~0.85, floor ~0.04) -- an observation, not a gate.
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
SWEEP = (0.240, 0.40, 0.60, 0.90)


def prefix_geoms(model, prefix):
    return [g for g in range(model.ngeom)
            if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or '').startswith(prefix)]


def build():
    model, data, _t, _f, _ = scene(shift=(0., 0.), tray_yaw=0., source_contacts=True,
                                   world_path=V7, tray_pos_x=4.55)
    plant = LogisticsPlant(model=model, data=data, world=V7)
    tray_jid = int(model.body_jntadr[model.body('c_payload').id])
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
        _tray_unused=tray_jid,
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


def crown_z(model, data, gids):
    return round(min(float(data.geom_xpos[g][2] + model.geom_size[g][0]) for g in gids), 4)


def x_range(data, gids):
    xs = [float(data.geom_xpos[g][0]) for g in gids]
    return [round(min(xs), 4), round(max(xs), 4)]


def geometry(model, data, plant, idx, tag):
    ts = plant.tray_state()
    row = dict(tag=tag, chassis_x=round(plant.chassis_x(), 4),
               deck_x=x_range(data, idx['deck_gids']),
               deck_crown_z=crown_z(model, data, idx['deck_gids']),
               recv_x=x_range(data, idx['recv_gids']),
               recv_crown_z=crown_z(model, data, idx['recv_gids']),
               tray=[round(ts['x_trailing_m'], 4), round(ts['x_leading_m'], 4)],
               tray_z=round(ts['z_bottom_m'], 4),
               support=ts['supported_by'],
               deck_slide=round(float(data.qpos[idx['j_deck_slide']]), 5))
    row['gap_recv_first_minus_deck_last'] = round(row['recv_x'][0] - row['deck_x'][1], 4)
    row['tray_on_deck_slip'] = round(row['tray'][0] - row['deck_x'][0], 4)
    print(json.dumps(row))
    return row


def embark(model, data, plant, idx, travel):
    e0 = float(data.qpos[idx['j_deck_slide']])
    t0 = float(data.time)
    while True:
        el = float(data.time) - t0
        step(model, data, plant, idx, shoe=OPEN_TARGET,
             rollers=float(EMBARK_DECK_ROLLER_SPEED),
             deck=min(travel, DECK_SPEED * el))
        if ((float(data.qpos[idx['j_deck_slide']]) - e0) >= travel - 1e-6
                or el > EMBARK_BUDGET):
            break
    return round(float(data.qpos[idx['j_deck_slide']]) - e0, 5)


def unload_run(model, data, plant, idx, travel):
    t0 = float(data.time)
    received, fell, min_clear = None, None, None
    while float(data.time) - t0 < UNLOAD_BUDGET:
        step(model, data, plant, idx, shoe=OPEN_TARGET,
             rollers=float(UNLOAD_ROLLER_SPEED), deck=travel)
        ts = plant.tray_state()
        deck_last = max(float(data.geom_xpos[g][0]) for g in idx['deck_gids'])
        clear = round(deck_last - ts['x_trailing_m'], 4)
        min_clear = clear if min_clear is None else min(min_clear, clear)
        if ts['z_bottom_m'] < 0.5:
            fell = dict(sim_s=round(float(data.time) - t0, 3),
                        tray_x=round(ts['x_m'], 4), z=round(ts['z_bottom_m'], 4),
                        support=ts['supported_by'])
            break
        if ts['x_trailing_m'] >= deck_last + RECEIVED_CLEAR_MARGIN:
            received = dict(sim_s=round(float(data.time) - t0, 3),
                            trailing=round(ts['x_trailing_m'], 4),
                            deck_last=round(deck_last, 4),
                            support=ts['supported_by'])
            break
    ts = plant.tray_state()
    return dict(travel=travel, received=received, fell=fell,
                min_trailing_clearance_m=min_clear,
                end_tray=[round(ts['x_trailing_m'], 4), round(ts['x_leading_m'], 4)],
                end_z=round(ts['z_bottom_m'], 4), end_support=ts['supported_by'])


def main():
    model, data, plant, idx = build()
    init_at_dock(model, data, plant, idx)
    print(json.dumps(dict(station_b={k: (round(v, 4) if isinstance(v, (int, float))
                                         and not isinstance(v, bool) else str(v))
                                     for k, v in plant.stations['station_b'].items()})))
    geometry(model, data, plant, idx, 'at_dock_pre_extension')
    print(json.dumps(dict(shoes_open=open_shoes(model, data, plant, idx))))
    got = embark(model, data, plant, idx, DECK_TRAVEL)
    print(json.dumps(dict(embark_travel_actual=got, target=DECK_TRAVEL)))
    geometry(model, data, plant, idx, 'after_embark_0.240')
    print(json.dumps(unload_run(model, data, plant, idx, DECK_TRAVEL)))
    for tv in SWEEP[1:]:
        m2, d2, p2, i2 = build()
        init_at_dock(m2, d2, p2, i2)
        open_shoes(m2, d2, p2, i2)
        got = embark(m2, d2, p2, i2, tv)
        row = dict(embark_travel_actual=got, target=tv)
        row.update(unload_run(m2, d2, p2, i2, tv))
        print(json.dumps(row))
    print('GAP_DIAG_DONE')


if __name__ == '__main__':
    main()
