"""Exercise the live driver sequence with only the transport calls substituted."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
import time
import pytest


@pytest.mark.parametrize("failed", ["stage_wait", "acquire", "stage_align", "reserve", ""])
def test_no_alignment_before_ownership(failed):
    src = Path(__file__).resolve().parents[1]/"src/fleet_ros/fleet_ros/staged_crossing.py"
    klass = next(k for k in ast.parse(src.read_text()).body if getattr(k,"name","")=="StagedCrossing")
    run = next(m for m in klass.body if getattr(m,"name","")=="run")
    scope = dict(time=time)
    exec(compile(ast.Module(body=[run], type_ignores=[]),str(src),"exec"),scope)
    order = []
    def stage(label):
        order.append(label)
        return NS(ok=label!=failed,elapsed_s=0.)
    spec = NS(wait_node="a",align_node="b",exit_node="c",release_node="d")
    driver = NS(dspec=spec,timeout_s=60.,expected_passage_s=1.,
        nav_client=NS(wait_for_server=lambda **kw: True),
        policy=NS(run_deadline=lambda start,s:start+s, after_queue=lambda d,*args:d,
                  reserve_ok=lambda *a:stage("reserve").ok, reserve_detail=lambda *a:"reserve"),
        drive_to=lambda node,label:stage(label), _set_stage=lambda *a,**kw:NS(ok=False),
        acquire=lambda:stage("acquire"),confirm_clear=lambda:stage("release"),report=lambda:order)
    scope["STOP_RUN_DEADLINE"]="deadline"
    want=["stage_wait","acquire","stage_align","reserve","stage_cross","stage_release","release"]
    assert scope["run"](driver)==(want[:want.index(failed)+1] if failed else want)


@pytest.mark.parametrize("side", [-1,1])
def test_exit_points_down_outbound_lane_only(side):
    import math
    from fleet_core.geometry import passage_pose
    exit_node = NS(x=side*2.5,y=-1.4,yaw=side*math.pi/2)
    release = NS(x=side*4.5,y=-1.4,yaw=side*math.pi/2)
    x,y,a = passage_pose(exit_node, release)
    assert (x,y)==(exit_node.x,exit_node.y)
    assert (math.cos(a),math.sin(a)) == pytest.approx((side,0.))
    assert passage_pose(release,None)==(release.x,release.y,release.yaw)
    assert passage_pose(exit_node,exit_node)==(x,y,exit_node.yaw)
