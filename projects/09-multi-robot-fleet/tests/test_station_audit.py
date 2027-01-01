from fleet_evaluation.named_trace import station_audit


def fixture():
    frames = [dict(mono=i/50, ns=i*20000000, poses={"a":[1.,2.,0.]}) for i in range(201)]
    events = [dict(mono=.1, kind="leg_issued",subject="task",
                   data=dict(robot="a",leg="pick_service-1",station="A",service_duration_s=2.)),
              dict(mono=3.9, kind="picked",subject="task",data=dict(robot="a"))]
    return frames, events, {"A":{"x":1., "y":2.}}


def test_proof_requires_full_rest_and_service():
    f,e,s = fixture()
    assert station_audit(f,e,s)[0]["ok"]
    for pose in [[1.16,2,0], [1,2,.21], [1.01,2,0]]:
        f,e,s = fixture()
        f[130]["poses"]["a"] = pose
        assert not station_audit(f,e,s)[0]["ok"]
    assert not station_audit(f,e[1:],s)[0]["ok"]
    assert not station_audit(f[:130],e,s)[0]["ok"]
    f,e,s = fixture()
    e[0]["data"]["service_duration_s"] = 3
    assert not station_audit(f,e,s)[0]["ok"]
