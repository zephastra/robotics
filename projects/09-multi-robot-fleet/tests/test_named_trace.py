from fleet_evaluation.named_trace import named_slots
import math

def test_late_model_cannot_take_someone_elses_slot():
    assert named_slots(["a","b"], {"b":[1,2,3]}, 90) == ({"1":[1,2,3]}, {"1":90})
    assert named_slots(["a","b"], {"b":[1,2,3], "a":[7,8,9]}, 100)[0]["1"] == [1,2,3]

def test_bad_pose_is_absent_not_origin():
    assert named_slots(["a"], {"a":[1,2,math.nan]}, 20) == ({}, {})
    assert named_slots(["a"], {"x":[0,0,0]}, 30) == ({}, {})
