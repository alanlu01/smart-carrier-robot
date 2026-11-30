"""Different same-class objects cannot share a single distance history."""
import math
from types import SimpleNamespace
from hailo_vision.semantic_association import TargetRangeHistory, range_association


def target(angle=0.,width=100.,cls=0):
    return dict(id=cls,angle=angle,bbox_width=width,score=.8)


def test_two_people_have_separate_near_history_and_immediate_approach_stop():
    h=TargetRangeHistory();h.begin_frame(100.)
    near,a=h.observe(target(-10.),.4,100.)
    far,b=h.observe(target(10.),2.,100.)
    assert a!=b and near==.4 and far==2.
    h.begin_frame(100.1)
    assert h.observe(target(10.5),.3,100.1)==(.3,b)
    assert h.observe(target(-10.5),2.,100.1)==(.4,a)


def test_expired_or_ambiguous_targets_never_inherit_old_near_distance():
    h=TargetRangeHistory();h.begin_frame(100.)
    h.observe(target(-2.),.4,100.);h.observe(target(2.),.4,100.)
    h.begin_frame(100.1)
    assert h.observe(target(),2.,100.1)[0]==2.
    h.begin_frame(101.)
    assert h.observe(target(),3.,101.)[0]==3.


def test_second_nearest_behavior_is_preserved_and_support_is_diagnostic():
    scan=SimpleNamespace(angle_min=0.,angle_increment=2*math.pi/1800,
        ranges=[3.]*1800,range_max=10.)
    scan.ranges[899]=.4;scan.ranges[900]=.42
    distance,detail=range_association(target(),scan)
    assert abs(distance-.42)<1e-6 and detail['near_cluster_support']==2
    assert detail['valid_beams']>2 and detail['reason']=='second_nearest'


def test_wide_frame_near_chair_diagnostic_does_not_replace_actual_stop_distance():
    scan=SimpleNamespace(angle_min=0.,angle_increment=2*math.pi/1800,
        ranges=[3.]*1800,range_max=10.)
    for index in range(799,811):scan.ranges[index]=.536
    distance,detail=range_association(target(width=520.,cls=4),scan)
    assert distance==.536  # Shadow candidate must NEVER loosen a real near stop.
    assert detail['diagnostic_only'] and detail['bbox_width_fraction']==.812
    assert abs(detail['selected_center_offset_deg'])>10.
    assert detail['range_groups'][0]['beams']==12
    assert detail['center_supported_candidate']['center_candidate_m']==3.
    assert detail['range_group_count']==2


def test_distance_history_diagnostic_is_bounded_and_no_range_stays_unavailable():
    h=TargetRangeHistory()
    for i in range(10):
        h.begin_frame(100.+i*.1);_,key=h.observe(target(),1.+i*.01,100.+i*.1)
    assert h.diagnostics(key)==dict(distance_history_samples=5,distance_history_span_m=.04)
    scan=SimpleNamespace(angle_min=0.,angle_increment=math.pi/180,
        ranges=[float('inf')]*360,range_max=12.)
    assert range_association(target(),scan)[0] is None
