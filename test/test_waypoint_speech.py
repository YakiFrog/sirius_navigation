"""Arrival speech cannot delay navigation, repeat during holds, or invoke commands."""
import queue
import threading
import time
from types import SimpleNamespace as NS
import pytest
from std_msgs.msg import String
from sirius_navigation.move_goal import Nav2GoalClient, Waypoint
from sirius_navigation.waypoint_speech import normalize_speech, WaypointSpeechBridge


def client():
    c=object.__new__(Nav2GoalClient)
    c.count=c.loop_count=0;c.default_threshold=2.
    c._paused_by_user=c._cancelled_by_user=c._person_area_stop_active=False
    c._waiting_until=None
    c.waypoints=[Waypoint(1,0,0,0,speech='こんにちは')]
    c.messages=[];c.speech_publisher=NS(publish=lambda m:c.messages.append(m.data))
    c.get_logger=lambda:NS(info=lambda *a,**k:None,warning=lambda *a,**k:None)
    c.tfBuffer=NS(get_latest_common_time=lambda *a:None,
        lookup_transform=lambda *a:NS(transform=NS(translation=NS(x=0.,y=0.))))
    c.send_goal=lambda:None
    return c


def test_arrival_emits_once_and_next_lap_emits_again():
    c=client();c.get_position();c.get_position()
    assert c.messages==['こんにちは'] and c.count==1
    c.count=0;c.get_position()
    assert c.messages==['こんにちは','こんにちは']


def test_person_area_hold_does_not_repeat_speech():
    c=client();c.waypoints[0].person_area=True
    c.hold_at_person_area=lambda *a:setattr(c,'_person_area_stop_active',True)
    c.get_position();c.get_position();c.get_position()
    assert c.messages==['こんにちは'] and c.count==0


def test_far_or_paused_does_not_speak():
    c=client();c.waypoints[0].x=20;c.get_position();assert not c.messages
    c.waypoints[0].x=0;c._paused_by_user=True;c.get_position();assert not c.messages


@pytest.mark.parametrize('value',[42,True,'[nav]進んで','[llm]質問','あ'*201])
def test_reject_invalid_or_control_text(value):
    with pytest.raises(ValueError):normalize_speech(value)


def test_missing_or_empty_is_silent():
    assert normalize_speech(None)==normalize_speech('   ')==''


def test_yaml_loader_preserves_speech(tmp_path):
    p=tmp_path/'route.yaml';p.write_text('waypoints:\n- number: 1\n  x: 0\n  y: 0\n  angle_radians: 0\n  speech: こんにちは\n')
    c=object.__new__(Nav2GoalClient)
    assert c.load_waypoints(str(p))[0].speech=='こんにちは'


def test_rpc_failure_is_reported_without_retrying():
    b=object.__new__(WaypointSpeechBridge);b.queue=queue.Queue(4);b.closed=threading.Event()
    reports=[];calls=[]
    b.node=NS(get_logger=lambda:NS(warning=lambda *a:None,info=lambda *a:None))
    b.report=lambda *a:reports.append(a)
    def fail(text):calls.append(text);raise RuntimeError('offline')
    b.send=fail;b.queue.put('こんにちは');t=threading.Thread(target=b.work);t.start()
    deadline=time.monotonic()+2
    while not reports and time.monotonic()<deadline:time.sleep(.01)
    b.closed.set();t.join(1)
    assert calls==['こんにちは'] and reports[0][0]=='error'
