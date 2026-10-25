"""Reinitialization must work with nonzero odometry, and fail held on jumps."""
from concurrent.futures import Future
from types import SimpleNamespace as NS
import math
import pytest
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from sirius_navigation.waypoint_initial_pose import WaypointInitialPose, parse_initial_pose
from sirius_navigation.move_goal import Nav2GoalClient, Waypoint


def done(value):
    f=Future();f.set_result(value);return f


class Client:
    def __init__(self, response):self.response=response;self.calls=[];self.ready=True
    def service_is_ready(self):return self.ready
    def call_async(self,req):self.calls.append(req);return done(self.response())


class Rig:
    def __init__(self,monkeypatch):
        self.mono=0.;self.ros=100.;self.odom=(50.,12.,1.);self.map_pose=(3.,4.,.2);self.messages=[]
        monkeypatch.setattr('sirius_navigation.waypoint_initial_pose.time.monotonic',lambda:self.mono)
        self.clients={'/set_initial_pose':Client(lambda:NS()),'/amcl/get_state':Client(lambda:NS(current_state=NS(id=3))),'/request_nomotion_update':Client(lambda:NS())}
        log=NS(info=lambda x:self.messages.append(x),error=lambda x:self.messages.append(x))
        self.node=NS(create_client=lambda typ,name:self.clients[name],create_subscription=lambda *a:None,get_logger=lambda:log,get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(self.ros*1e9),to_msg=lambda:self.stamp())))
        self.runner=WaypointInitialPose(self.node,NS(lookup_transform=self.tf))
        m=OccupancyGrid();m.info.width=m.info.height=200;m.info.resolution=1.;m.info.origin.position.x=m.info.origin.position.y=-100.;m.info.origin.orientation.w=1.;m.data=[0]*40000;self.runner._map(m)

    def stamp(self):
        from builtin_interfaces.msg import Time
        return Time(sec=int(self.ros),nanosec=int((self.ros-int(self.ros))*1e9))

    def tf(self,target,source,stamp):
        msg=TransformStamped();msg.header.stamp=self.stamp();p=self.odom if target=='sirius3/odom' else self.map_pose
        msg.transform.translation.x=p[0];msg.transform.translation.y=p[1];msg.transform.rotation.z=math.sin(p[2]/2);msg.transform.rotation.w=math.cos(p[2]/2);return msg

    def advance(self,t):self.mono+=t;self.ros+=t
    def begin(self):
        self.runner.start({'x':3.,'y':4.,'yaw':.2},NS(cancel_goal_async=lambda:done(NS(return_code=0))))
        assert self.runner.tick()=='pending';self.advance(.8);self.runner.tick();self.runner.tick();self.runner.tick()

    def poses(self,point=(3.,4.,.2),stamp=None,cov=.0625):
        m=PoseWithCovarianceStamped();m.header.frame_id='map';m.header.stamp=stamp or self.stamp();m.pose.pose.position.x=point[0];m.pose.pose.position.y=point[1];m.pose.pose.orientation.z=math.sin(point[2]/2);m.pose.pose.orientation.w=math.cos(point[2]/2);m.pose.covariance[0]=m.pose.covariance[7]=cov;m.pose.covariance[35]=.0076
        for _ in range(3):self.runner._pose(m)


def test_nonzero_odom_is_preserved_and_amcl_service_only(monkeypatch):
    r=Rig(monkeypatch);r.begin();assert r.runner.phase=='confirm'
    req=r.clients['/set_initial_pose'].calls[0];assert req.pose.pose.pose.position.x==3.
    r.poses();assert r.runner.tick()=='done';assert r.odom==(50.,12.,1.)
    assert 'InitialPose confirmed' in r.messages[-1]


@pytest.mark.parametrize('heading', [.7, -2.9])
def test_position_only_uses_current_map_heading_and_confirms(monkeypatch, heading):
    r=Rig(monkeypatch);r.map_pose=(9.,8.,heading)
    r.runner.start({'x':3.,'y':4.,'yaw_mode':'current'})
    r.runner.tick();r.advance(.8);r.runner.tick();r.runner.tick()
    req=r.clients['/set_initial_pose'].calls[0]
    q=req.pose.pose.pose.orientation
    assert 2*math.atan2(q.z,q.w)==pytest.approx(heading)
    assert r.odom[2] != heading  # Never substitute local odometry heading.
    r.map_pose=(3.,4.,heading);r.runner.tick();r.poses(r.map_pose)
    assert r.runner.tick()=='done'


def test_position_only_waits_for_fresh_map_transform(monkeypatch):
    r=Rig(monkeypatch);original=r.runner.buffer.lookup_transform
    def stale(target, source, stamp):
        msg=original(target,source,stamp)
        if target=='map':msg.header.stamp.sec-=5
        return msg
    r.runner.buffer.lookup_transform=stale
    r.runner.start({'x':3.,'y':4.,'yaw_mode':'current'})
    r.runner.tick();r.advance(.8);r.runner.tick();r.runner.tick()
    assert not r.clients['/set_initial_pose'].calls
    r.runner.buffer.lookup_transform=original;r.runner.tick();r.runner.tick()
    assert len(r.clients['/set_initial_pose'].calls)==1


def test_recorded_six_metre_odom_reset_aborts_and_holds(monkeypatch):
    r=Rig(monkeypatch);r.begin();r.odom=(43.1,12.,1.);r.poses()
    assert r.runner.tick()=='failed';assert r.runner.active
    assert 'odometry moved/jumped' in r.runner.error


def test_old_wrong_and_uncertain_amcl_poses_do_not_resume(monkeypatch):
    from builtin_interfaces.msg import Time
    r=Rig(monkeypatch);r.begin();r.poses(stamp=Time(sec=99));assert r.runner.tick()=='pending'
    r.poses((10.,5.,.2));assert r.runner.tick()=='pending'
    r.poses(cov=4.);assert r.runner.tick()=='pending'
    r.advance(31);assert r.runner.tick()=='failed'


def test_wait_for_map_reload_and_active_amcl(monkeypatch):
    r=Rig(monkeypatch);r.runner.start({'x':3,'y':4,'yaw':.2},required_map_after=.5)
    r.runner.tick();r.advance(.8);r.runner.tick();assert not r.clients['/set_initial_pose'].calls
    r.runner._map(r.runner.map);r.clients['/amcl/get_state'].response=lambda:NS(current_state=NS(id=2))
    r.runner.tick();r.runner.tick();assert not r.clients['/set_initial_pose'].calls
    r.clients['/amcl/get_state'].response=lambda:NS(current_state=NS(id=3));r.runner.tick();r.runner.tick()
    assert len(r.clients['/set_initial_pose'].calls)==1


def test_occupied_target_is_rejected(monkeypatch):
    r=Rig(monkeypatch);r.runner.map.data[104*200+103]=100;r.begin()
    assert r.runner.phase=='failed' and not r.clients['/set_initial_pose'].calls


def test_late_goal_is_cancelled_and_no_resume_after_service(monkeypatch):
    r=Rig(monkeypatch);r.begin();calls=[]
    r.runner.cancel_late_goal(NS(cancel_goal_async=lambda:(calls.append(1) or done(NS(return_code=0)))))
    assert calls==[1] and r.runner.phase=='failed'


@pytest.mark.parametrize('value',[{}, {'x':1,'y':2}, {'x':True,'y':2,'yaw':0}, {'x':1,'y':2,'yaw':float('nan')}, '1,2,3'])
def test_invalid_settings_rejected(value):
    with pytest.raises((ValueError,TypeError)):parse_initial_pose(value)


def test_loader_and_startup_log_show_loop_settings(tmp_path):
    p=tmp_path/'route.yaml';p.write_text('waypoints:\n- number: 1\n  x: 0\n  y: 0\n  angle_radians: 0\n  initial_pose: {x: 2, y: 3, yaw: 1.5}\n')
    c=object.__new__(Nav2GoalClient);c.waypoints=c.load_waypoints(str(p));c.loop=True;messages=[];c.get_logger=lambda:NS(info=messages.append)
    c.log_initial_pose_settings(str(p));assert '周回=True' in messages[0] and '1点' in messages[0]
    assert 'WP:1' in messages[1] and 'x=2.000' in messages[1]
    assert c.get_arrival_threshold(c.waypoints[0])==.5


def test_completed_reset_advances_once_even_if_new_map_pose_is_far():
    c=object.__new__(Nav2GoalClient);c.count=1;c.waypoints=[Waypoint(1,0,0,0),Waypoint(2,100,0,0,initial_pose={'x':0,'y':0,'yaw':0})]
    c._initial_pose_kind='waypoint';c._initial_pose_reset=NS(active=True,tick=lambda:'done');calls=[]
    c._finish_waypoint_arrival=lambda wp:calls.append(wp.number)
    c.get_position();assert calls==[2] and c._initial_pose_kind is None


def test_explicit_ekf_reset_rejects_map_frame_and_accepts_odom_only():
    from sirius_navigation.ekf_pose_initializer import EKFPoseInitializer
    c=object.__new__(EKFPoseInitializer);calls=[];logs=[]
    c.get_parameter=lambda name:NS(value='sirius3/odom')
    c.get_logger=lambda:NS(error=logs.append,info=logs.append)
    c.set_pose_client=NS(call_async=lambda req:(calls.append(req) or done(NS())))
    m=PoseWithCovarianceStamped();m.header.frame_id='map';m.pose.pose.orientation.w=1.
    c.initialpose_callback(m);assert not calls and 'rejected' in logs[-1]
    m.header.frame_id='sirius3/odom';c.initialpose_callback(m);assert len(calls)==1
