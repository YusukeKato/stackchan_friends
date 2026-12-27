from contextlib import contextmanager
import math
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np
import pytest
import rclpy
from rclpy.action import GoalResponse
from stackchan_raspigibbon_interfaces.action import PickAndPlace

from stackchan_raspigibbon.color_pick_and_place import ColorPickAndPlace
from stackchan_raspigibbon.motion import Settings, check_start, execute, validate
from stackchan_raspigibbon.pick_server import PickServer, check_servos


ARM_FILE = Path(__file__).resolve().parents[1] / 'config' / 'arm.yaml'


@contextmanager
def server_context(monkeypatch, *overrides):
    # Only override parameters in memory. Never open serial or an action endpoint.
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    rclpy.init(args=['--ros-args', '--params-file', str(ARM_FILE), *overrides])
    try:
        with patch.object(PickServer, 'open_arm') as open_arm, \
                patch('stackchan_raspigibbon.pick_server.ActionServer'):
            yield open_arm
    finally:
        rclpy.try_shutdown()


@pytest.mark.parametrize('flag', ['hardware:=true', 'calibrated:=true'])
def test_motion_requires_both_flags(monkeypatch, flag):
    with server_context(monkeypatch, '-p', flag) as open_arm:
        with pytest.raises(ValueError, match='calibrated'):
            PickServer()
        open_arm.assert_not_called()


@pytest.fixture
def server(monkeypatch):
    with server_context(monkeypatch, '-p', 'hardware:=true', '-p', 'calibrated:=true'):
        node = PickServer()
        node.arm, node.backend = Mock(), Mock()
        try:
            yield node
        finally:
            node.destroy_node()


def test_question_and_unavailable_server():
    node = Mock(pick=False)
    assert ColorPickAndPlace.match(node, 'red', 0) == '赤は左にあるよ。'
    node.pick = True
    node.client.server_is_ready.return_value = False
    assert '接続' in ColorPickAndPlace.match(node, 'green', 1)
    node.client.send_goal_async.assert_not_called()


def test_busy_or_mismatched_server_rejects_goal(server):
    def accept(**overrides):
        params = dict(hardware=True, cube_size_mm=server.cube_size_mm)
        params.update(overrides)
        return server.accept(PickAndPlace.Goal(**params))

    assert accept(cube_size_mm=server.cube_size_mm + 1) == GoalResponse.REJECT
    assert accept(hardware=False) == GoalResponse.REJECT
    for position in (1, 3):
        assert accept(pick_position=position) == GoalResponse.REJECT
    assert accept() == GoalResponse.ACCEPT
    assert accept() == GoalResponse.REJECT


def test_slot_mapping_and_lift_before_turn():
    settings = Settings(pick_yaw_deg=(30., -30.))
    for i, yaw in enumerate(settings.pick_yaw_deg):
        steps = settings.plan(i)
        validate(steps)
        angles = dict(steps)
        assert angles['face_pick']['joint1'] == math.radians(yaw)
        assert angles['lift'] == angles['approach'] == angles['clear']
        assert list(angles)[4:10] == ['grasp', 'lift', 'face_place', 'lower_place', 'release', 'clear']
        assert angles['face_place']['joint1'] == math.radians(90)


def test_invalid_setup_and_cancel():
    with pytest.raises(ValueError):
        Settings(pick_yaw_deg=(0, 0, 30)).plan(0)
    with pytest.raises(ValueError):
        validate(Settings(place_yaw_deg=float('nan')).plan(1))
    with pytest.raises(ValueError):
        validate(Settings(place_deg=(0, 0, 151)).plan(1))
    feedback = Mock()
    with patch('stackchan_raspigibbon.motion.time.sleep'):
        with pytest.raises(InterruptedError):
            execute(Settings().plan(0), feedback, Mock(side_effect=[None, InterruptedError()]))
    feedback.assert_called_once()


def test_arm_startup_rejects_wrong_pose_and_closes_port():
    driver = pytest.importorskip('raspigibbon_python_driver')
    settings = Settings()
    server = Mock(plans=[settings.plan(0), settings.plan(1)])
    with patch('raspigibbon_python_driver.hal.serial.SerialBackend') as serial, \
            patch.object(driver, 'RaspiGibbon') as robot:
        readings = {36: 1, 50: 30, 52: 600}
        serial.return_value.read.side_effect = lambda _, addr, size: readings[addr].to_bytes(size, 'little')
        arm = robot.return_value
        angles = {f'joint{i}': 0. for i in range(1, 6)}
        arm.read_joint_states.return_value = dict(angles, joint1=math.radians(3))
        with pytest.raises(ValueError, match='standby'):
            PickServer.open_arm(server, '')
        arm.close.assert_called_once()
        arm.move_joints.assert_not_called()
        arm.set_torque.assert_not_called()


def test_driver_mock(server):
    driver = pytest.importorskip('raspigibbon_python_driver')
    from raspigibbon_python_driver.hal.mock import MockBackend
    with driver.RaspiGibbon(backend=MockBackend()) as arm:
        for slot in range(2):
            validate(server.plans[slot], arm.config.joints)
            feedback = Mock()
            execute(Settings().plan(slot), feedback, lambda: None, arm)
            assert feedback.call_count == 12
            assert set(arm.read_joint_states().values()) == {0.}
        with pytest.raises(ValueError, match='outside limits'):
            execute(Settings(place_deg=(0, 0, 130)).plan(0), Mock(), lambda: None, arm)
        arm.move_joints({'joint1': 0.5}, 1)
        with pytest.raises(ValueError, match='standby'):
            execute(Settings().plan(0), Mock(), lambda: None, arm)


def test_holding_arm_rejects_drift_before_writing():
    arm = Mock()
    arm.config.joints = None
    arm.read_joint_states.return_value = {f'joint{i}': 0. for i in range(1, 6)}
    arm.read_joint_states.return_value['joint3'] = math.radians(3)
    with pytest.raises(ValueError, match='tracking tolerance'):
        execute(Settings().plan(0), Mock(), Mock(), arm, already_holding=True)
    arm.move_joints.assert_not_called()
    arm.set_torque.assert_not_called()


def test_in_place_lift_geometry(server):
    """Regression against the nominal vertical path, not physical metrology."""
    steps = server.plans[0]
    poses = dict(steps)
    assert poses['lower_pick'] == poses['lower_place']
    assert poses['above_pick'] == poses['lift'] == poses['above_pick_clear']
    # Equal effective link lengths fitted to the recorded trial levels.
    def coordinates(q):
        a, b, pitch = np.cumsum(q)
        return np.array([-80.54*(math.sin(a)+math.sin(b)),
                         80.54*(math.cos(a)+math.cos(b)), math.degrees(pitch)])

    start = list(poses['lower_pick'].values())
    end = list(poses['lift'].values())
    path = np.array([coordinates(q) - coordinates(start) for q in np.linspace(start, end, 101)])
    assert path[-1] == pytest.approx((0, 50, 0), abs=0.2)
    assert np.all(np.diff(path[:, 1]) > 0)
    assert max(abs(path[:, 0])) < 5.2  # Outward arc in mm during joint interpolation.
    assert max(abs(path[:, 2])) < 0.2


def test_explicit_lift_waypoints_still_apply(monkeypatch):
    with server_context(monkeypatch, '-p', 'hardware:=true', '-p', 'calibrated:=true',
                        '-p', 'lift_via_deg:=[-9.6, -136.0, -4.4]'):
        node = PickServer()
        try:
            plan = dict(node.plans[0])
            assert plan['raise_descend_0'] == plan['return_descend_0'] == plan['descend_0']
        finally:
            node.destroy_node()


@pytest.mark.parametrize('slot', [0, 1])
@pytest.mark.parametrize('read_time', [0., 0.035, 0.080])
def test_timed_cycle_from_holding_pose(server, slot, read_time):
    plan = server.plans[slot]
    arm = Mock()
    arm.config.joints = None
    now = 0.
    initial = dict(dict(plan)['standby'], joint1=0., joint5=0.)
    start = goal = initial
    issued = []

    def advance(dt):
        nonlocal now
        now += dt

    def position():
        if not issued:
            return initial.copy()
        _, t, duration = issued[-1]
        fraction = min(1., (now - t) / duration)
        return {j: start[j] + fraction * (v - start[j]) for j, v in goal.items()}

    def read():
        advance(read_time)
        return position()

    def move(targets, duration):
        nonlocal start, goal
        start = position()
        name, pose = plan[len(issued)]
        assert targets == pose
        speed = 6 if name == 'grasp' else server.settings.speed_deg_s
        for j, v in targets.items():
            assert abs(math.degrees(v - start[j])) <= speed * duration + 1e-8
        goal = dict(start, **targets)
        issued.append((name, now, duration))

    arm.read_joint_states.side_effect = read
    arm.move_joints.side_effect = move
    with patch('stackchan_raspigibbon.motion.time.monotonic', side_effect=lambda: now), \
            patch('stackchan_raspigibbon.motion.time.sleep', side_effect=advance):
        execute(plan, Mock(), Mock(), arm, speed_deg_s=server.settings.speed_deg_s,
                already_holding=True)
    assert len(issued) == len(plan)
    names = [name for name, _, _ in issued]
    assert names[names.index('above_pick'):names.index('above_pick_clear') + 1] == [
        'above_pick', 'lower_pick', 'grasp', 'lift', 'lower_place', 'release', 'above_pick_clear']
    for (name, t, duration), (_, next_t, _) in zip(issued, issued[1:]):
        assert next_t >= t + duration
        if name in ('lift', 'lower_place'):
            assert duration == pytest.approx(5.36)
    assert position() == pytest.approx(initial)
    assert now < 120
    arm.set_torque.assert_not_called()


def test_cancel_during_uninterrupted_lift(server):
    poses = dict(server.plans[0])
    start = dict(poses['lower_pick'], joint1=0., joint5=0.)
    midway = {**start, **{j: (start[j] + v) / 2 for j, v in poses['lift'].items()}}
    arm = Mock()
    arm.config.joints = None
    arm.read_joint_states.side_effect = [start, midway, midway]
    steps = [('lift', poses['lift']), ('standby', poses['lower_pick'])]
    def cancel():
        if arm.read_joint_states.call_count == 2:
            raise InterruptedError()

    with patch('stackchan_raspigibbon.motion.time.monotonic', side_effect=[0., 2.68]), \
            patch('stackchan_raspigibbon.motion.time.sleep'):
        with pytest.raises(InterruptedError):
            execute(steps, Mock(), cancel, arm, speed_deg_s=9., already_holding=True)
    assert arm.move_joints.call_count == 2
    arm.move_joints.assert_called_with(midway, 0.1)


def test_missing_or_invalid_start_angle():
    states = {f'joint{i}': 0. for i in range(1, 5)}
    with pytest.raises(ValueError):
        check_start(states)
    with pytest.raises(ValueError):
        check_start(dict(states, joint5=math.nan))


def test_measured_standby_and_wrong_pose():
    standby = dict(joint2=math.pi/4, joint3=-math.pi/2, joint4=-math.pi/4)
    measured = {f'joint{i}': math.radians(deg)
                for i, deg in enumerate([4., 45.1, -90.4, -45.8, 2.5], 1)}
    check_start(measured, standby)
    with pytest.raises(ValueError, match='standby'):
        check_start(dict(measured, joint3=0.), standby)


def test_servo_checks():
    backend = Mock()
    config = Mock(joints={'joint3': Mock(servo_id=3)})
    for torque, temp, volts in [(0, 30, 610), (1, 56, 620), (1, 35, 460)]:
        backend.read.side_effect = [bytes([torque]), temp.to_bytes(2, 'little'),
                                    volts.to_bytes(2, 'little')]
        with pytest.raises(RuntimeError):
            check_servos(backend, config)


def test_only_active_client_acknowledges_fresh_goals():
    node = Mock(goal_handle=Mock(goal_id='active'), deadline=180., start_by=5.)
    msg = Mock(goal_id='other', feedback=PickAndPlace.Feedback(heartbeat=123))
    with patch('stackchan_raspigibbon.color_pick_and_place.monotonic', return_value=6.):
        ColorPickAndPlace.on_feedback(node, msg)
        msg.goal_id = 'active'
        ColorPickAndPlace.on_feedback(node, msg)
        node.ack.publish.assert_not_called()
        node.start_by = 10.
        ColorPickAndPlace.on_feedback(node, msg)
        assert node.ack.publish.call_args.args[0].data == 123
        node.deadline = None
        ColorPickAndPlace.on_feedback(node, msg)
        node.ack.publish.assert_called_once()


@pytest.mark.parametrize('outcome', ['success', 'no_ack', 'lost_ack', 'cancel'])
def test_server_link_and_recovery_lock(server, outcome):
    goal = PickAndPlace.Goal(hardware=True, pick_position=PickAndPlace.Goal.RIGHT,
                             cube_size_mm=server.cube_size_mm)
    assert server.accept(goal) == GoalResponse.ACCEPT
    handle = Mock(request=goal, is_cancel_requested=False)
    clock = [0.]

    def advance(seconds):
        clock[0] += seconds

    def respond(msg):
        if msg.heartbeat and (outcome == 'success' or (outcome != 'no_ack' and not server.echo)):
            server.on_ack(Mock(data=msg.heartbeat))

    def run_steps(steps, feedback, check, arm, **kwargs):
        feedback('face_pick', {})
        handle.is_cancel_requested = outcome == 'cancel'
        # A functioning client must renew the link beyond the 1.5 s deadline.
        for _ in range(8):
            advance(0.25)
            check()

    handle.publish_feedback.side_effect = respond
    with patch('stackchan_raspigibbon.pick_server.monotonic', side_effect=lambda: clock[0]), \
            patch('stackchan_raspigibbon.pick_server.sleep', side_effect=advance), \
            patch('stackchan_raspigibbon.pick_server.check_servos'), \
            patch('stackchan_raspigibbon.pick_server.execute', side_effect=run_steps) as run:
        result = server.run(handle)
    assert not server.busy.locked()
    if outcome == 'no_ack':
        run.assert_not_called()
    else:
        run.assert_called_once()
        assert run.call_args.args[0] == server.plans[1]
        assert run.call_args.args[3] is server.arm
        assert run.call_args.kwargs == dict(already_holding=True, speed_deg_s=server.settings.speed_deg_s)
    if outcome == 'success':
        assert result.success and not server.fault
        handle.succeed.assert_called_once()
    else:
        assert not result.success and server.fault
        assert server.accept(goal) == GoalResponse.REJECT
        if outcome == 'cancel':
            handle.canceled.assert_called_once()
        else:
            assert 'stopped responding' in result.message
            handle.abort.assert_called_once()


@pytest.mark.parametrize('joint,degrees,error', [
    ('joint1', 7, RuntimeError),     # Lost tracking
    ('joint5', -5, RuntimeError),    # Obstructed gripper
    ('joint2', 3, TimeoutError),     # Still outside tolerance after settling
    (None, 0, InterruptedError),     # Cancel after the first command
])
def test_motion_fault_holds_measured_pose(joint, degrees, error):
    arm = Mock()
    arm.config.joints = None
    start = {f'joint{i}': 0. for i in range(1, 6)}
    measured = start.copy()
    if joint:
        measured[joint] = math.radians(degrees)
    arm.read_joint_states.side_effect = [start, measured, measured]
    steps = [('grasp', {'joint5': 0.}), ('standby', {'joint2': 0.})]

    def check():
        if joint is None and arm.move_joints.called:
            raise InterruptedError()

    with patch('stackchan_raspigibbon.motion.time.monotonic', side_effect=[0., 3.]):
        with pytest.raises(error):
            execute(steps, Mock(), check, arm, already_holding=True)
    assert arm.move_joints.call_count == 2
    arm.move_joints.assert_called_with(measured, 0.1)
