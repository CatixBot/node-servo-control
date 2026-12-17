"""Command-only servo interface; no measured joint states are supplied."""
import math
import os
import signal
import subprocess
import time
from pathlib import Path
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.msg import Log
from catix_messages.msg import ServoState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

NAMES = ['front_left_hip_joint', 'front_left_knee_joint', 'front_right_hip_joint', 'front_right_knee_joint', 'rear_right_hip_joint', 'rear_right_knee_joint', 'rear_left_hip_joint', 'rear_left_knee_joint']

def trajectory(positions, duration=1., names=None):
    m = JointTrajectory(joint_names=names or [NAMES[0]])
    p = JointTrajectoryPoint(positions=list(positions))
    p.time_from_start.sec = int(duration)
    p.time_from_start.nanosec = round((duration-int(duration))*1e9)
    m.points = [p]
    return m

@pytest.fixture(scope='module')
def system(tmp_path_factory):
    context = Context(); domain = 100 + os.getpid() % 100
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('servo_command_test', context=context)
    executor = SingleThreadedExecutor(context=context); executor.add_node(node)
    outputs, logs = [], []
    node.create_subscription(JointTrajectory, '/simulation_joint_controller/joint_trajectory', outputs.append, 10)
    node.create_subscription(Log, '/rosout', logs.append, 100)
    publisher = node.create_publisher(JointTrajectory, '/servo_control/joint_trajectory', 10)
    scalar = node.create_publisher(ServoState, '/Catix/Servo', 10)
    path = tmp_path_factory.mktemp('servo') / 'node.log'
    with path.open('w') as log:
        process = subprocess.Popen(['ros2', 'launch', 'servo_node', 'servo.launch.py'],
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain)), stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        def wait(predicate):
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                assert process.poll() is None, path.read_text()
                executor.spin_once(timeout_sec=.02)
                if predicate(): return
            pytest.fail(path.read_text())
        try:
            wait(lambda: publisher.get_subscription_count() == scalar.get_subscription_count() == 1)
            yield node, publisher, scalar, outputs, logs, wait
        finally:
            os.killpg(process.pid, signal.SIGINT); process.wait(timeout=15)
            executor.shutdown(); node.destroy_node(); context.shutdown()
        assert process.returncode == 0, path.read_text()
def bad_trajectories():
    cases = {}
    for value, label in [(math.nan, 'nan'), (math.inf, 'inf'), (-math.inf, 'minus_inf')]:
        cases[label] = trajectory([value])
    cases['unknown_joint'] = trajectory([.01], names=['unknown'])
    cases['duplicate_joint'] = trajectory([.01, .02], names=['front_left_hip_joint', 'front_left_hip_joint'])
    cases['empty_names'] = trajectory([.01])
    cases['empty_names'].joint_names = []
    cases['empty_points'] = JointTrajectory(joint_names=['front_left_hip_joint'])
    cases['empty_positions'] = trajectory([])
    cases['extra_position'] = trajectory([.01, .02])
    for field in ('velocities', 'accelerations', 'effort'):
        for values, label in [([math.nan], 'nan'), ([math.inf], 'inf'),
                              ([0., 0.], 'wrong_size'), ([0.], 'unsupported')]:
            message = trajectory([.01])
            setattr(message.points[0], field, values)
            cases[field + '_' + label] = message
    for duration, label in [(0., 'zero_time'), (-1., 'negative_time'),
                            (.001, 'sub_cycle_time'), (.01, 'too_fast')]:
        cases[label] = trajectory([.04], duration)
    cases['invalid_nanoseconds'] = trajectory([.01])
    cases['invalid_nanoseconds'].points[0].time_from_start.nanosec = 1000000000
    for second_time, label in [(1., 'equal_times'), (.5, 'decreasing_times'),
                               (1.01, 'fast_second_segment')]:
        message = trajectory([-.04])
        message.points += trajectory([.04], second_time).points
        cases[label] = message
    cases['negative_stamp'] = trajectory([.01])
    cases['negative_stamp'].header.stamp.sec = -1
    cases['invalid_stamp_nanoseconds'] = trajectory([.01])
    cases['invalid_stamp_nanoseconds'].header.stamp.nanosec = 1000000000
    cases['past_stamp'] = trajectory([.01])
    cases['past_stamp'].header.stamp.sec = 1
    return cases


BAD = bad_trajectories()
@pytest.mark.parametrize('case', list(BAD))
def test_invalid_command_is_not_forwarded(system, case):
    _, pub, _, outputs, logs, wait = system
    count, log_count = len(outputs), len(logs)
    pub.publish(BAD[case])
    wait(lambda: any('Rejected command:' in m.msg for m in logs[log_count:]))
    assert len(outputs) == count

@pytest.mark.parametrize('index', range(8))
def test_index_maps_clockwise_to_named_joint(system, index):
    node, _, scalar, outputs, _, wait = system
    count = len(outputs)
    scalar.publish(ServoState(servo_index=index, rotate_angle=.01))
    wait(lambda: len(outputs) > count)
    assert outputs[-1].joint_names == NAMES
    assert outputs[-1].points[-1].positions[index] == pytest.approx(.01)
    duration = outputs[-1].points[-1].time_from_start
    assert duration.sec + duration.nanosec * 1e-9 == pytest.approx(.1)
    assert not any(info.node_name == 'servo_node' for info in node.get_subscriptions_info_by_topic('/joint_states'))

def test_replacement_and_drop_use_commanded_pose(system):
    from std_msgs.msg import Empty
    node, pub, _, outputs, _, wait = system
    count = len(outputs)
    pub.publish(trajectory([.04], 2.))
    wait(lambda: len(outputs) > count)
    start = time.monotonic()
    wait(lambda: time.monotonic() - start > .3)
    count = len(outputs)
    pub.publish(trajectory([.02], names=[NAMES[1]]))
    wait(lambda: len(outputs) > count)
    # Omitted joint freezes at its planned intermediate angle, without a sensor.
    held = outputs[-1].points[-1].positions[0]
    assert 0 < held < .04
    drop = node.create_publisher(Empty, '/Catix/SignalingDrop', 1)
    wait(lambda: drop.get_subscription_count() == 1)
    count = len(outputs)
    drop.publish(Empty())
    wait(lambda: len(outputs) > count)
    assert outputs[-1].points[-1].positions[0] == pytest.approx(held)
    assert outputs[-1].joint_names == NAMES


def test_stand_sends_one_trajectory_for_all_joints(system):
    node, _, _, outputs, _, wait = system
    stand = node.create_client(Trigger, '/servo_node/stand')
    wait(stand.service_is_ready)
    count = len(outputs)
    result = stand.call_async(Trigger.Request())
    wait(lambda: result.done() and len(outputs) > count)

    assert result.result().success, result.result().message
    assert len(outputs) == count + 1
    assert outputs[-1].joint_names == NAMES
    assert len(outputs[-1].points) == 1
    degrees = [-60, -75, 60, 75, -60, -75, 60, 75]
    assert outputs[-1].points[0].positions == pytest.approx(list(map(math.radians, degrees)))
    assert outputs[-1].points[0].time_from_start.sec >= 16
