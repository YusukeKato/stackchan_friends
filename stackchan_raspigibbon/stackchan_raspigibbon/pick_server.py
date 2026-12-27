"""Execute a ROS 2 pick action on the Pi attached to the arm."""

from collections import deque
from dataclasses import fields
import math
import signal
import threading
from time import monotonic, monotonic_ns, sleep

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import UInt64
from stackchan_raspigibbon_interfaces.action import PickAndPlace

from .motion import Settings, check_start, execute, validate


POSITION_IDS = (PickAndPlace.Goal.LEFT, PickAndPlace.Goal.RIGHT)


def check_servos(backend, config):
    """Check torque, temperature and supply voltage on each Futaba servo."""
    for name, joint in config.joints.items():
        def read(address, size=2):
            return int.from_bytes(backend.read(joint.servo_id, address, size), 'little')
        if read(36, 1) != 1:
            raise RuntimeError(f'{name} is not holding position')
        if read(50) >= 50 or not 480 <= read(52) <= 740:
            raise RuntimeError(f'{name} temperature or voltage outside trial limits')


class PickServer(Node):
    def __init__(self):
        super().__init__('pick_server')
        self.hardware = self.declare_parameter('hardware', False).value
        calibrated = self.declare_parameter('calibrated', False).value
        if self.hardware is not True or calibrated is not True:
            raise ValueError('Real motion requires hardware:=true and a calibrated arm file')
        self.cube_size_mm = self.declare_parameter('cube_size_mm', 0.).value
        if not math.isfinite(self.cube_size_mm) or self.cube_size_mm <= 0:
            raise ValueError('cube_size_mm must be finite and positive')
        # Require all taught poses from the local arm file. No joint angles come from the PC.
        types = {tuple: Parameter.Type.DOUBLE_ARRAY, float: Parameter.Type.DOUBLE,
                 bool: Parameter.Type.BOOL}
        poses = {}
        for field in fields(Settings):
            value = self.declare_parameter(field.name, types[field.type]).value
            if field.name == 'lift_via_deg' and value is None:
                continue  # No intermediate stops between the pick and lift poses.
            poses[field.name] = field.type(value)
        self.settings = Settings(**poses)
        self.plans = [self.settings.plan(i) for i in range(2)]
        self.busy = threading.Lock()
        self.fault = False
        self.stop = threading.Event()
        self.echo = 0
        self.create_subscription(UInt64, 'raspigibbon/pick_and_place/ack', self.on_ack, 1)
        self.open_arm(self.declare_parameter('config_file', '').value)
        try:
            self.server = ActionServer(
                self, PickAndPlace, 'raspigibbon/pick_and_place', self.run,
                goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=ReentrantCallbackGroup())
        except BaseException:
            self.arm.close()
            raise
        self.get_logger().info('Hardware enabled')

    def open_arm(self, filename):
        from raspigibbon_python_driver import GibbonConfig, RaspiGibbon
        from raspigibbon_python_driver.hal.serial import SerialBackend

        config = GibbonConfig.from_toml(filename) if filename else GibbonConfig()
        for plan in self.plans:
            validate(plan, config.joints)
        self.backend = SerialBackend()
        self.arm = RaspiGibbon(config, self.backend)
        self.arm.open()
        try:
            check_servos(self.backend, config)
            for joint in config.joints:
                self.arm.read_model(joint)
            check_start(self.arm.read_joint_states(), dict(self.plans[0])['standby'], tolerance=2)
        except BaseException:
            self.arm.close()
            raise

    def on_ack(self, msg):
        self.echo = msg.data

    def accept(self, goal):
        if (goal.hardware != self.hardware or goal.pick_position not in POSITION_IDS
                or goal.cube_size_mm != self.cube_size_mm
                or self.fault or self.stop.is_set() or not self.busy.acquire(blocking=False)):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def run(self, handle):
        # Only echoes of this goal's recent feedback count. Use Pi time for both
        # ends of the round trip so a delayed reply cannot renew an expired pick.
        sent = deque(maxlen=8)
        started = monotonic()
        confirmed = None

        def check():
            nonlocal confirmed
            if self.stop.is_set() or not self.context.ok() or handle.is_cancel_requested:
                raise InterruptedError('Motion interrupted')
            now = monotonic()
            if now - (started if confirmed is None else confirmed) >= 1.5:
                raise TimeoutError('Pick client stopped responding')
            for token, stamp in reversed(sent):
                if self.echo == token:
                    confirmed = stamp
                    break
            if not sent or now - sent[-1][1] >= 0.25:
                token = monotonic_ns()
                sent.append((token, now))
                handle.publish_feedback(PickAndPlace.Feedback(heartbeat=token))

        def feedback(name, targets):
            if name in ('face_pick', 'lower_pick', 'grasp', 'lift', 'release', 'standby'):
                check_servos(self.backend, self.arm.config)
            handle.publish_feedback(PickAndPlace.Feedback(step=name))

        try:
            while confirmed is None:
                check()
                if confirmed is None:
                    sleep(0.02)
            check_servos(self.backend, self.arm.config)
            slot = POSITION_IDS.index(handle.request.pick_position)
            execute(self.plans[slot], feedback, check, self.arm,
                    speed_deg_s=self.settings.speed_deg_s, already_holding=True)
            handle.succeed()
            return PickAndPlace.Result(success=True, message='Motion complete')
        except Exception as exc:
            self.fault = True
            self.get_logger().error(str(exc))
            if self.context.ok():
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    handle.abort()
            return PickAndPlace.Result(success=False, message=str(exc))
        finally:
            self.busy.release()


def main(args=None):
    rclpy.init(args=args)
    node = PickServer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stop.set()
        executor.shutdown()
        node.arm.close()
        node.destroy_node()
        rclpy.try_shutdown()
