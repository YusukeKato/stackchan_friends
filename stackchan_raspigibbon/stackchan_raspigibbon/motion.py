"""Fixed-radius moves. Angles in the setup file are in degrees."""

from dataclasses import dataclass
import math
import time


@dataclass(frozen=True)
class Settings:
    # Starting values for simulation, based on the driver's 100 mm example.
    pick_yaw_deg: tuple = (-30., 30.)
    place_yaw_deg: float = 90.
    standby_deg: tuple = (0., 0., 0.)
    carry_deg: tuple = (10.7, -112.3, -48.4)
    pick_deg: tuple = (-34.5, -132.4, 16.9)
    place_deg: tuple = (-34.5, -132.4, 16.9)
    open_deg: float = -45.
    grip_deg: float = -16.
    return_to_pick: bool = False
    lift_deg: tuple = (-13.9, -136.7, 0.6)
    via_deg: tuple = (4.5, -130.5, -24.0)

    lift_via_deg: tuple = ()

    @property
    def speed_deg_s(self):
        return 9.0 if self.return_to_pick else 15.0

    def plan(self, slot):
        if slot not in (0, 1) or len(self.pick_yaw_deg) != 2:
            raise ValueError('Expected left and right pickup positions')
        if type(self.return_to_pick) is not bool:
            raise ValueError('return_to_pick must be boolean')
        if self.return_to_pick and self.pick_deg == self.lift_deg:
            raise ValueError('A lift requires a different pose')
        if len(set(self.pick_yaw_deg)) != 2 or (
                not self.return_to_pick and self.place_yaw_deg in self.pick_yaw_deg):
            raise ValueError('Pickup and placement angles must be distinct')
        if self.open_deg >= self.grip_deg:
            raise ValueError('Open angle must be smaller than grip angle')
        if self.carry_deg in (self.pick_deg, self.place_deg):
            raise ValueError('Use a distinct raised carry pose')

        def pose(angles):
            return dict(zip(('joint2', 'joint3', 'joint4'), angles, strict=True))

        steps = [
            ('open', {'joint5': self.open_deg}),
            ('face_pick', {'joint1': self.pick_yaw_deg[slot]}),
            ('approach', pose(self.carry_deg)),
        ]
        def path(label, values):
            if len(values) % 3:
                raise ValueError(f'{label} needs shoulder, elbow and wrist triples')
            return [(f'{label}_{i//3}', pose(values[i:i+3]))
                    for i in range(0, len(values), 3)]

        if self.return_to_pick:
            via = path('approach_via', self.via_deg)
            near = path('descend', self.lift_via_deg)
            steps.extend(via)
            steps.append(('above_pick', pose(self.lift_deg)))
            steps.extend(near)
        steps.extend([
            ('lower_pick', pose(self.pick_deg)),
            ('grasp', {'joint5': self.grip_deg}),
        ])
        if self.return_to_pick:
            # Retrace the taught path without turning the base.
            steps.extend(('raise_' + name, q) for name, q in reversed(near))
            steps.append(('lift', pose(self.lift_deg)))
            steps.extend(('return_' + name, q) for name, q in near)
            steps.extend([
                ('lower_place', pose(self.pick_deg)),
                ('release', {'joint5': self.open_deg}),
            ])
            steps.extend(('clear_' + name, q) for name, q in reversed(near))
            steps.append(('above_pick_clear', pose(self.lift_deg)))
            steps.extend(('clear_' + name, q) for name, q in reversed(via))
        else:
            steps.extend([
                ('lift', pose(self.carry_deg)),
                ('face_place', {'joint1': self.place_yaw_deg}),
                ('lower_place', pose(self.place_deg)),
                ('release', {'joint5': self.open_deg}),
            ])
        steps.extend([
            ('clear', pose(self.carry_deg)),
            ('standby', pose(self.standby_deg)),
            ('home', {'joint1': 0., 'joint5': 0.}),
        ])
        return [(name, {j: math.radians(v) for j, v in targets.items()})
                for name, targets in steps]


def validate(steps, joints=None):
    # Check the entire sequence before enabling torque.
    for name, targets in steps:
        for joint, angle in targets.items():
            low, high = (-math.radians(150), math.radians(150))
            if joints is not None:
                cfg = joints[joint]
                low, high = cfg.min_rad, cfg.max_rad
                if abs(cfg.zero_rad + cfg.direction * angle) > math.radians(150):
                    raise ValueError(f'{name}: {joint} exceeds servo travel')
            if not low <= angle <= high:
                raise ValueError(f'{name}: {joint} outside limits')


def check_start(states, standby=None, *, tolerance=5):
    expected = {f'joint{i}': 0. for i in range(1, 6)}
    if standby is not None:
        expected.update(standby)
    if set(states) != set(expected) or any(
            not math.isfinite(v) or abs(math.degrees(v - expected[j])) > tolerance
            for j, v in states.items()):
        raise ValueError(f'Start within {tolerance}° of the configured standby pose with the gripper closed')


def execute(steps, feedback, check, arm=None, *, speed_deg_s=15., already_holding=False):
    """Check each endpoint before proceeding. On interruption hold the current pose."""
    validate(steps, arm.config.joints if arm else None)
    if arm is None:
        for name, targets in steps:
            check()
            feedback(name, targets)
            time.sleep(0.2)
        check()
        return

    check()
    expected = arm.read_joint_states()
    standby = dict(steps)['standby']
    check_start(expected, standby)
    if already_holding:
        reference = dict(standby, joint1=0., joint5=0.)
        if any(abs(math.degrees(expected[j] - v)) > 2 for j, v in reference.items()):
            raise ValueError('Holding position is outside the 2° tracking tolerance')
        expected = reference
    check()
    if not already_holding:
        arm.move_joints(expected, 0.2)
    try:
        if not already_holding:
            for joint in expected:
                check()
                arm.set_torque(joint, True)
        holding = False
        for name, targets in steps:
            check()
            feedback(name, targets)
            if name in ('grasp', 'release'):
                holding = name == 'grasp'
            origin = expected.copy()
            distance = max(abs(math.degrees(v - origin[j])) for j, v in targets.items())
            speed = min(speed_deg_s, 6.) if name == 'grasp' else speed_deg_s
            # Servo move times are encoded in 10 ms ticks. Round up to respect the speed cap.
            duration = max(0.55, math.ceil(100 * distance / speed) / 100)
            check()
            arm.move_joints(targets, duration)
            expected.update(targets)
            end = time.monotonic() + duration
            while True:
                check()
                actual = arm.read_joint_states()
                errors = {j: math.degrees(actual[j] - v) for j, v in expected.items()}
                now = time.monotonic()
                if already_holding:
                    progress = min(1., 1. - (end - now) / duration)
                    for joint, goal in expected.items():
                        planned = origin[joint] + progress * (goal - origin[joint])
                        if abs(math.degrees(actual[joint] - planned)) > 6:
                            raise RuntimeError(f'{name}: {joint} stopped tracking')
                    if now < end:
                        time.sleep(min(0.05, end - now))
                        continue
                if holding and errors['joint5'] < -4 and now >= end + 0.25:
                    raise RuntimeError('Gripper obstructed')
                if all(abs(e) <= 2 or (holding and j == 'joint5' and now >= end
                                       and -4 <= e < -2) for j, e in errors.items()):
                    break
                if now > end + 2:
                    raise TimeoutError(f'{name} missed target, errors in degrees: {errors}')
                time.sleep(0.05)
        check()
    except Exception:
        arm.move_joints(arm.read_joint_states(), 0.1)
        raise
