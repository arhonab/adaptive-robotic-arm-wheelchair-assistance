"""Webots controller for the 7-DOF IprHd6m90 wheelchair-assistance robotic arm."""

from controller import Robot

TIME_STEP = 64
INFINITY = float("inf")

UPPER_ARM_TRANSITION_POS = -0.726919
POSITION_TOLERANCE = 0.0002

DISTANCE_SENSOR_COUNT = 9
TOUCH_SENSOR_COUNT = 4

BASE_MOTOR = 0
UPPER_ARM_MOTOR = 1
FOREARM_MOTOR = 2
WRIST_MOTOR = 3
ROTATIONAL_WRIST_MOTOR = 4
RIGHT_GRIPPER_MOTOR = 5
LEFT_GRIPPER_MOTOR = 6
MOTOR_COUNT = 7

MOTOR_NAMES = [
    "base",
    "upperarm",
    "forearm",
    "wrist",
    "rotational_wrist",
    "right_gripper",
    "left_gripper",
]


class IPRController:
    def __init__(self) -> None:
        self.robot = Robot()
        self.motors = []
        self.position_sensors = []
        self.distance_sensors = []
        self.touch_sensors = []
        self._init_devices()

    def _init_devices(self) -> None:
        for i in range(DISTANCE_SENSOR_COUNT):
            ds = self.robot.getDevice(f"ds{i}")
            if ds:
                ds.enable(TIME_STEP)
            self.distance_sensors.append(ds)

        for i in range(TOUCH_SENSOR_COUNT):
            ts = self.robot.getDevice(f"ts{i}")
            if ts:
                ts.enable(TIME_STEP)
            self.touch_sensors.append(ts)

        for name in MOTOR_NAMES:
            self.motors.append(self.robot.getDevice(name))
            ps = self.robot.getDevice(f"{name}_sensor")
            if ps:
                ps.enable(TIME_STEP)
            self.position_sensors.append(ps)

    def get_motor_position(self, motor_idx: int) -> float:
        if 0 <= motor_idx < MOTOR_COUNT and self.position_sensors[motor_idx]:
            return self.position_sensors[motor_idx].getValue()
        return INFINITY

    def get_distance_value(self, sensor_idx: int) -> float:
        if 0 <= sensor_idx < DISTANCE_SENSOR_COUNT and self.distance_sensors[sensor_idx]:
            return self.distance_sensors[sensor_idx].getValue()
        return INFINITY

    def object_detected_in_gripper(self) -> bool:
        center = self.get_distance_value(4)
        right_1 = self.get_distance_value(5)
        right_2 = self.get_distance_value(6)
        return (center + right_1 + right_2) > 80.0

    def position_reached(self, motor_idx: int, target_pos: float) -> bool:
        if 0 <= motor_idx < MOTOR_COUNT and self.position_sensors[motor_idx]:
            return abs(self.position_sensors[motor_idx].getValue() - target_pos) <= POSITION_TOLERANCE
        return False

    def set_motor_position(self, motor_idx: int, position: float) -> None:
        if 0 <= motor_idx < MOTOR_COUNT and self.motors[motor_idx]:
            self.motors[motor_idx].setPosition(position)

    def move_to_init_position(self) -> None:
        for i in range(MOTOR_COUNT):
            self.set_motor_position(i, 0.0)
        for i in range(MOTOR_COUNT):
            while not self.position_reached(i, 0.0):
                self.robot.step(TIME_STEP)

    def open_gripper(self, position: float = 0.662) -> None:
        self.set_motor_position(RIGHT_GRIPPER_MOTOR, position)
        self.set_motor_position(LEFT_GRIPPER_MOTOR, -position)
        while not self.position_reached(RIGHT_GRIPPER_MOTOR, position):
            self.robot.step(TIME_STEP)
        while not self.position_reached(LEFT_GRIPPER_MOTOR, -position):
            self.robot.step(TIME_STEP)

    def close_gripper(self) -> None:
        self.set_motor_position(RIGHT_GRIPPER_MOTOR, 0.0)
        self.set_motor_position(LEFT_GRIPPER_MOTOR, 0.0)
        prev_right = INFINITY
        prev_left = INFINITY
        while True:
            curr_right = self.get_motor_position(RIGHT_GRIPPER_MOTOR)
            curr_left = self.get_motor_position(LEFT_GRIPPER_MOTOR)
            if (
                abs(curr_right - prev_right) <= POSITION_TOLERANCE
                and abs(curr_left - prev_left) <= POSITION_TOLERANCE
            ):
                break
            prev_right = curr_right
            prev_left = curr_left
            self.robot.step(TIME_STEP)

    def grab_target(self, grab_position: list[float]) -> None:
        for i in range(MOTOR_COUNT):
            target = UPPER_ARM_TRANSITION_POS if i == UPPER_ARM_MOTOR else grab_position[i]
            self.set_motor_position(i, target)

        for i in range(MOTOR_COUNT):
            target = UPPER_ARM_TRANSITION_POS if i == UPPER_ARM_MOTOR else grab_position[i]
            while not self.position_reached(i, target):
                self.robot.step(TIME_STEP)

        # Lower arm onto target and close gripper once proximity sensors trigger
        self.set_motor_position(UPPER_ARM_MOTOR, grab_position[UPPER_ARM_MOTOR])
        while not self.position_reached(UPPER_ARM_MOTOR, grab_position[UPPER_ARM_MOTOR]):
            self.robot.step(TIME_STEP)

        while not self.object_detected_in_gripper():
            self.robot.step(TIME_STEP)
        self.close_gripper()

    def stow_target(self, drop_position: list[float]) -> None:
        # Lift arm to clearance height
        self.set_motor_position(UPPER_ARM_MOTOR, UPPER_ARM_TRANSITION_POS)
        while not self.position_reached(UPPER_ARM_MOTOR, UPPER_ARM_TRANSITION_POS):
            self.robot.step(TIME_STEP)

        # Rotate base and align forearm/wrist joints
        self.set_motor_position(BASE_MOTOR, drop_position[BASE_MOTOR])
        for i in range(FOREARM_MOTOR, RIGHT_GRIPPER_MOTOR):
            self.set_motor_position(i, drop_position[i])

        while not self.position_reached(BASE_MOTOR, drop_position[BASE_MOTOR]):
            self.robot.step(TIME_STEP)
        for i in range(FOREARM_MOTOR, RIGHT_GRIPPER_MOTOR):
            while not self.position_reached(i, drop_position[i]):
                self.robot.step(TIME_STEP)

        # Lower into stow position, release gripper, and return to rest
        self.set_motor_position(UPPER_ARM_MOTOR, drop_position[UPPER_ARM_MOTOR])
        while not self.position_reached(UPPER_ARM_MOTOR, drop_position[UPPER_ARM_MOTOR]):
            self.robot.step(TIME_STEP)

        self.open_gripper()

        self.set_motor_position(UPPER_ARM_MOTOR, 0.0)
        while not self.position_reached(UPPER_ARM_MOTOR, 0.0):
            self.robot.step(TIME_STEP)


def main() -> None:
    grab_pose = [3.00660, -1.35619, 1.19083, -3.24647, -2.94524, 0.727475, -0.727475]
    drop_pose = [5.09282, 0.00000, 3.08698, -1.34990, -2.82252, 0.727475, -0.727475]

    controller = IPRController()
    controller.grab_target(grab_pose)
    controller.stow_target(drop_pose)
    controller.move_to_init_position()


if __name__ == "__main__":
    main()
