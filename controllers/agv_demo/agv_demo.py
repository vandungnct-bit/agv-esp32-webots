"""Webots behavior model for the ESP32 AGV v02 demonstration."""
from math import isfinite, pi


WHEEL_RADIUS = 0.0175
TRACK = 0.130
STOP_DISTANCE = 0.20
DOCK_MIN, DOCK_MAX = 0.07, 0.09
SCAN_ANGLES = (0.70, -0.70, 0.0)
SCAN_RANGE = 0.35

# Independent wheel goals derived from the A-to-B route geometry.
# Straight distance is in meters, rotation is in radians.
ROUTE = ((-0.31, 0.0), (0.0, pi), (0.3925, 0.0),
         (0.0, pi/2), (0.60, 0.0), (0.0, -pi/2), (0.72, 0.0))


def wheel_goals(distance, turn):
    offset = turn * TRACK / 2
    return ((distance-offset)/WHEEL_RADIUS, (distance+offset)/WHEEL_RADIUS)


def classify_scan(left, right, center):
    if not isfinite(center):
        return "SCAN_CENTER_ECHO"
    if center > STOP_DISTANCE:
        return "SCAN_FRONT_CLEAR"
    if not isfinite(left) or not isfinite(right):
        return "SCAN_SIDE_ECHO"
    if max(left, right) <= SCAN_RANGE:
        return "SCAN_BLOCKED"
    if min(left, right) > SCAN_RANGE and abs(left-right) < 0.05:
        return "SCAN_EITHER"
    return "SCAN_LEFT" if left >= right else "SCAN_RIGHT"


def motion_command(remaining):
    return tuple(0.0 if abs(error) < 0.025 else max(-6.0, min(6.0, 6*error))
                 for error in remaining)


def run():
    from controller import Supervisor

    robot = Supervisor()
    period = int(robot.getBasicTimeStep())
    motors = [robot.getDevice(f"{side}_wheel") for side in ("left", "right")]
    encoders = [robot.getDevice(f"{side}_encoder") for side in ("left", "right")]
    ir = [robot.getDevice(f"{side}_ir") for side in ("left", "right")]
    front = robot.getDevice("front_range")
    servo = robot.getDevice("scan_servo")
    servo_angle = robot.getDevice("servo_angle")
    me = robot.getSelf()
    for motor in motors:
        motor.setPosition(float("inf"))
        motor.setVelocity(0.0)
    for sensor in encoders + ir + [front, servo_angle]:
        sensor.enable(period)
    servo.setPosition(0)

    def wheels(left=0.0, right=0.0):
        motors[0].setVelocity(left)
        motors[1].setVelocity(right)

    def label(value):
        print(f"{robot.getTime():5.2f}s {value}", flush=True)
        robot.setLabel(0, "AGV A -> B | " + value, 0.025, 0.035, 0.08,
                       0xffffff, 0, "Arial")

    def count():
        return tuple(sensor.getValue() for sensor in encoders)

    def still(origin, threshold=0.03):
        return max(abs(a-b) for a, b in zip(count(), origin)) < threshold

    label("START_AT_A")
    if robot.step(period) == -1:
        return
    state = "replay"
    part = 0
    stable = 0
    goals = tuple(a+b for a,b in zip(count(),wheel_goals(*ROUTE[part])))
    phase_start = quiet_since = robot.getTime()
    hold_counts = count()
    scan_index = 0
    samples, scanned = [], []
    result = None
    label("REPLAY 1/7")

    while robot.step(period) != -1:
        now = robot.getTime()
        distance = front.getValue()
        if result:
            continue
        if state == "replay":
            distance_goal, _ = ROUTE[part]
            remaining = tuple(target-current for target,current in zip(goals,count()))
            if distance_goal > 0 and isfinite(distance) and distance <= STOP_DISTANCE:
                wheels()
                hold_counts = count()
                quiet_since = phase_start = now
                state = "stop"
                label("OBSTACLE | wheels stopped")
            elif now-phase_start > 16:
                result = "FAULT_REPLAY_TIMEOUT"
            elif all(abs(amount) < 0.025 for amount in remaining):
                wheels()
                stable += 1
                if stable*period < 300:
                    continue
                part += 1
                stable = 0
                phase_start = now
                if part == len(ROUTE):
                    x, y, _ = me.getPosition()
                    if abs(x-0.62) > 0.07 or abs(y-0.60) > 0.06:
                        result = "FAULT_TAG_MISSING"
                    else:
                        state = "dock"
                        label("RFID B (virtual zone) | DOCK")
                else:
                    goals = tuple(a+b for a,b in zip(count(),wheel_goals(*ROUTE[part])))
                    label(f"REPLAY {part+1}/7")
            else:
                stable = 0
                wheels(*motion_command(remaining))
        elif state == "dock":
            if not isfinite(distance) or distance <= DOCK_MIN:
                result = "FAULT_DOCK_RANGE"
            elif now-phase_start > 12:
                result = "FAULT_DOCK_TIMEOUT"
            elif distance <= DOCK_MAX:
                wheels()
                if stable == 0 or not still(hold_counts):
                    hold_counts = count()
                    stable = 1
                else:
                    stable += 1
                if stable*period >= 300:
                    result = ("FAULT_DOCK_ALIGNMENT" if any(s.getValue() < 0.04 for s in ir)
                              else f"WAIT_LOAD | Dock B {100*distance:.1f} cm")
            else:
                stable = 0
                left, right = (s.getValue() < 0.04 for s in ir)
                if left and right:
                    result = "FAULT_IR_BOTH"
                else:
                    wheels(1.3 if right else 2.0, 1.3 if left else 2.0)
        elif state == "stop":
            if not still(hold_counts):
                hold_counts, quiet_since = count(), now
            if now-phase_start > 1.8:
                result = "SCAN_MOTION"
            elif now-quiet_since >= 0.3:
                state = "scan"
                phase_start = now
                servo.setPosition(SCAN_ANGLES[0])
                label("SWEEP LEFT")
        elif state == "scan":
            if not still(hold_counts):
                result = "SCAN_MOTION"
            elif now-phase_start > 0.95:
                result = "SCAN_SERVO_OR_RANGE"
            elif now-phase_start >= 0.35 and abs(servo_angle.getValue()-SCAN_ANGLES[scan_index]) < 0.06:
                samples.append(distance)
                if len(samples) == 3:
                    scanned.append(min(samples) if all(map(isfinite,samples)) else float("nan"))
                    scan_index += 1
                    if scan_index == len(SCAN_ANGLES):
                        result = classify_scan(*scanned)
                    else:
                        samples.clear()
                        phase_start = now
                        servo.setPosition(SCAN_ANGLES[scan_index])
                        label(("SWEEP LEFT", "SWEEP RIGHT", "SWEEP CENTER")[scan_index])
        if result:
            wheels()
            servo.setPosition(0)
            label(result)


if __name__ == "__main__":
    run()
