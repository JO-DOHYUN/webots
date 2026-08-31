from controller import Supervisor
import math

from user_config import (
    VEHICLE_LENGTH_M,
    VEHICLE_WIDTH_M,
    VEHICLE_HEIGHT_M,
    VEHICLE_MASS_KG,
    TIRE_DIAMETER_M,
    TIRE_WIDTH_M,
    WHEELBASE_M,
    FRONT_TRACK_M,
    REAR_TRACK_M,
    EQUIVALENT_STEER_DEG,
    TEST_SPEED_KMH,
    TURN_DIRECTION,
    RUN_REVERSE_CIRCLE,
    WHEEL_MASS_KG,
    KNUCKLE_MASS_KG,
)

robot = Supervisor()
TIME_STEP = int(robot.getBasicTimeStep())

# -----------------------------------------------------------------------------
# Geometry helpers
# Webots world uses NUE: +X forward, +Y up, +Z right.
# Positive steering motor rotation turns the wheel toward the vehicle's LEFT.
# -----------------------------------------------------------------------------

def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def wrap_pi(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def node(def_name):
    n = robot.getFromDef(def_name)
    if n is None:
        raise RuntimeError(f"Missing DEF node: {def_name}")
    return n


def set_vec3(def_name, field_name, value):
    node(def_name).getField(field_name).setSFVec3f(value)


def set_float(def_name, field_name, value):
    node(def_name).getField(field_name).setSFFloat(value)


# Basic input checks: deliberately small and explicit.
if WHEELBASE_M <= 0 or FRONT_TRACK_M <= 0 or REAR_TRACK_M <= 0:
    raise ValueError("Wheelbase and tracks must be > 0.")
if TIRE_DIAMETER_M <= 0 or TIRE_WIDTH_M <= 0:
    raise ValueError("Tire dimensions must be > 0.")
if not (1.0 <= abs(EQUIVALENT_STEER_DEG) <= 60.0):
    raise ValueError("EQUIVALENT_STEER_DEG should be between 1 and 60 degrees for this demo.")
if TURN_DIRECTION.upper() not in ("LEFT", "RIGHT"):
    raise ValueError('TURN_DIRECTION must be "LEFT" or "RIGHT".')

steer_abs = math.radians(abs(EQUIVALENT_STEER_DEG))
turn_left = TURN_DIRECTION.upper() == "LEFT"
turn_sign = 1.0 if turn_left else -1.0  # steering sign: + = left, - = right

# Symmetric front/rear counter-phase 4WS geometry.
# R is the radius traced by the vehicle geometric center.
R_CENTER = WHEELBASE_M / (2.0 * math.tan(steer_abs))
ICR_Z = -turn_sign * R_CENTER  # left ICR is on -Z because +Z is vehicle right

# Wheel coordinates relative to vehicle geometric center.
wheel_xyz = {
    "FL": (+WHEELBASE_M / 2.0, 0.0, -FRONT_TRACK_M / 2.0),
    "FR": (+WHEELBASE_M / 2.0, 0.0, +FRONT_TRACK_M / 2.0),
    "RL": (-WHEELBASE_M / 2.0, 0.0, -REAR_TRACK_M / 2.0),
    "RR": (-WHEELBASE_M / 2.0, 0.0, +REAR_TRACK_M / 2.0),
}

# For a wheel at (x,z), pure rolling around common ICR requires:
# tan(delta) = x / (z - ICR_z)
wheel_steer = {}
wheel_path_radius = {}
for key, (x, _, z) in wheel_xyz.items():
    wheel_steer[key] = math.atan(x / (z - ICR_Z))
    wheel_path_radius[key] = math.hypot(x, z - ICR_Z)

# Guard against an unrealistic configuration exceeding the joint limit.
max_actual_deg = max(abs(math.degrees(a)) for a in wheel_steer.values())
if max_actual_deg > 74.0:
    raise ValueError(
        f"Computed inner-wheel angle is {max_actual_deg:.1f} deg, above this demo's 74 deg joint limit. "
        "Reduce EQUIVALENT_STEER_DEG or change wheelbase/track."
    )

# -----------------------------------------------------------------------------
# Apply user_config dimensions to the physical model at startup.
# This keeps normal editing in ONE file: user_config.py.
# -----------------------------------------------------------------------------
tire_radius = TIRE_DIAMETER_M / 2.0
car = node("CAR")
car.getField("translation").setSFVec3f([0.0, tire_radius + 0.015, 0.0])

# Steering pivot positions.
for key, (x, _, z) in wheel_xyz.items():
    set_vec3(f"{key}_STEER_PARAM", "anchor", [x, 0.0, z])
    set_vec3(f"{key}_KNUCKLE", "translation", [x, 0.0, z])

# Tire dimensions: visual geometry is reused as its collision geometry.
for key in ("FL", "FR", "RL", "RR"):
    set_float(f"{key}_TIRE", "radius", tire_radius)
    set_float(f"{key}_TIRE", "height", TIRE_WIDTH_M)
    set_float(f"{key}_WHEEL_PHYSICS", "mass", WHEEL_MASS_KG)
    set_float(f"{key}_KNUCKLE_PHYSICS", "mass", KNUCKLE_MASS_KG)

# Simple COCO-like body proportions derived from overall dimensions.
chassis_len = max(0.8, VEHICLE_LENGTH_M - 0.14)
chassis_wid = max(0.5, VEHICLE_WIDTH_M - 0.08)
set_vec3("CHASSIS_BOX", "size", [chassis_len, 0.14, chassis_wid])
set_vec3("MAIN_COLLISION_BOX", "size", [chassis_len, 0.14, chassis_wid])

cargo_len = VEHICLE_LENGTH_M * 0.59
cargo_wid = VEHICLE_WIDTH_M * 0.82
cargo_hgt = VEHICLE_HEIGHT_M * 0.61
set_vec3("CARGO_BOX", "size", [cargo_len, cargo_hgt, cargo_wid])
set_vec3("CARGO_POSE", "translation", [VEHICLE_LENGTH_M * 0.13, 0.11 + cargo_hgt / 2.0, 0.0])

deck_len = VEHICLE_LENGTH_M * 0.27
set_vec3("DECK_BOX", "size", [deck_len, 0.055, VEHICLE_WIDTH_M * 0.68])
set_vec3("DECK_POSE", "translation", [-VEHICLE_LENGTH_M * 0.35, 0.11, 0.0])

# Main body gets the remaining configured total mass.
main_mass = max(40.0, VEHICLE_MASS_KG - 4.0 * (WHEEL_MASS_KG + KNUCKLE_MASS_KG))
set_float("CAR_PHYSICS", "mass", main_mass)

# -----------------------------------------------------------------------------
# Devices
# -----------------------------------------------------------------------------
steering = {key: robot.getDevice(f"{key.lower()}_steer") for key in wheel_xyz}
wheels = {key: robot.getDevice(f"{key.lower()}_wheel") for key in wheel_xyz}
gps = robot.getDevice("gps")
imu = robot.getDevice("imu")
gps.enable(TIME_STEP)
imu.enable(TIME_STEP)

for key in wheel_xyz:
    steering[key].setVelocity(2.5)
    steering[key].setPosition(wheel_steer[key])
    wheels[key].setPosition(float("inf"))
    wheels[key].setVelocity(0.0)

# -----------------------------------------------------------------------------
# Overlay: only the values that matter for this test.
# -----------------------------------------------------------------------------
def deg(x):
    return math.degrees(x)


def show_status(phase, closure_text=""):
    text = (
        f"COCO 3.0-inspired 4WS | {phase}\n"
        f"L={WHEELBASE_M:.3f} m  Tf={FRONT_TRACK_M:.3f} m  Tr={REAR_TRACK_M:.3f} m\n"
        f"Equivalent: F={turn_sign*abs(EQUIVALENT_STEER_DEG):+.1f} deg  "
        f"R={-turn_sign*abs(EQUIVALENT_STEER_DEG):+.1f} deg\n"
        f"FL={deg(wheel_steer['FL']):+.1f}  FR={deg(wheel_steer['FR']):+.1f}  "
        f"RL={deg(wheel_steer['RL']):+.1f}  RR={deg(wheel_steer['RR']):+.1f} deg\n"
        f"Theoretical vehicle-center Rmin = {R_CENTER:.3f} m\n"
        f"Test speed = {TEST_SPEED_KMH:.1f} km/h"
    )
    if closure_text:
        text += "\n" + closure_text
    robot.setLabel(0, text, 0.015, 0.02, 0.038, 0x102A1A, 0.0, "Arial")

show_status("STEERING SETTLE")

# Allow the steering motors and body to settle before defining the start pose.
for _ in range(max(1, int(1.5 * 1000 / TIME_STEP))):
    if robot.step(TIME_STEP) == -1:
        raise SystemExit

center_speed = TEST_SPEED_KMH / 3.6
omega_abs = center_speed / R_CENTER


def set_drive(direction):
    """direction: +1 forward, -1 reverse, 0 stop."""
    for key in wheel_xyz:
        if direction == 0:
            wheels[key].setVelocity(0.0)
        else:
            wheel_linear_speed = omega_abs * wheel_path_radius[key]
            wheels[key].setVelocity(direction * wheel_linear_speed / tire_radius)


def horizontal_position():
    p = gps.getValues()
    return (p[0], p[2])


def yaw():
    return imu.getRollPitchYaw()[2]


def run_one_circle(direction, label):
    # Record the start only after steering is fully applied.
    start_pos = horizontal_position()
    start_yaw = yaw()
    previous_yaw = start_yaw
    yaw_progress = 0.0

    # In NUE yaw grows to the right/east. Forward LEFT therefore has negative yaw.
    forward_turn_yaw_sign = -1.0 if turn_left else +1.0
    expected_yaw_sign = forward_turn_yaw_sign * direction

    set_drive(direction)
    show_status(label)

    # Safety timeout: ~2.5 theoretical laps maximum.
    theoretical_lap_s = 2.0 * math.pi * R_CENTER / max(center_speed, 0.01)
    timeout_steps = int((theoretical_lap_s * 2.5 + 5.0) * 1000 / TIME_STEP)

    for _ in range(timeout_steps):
        if robot.step(TIME_STEP) == -1:
            return None
        current_yaw = yaw()
        dyaw = wrap_pi(current_yaw - previous_yaw)
        previous_yaw = current_yaw
        yaw_progress += expected_yaw_sign * dyaw
        # Ignore tiny reverse jitter in the accumulator.
        yaw_progress = max(0.0, yaw_progress)
        if yaw_progress >= 2.0 * math.pi:
            break

    set_drive(0)
    for _ in range(max(1, int(0.6 * 1000 / TIME_STEP))):
        if robot.step(TIME_STEP) == -1:
            return None

    end_pos = horizontal_position()
    end_yaw = yaw()
    closure_m = math.hypot(end_pos[0] - start_pos[0], end_pos[1] - start_pos[1])
    yaw_error_deg = abs(math.degrees(wrap_pi(end_yaw - start_yaw)))
    return closure_m, yaw_error_deg


forward_result = run_one_circle(+1, "FORWARD FULL CIRCLE")
if forward_result is None:
    raise SystemExit

f_err, f_yaw = forward_result
summary = f"Forward closure: {f_err*1000:.0f} mm | yaw error {f_yaw:.2f} deg"
show_status("FORWARD DONE", summary)

# Short pause between tests.
for _ in range(max(1, int(1.2 * 1000 / TIME_STEP))):
    if robot.step(TIME_STEP) == -1:
        raise SystemExit

if RUN_REVERSE_CIRCLE:
    reverse_result = run_one_circle(-1, "REVERSE FULL CIRCLE")
    if reverse_result is None:
        raise SystemExit
    r_err, r_yaw = reverse_result
    summary += f"\nReverse closure: {r_err*1000:.0f} mm | yaw error {r_yaw:.2f} deg"

show_status("TEST COMPLETE", summary)
print("=== 4WS circle test complete ===")
print(f"Theoretical vehicle-center radius: {R_CENTER:.4f} m")
print(summary)

# Keep the final view alive.
while robot.step(TIME_STEP) != -1:
    pass
