"""User-editable parameters for the COCO 3.0-inspired 4WS demo.

Edit ONLY this block for normal use. Units are meters, kilograms, degrees and km/h.
The official/public COCO 3.0 values are separated from the demo estimates.
"""

# -----------------------------------------------------------------------------
# A. PUBLIC COCO 3.0 VALUES USED FOR THE VISUAL/PHYSICAL SCALE
# -----------------------------------------------------------------------------
VEHICLE_LENGTH_M = 1.700
VEHICLE_WIDTH_M = 0.905
VEHICLE_HEIGHT_M = 1.064
VEHICLE_MASS_KG = 420.0
TIRE_DIAMETER_M = 0.3556       # 14 inch nominal diameter used as a simple demo tire OD
TIRE_WIDTH_M = 0.090           # estimate; replace with measured tire width later
PUBLIC_MAX_SPEED_KMH = 8.0

# -----------------------------------------------------------------------------
# B. DEMO ESTIMATES -- REPLACE THESE WITH YOUR VEHICLE MEASUREMENTS LATER
# -----------------------------------------------------------------------------
WHEELBASE_M = 1.100             # front axle center <-> rear axle center
FRONT_TRACK_M = 0.740           # FL tire center <-> FR tire center
REAR_TRACK_M = 0.740            # RL tire center <-> RR tire center

# One virtual axle-center steering angle.
# Front uses +angle, rear uses -angle. Individual wheel angles are generated
# automatically so all four wheel axes point to one common ICR.
EQUIVALENT_STEER_DEG = 30.0

# Test settings. Low speed is intentional: this is primarily a steering-geometry test.
TEST_SPEED_KMH = 2.0
TURN_DIRECTION = "LEFT"         # "LEFT" or "RIGHT"
RUN_REVERSE_CIRCLE = True       # forward full circle, then reverse full circle

# Simple physical masses for the wheel/knuckle sub-parts.
# The controller automatically assigns the remaining mass to the main body.
WHEEL_MASS_KG = 4.0
KNUCKLE_MASS_KG = 2.0
