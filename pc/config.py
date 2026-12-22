"""Configuration constants of the animal deterrent system (no hardware imports)."""

# ---- Serial link ----------------------------------------------------
TESZT_MOD = True            # True = no Arduino needed, commands are logged only
SERIAL_PORT = "COM8"        # Arduino COM port
SERIAL_BAUD = 115200

# ---- Camera ---------------------------------------------------------
CAMERA_INDEX = 0
FRAME_WIDTH = 1280
FRAME_HEIGHT = 720
# Logitech C920: the datasheet gives a 78 deg DIAGONAL FOV. Horizontal and
# vertical FOV follow from the pinhole model for a 16:9 frame:
#   tan(fov_h/2) = tan(78/2) * 16/sqrt(16^2+9^2),  tan(fov_v/2) = tan(78/2) * 9/sqrt(16^2+9^2)
CAMERA_FOV_H = 70.4         # horizontal FOV (degrees)
CAMERA_FOV_V = 43.3         # vertical FOV (degrees)

# ---- Detector -------------------------------------------------------
MODEL_PATH = "yolo11n.pt"   # nano model: best accuracy/latency trade-off on CPU (thesis 7.2)
CONF_THRESHOLD = 0.60       # minimum YOLO confidence for a deterrable target
TARGET_CLASSES = {15: "cat", 16: "dog"}   # COCO class IDs to deter
PERSON_CLASS_ID = 0                        # COCO "person"

# ---- Safety (person exclusion) -------------------------------------
# The person threshold is deliberately LOWER than the target threshold:
# a missed person is far more costly than a false person alarm.
PERSON_CONF_THRESHOLD = 0.35
PERSON_HOLD_S = 2.0         # the lock stays on at least this long after the last person detection
PERSON_CLEAR_FRAMES = 10    # ... and for this many consecutive person-free frames

# ---- PID (incremental form: output is added to the servo angle) -----
# Values chosen with eval/simulate_tracking.py (see thesis section 7.4).
PID_KP = 0.3
PID_KI = 0.0
PID_KD = 0.0

# ---- Predictive aiming ----------------------------------------------
# 0 = prediction off. Prediction only helps if the camera heading at capture time
# is measured (Controller.step pan_meas/tilt_meas); with the open-loop command as
# heading estimate it destabilises the loop (see thesis section 7.4).
PRED_FRAMES = 0             # how many frames to extrapolate ahead (world-frame angles)

# ---- Mechanical geometry --------------------------------------------
NOZZLE_OFFSET_Y = 40        # nozzle-to-camera vertical offset in pixels
PAN_MIN, PAN_MAX = 0, 180
TILT_MIN, TILT_MAX = 30, 150
PAN_HOME, TILT_HOME = 90, 90

# ---- Firing logic ---------------------------------------------------
FIRE_ERROR_PX = 45          # max pixel error from crosshair to allow firing
FIRE_STABLE_FRAMES = 5      # consecutive on-target frames required
LOST_TARGET_TIMEOUT = 1.5   # seconds without target before returning home
