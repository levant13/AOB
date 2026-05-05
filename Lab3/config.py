"""
Configuration file for CoppeliaSim Line Detection System
Chứa tất cả các tham số cấu hình cho hệ thống
"""

import os

# ============================================
# CoppeliaSim ZeroMQ Connection Settings
# ============================================
COPPELIA_IP = "127.0.0.1"
COPPELIA_PORT = 23000  # ZeroMQ Remote API port
CONNECTION_TIMEOUT = 5000  # milliseconds

# ============================================
# Object Names in CoppeliaSim Scene (with / prefix for ZeroMQ)
# ============================================
ROBOT_NAME = "/PioneerP3DX"  # Tên robot trong scene
VISION_SENSOR_NAME = "/Vision_Sensor"  # Tên camera
LINE_OBJECT_NAME = "/LineReference"  # Tên line object
FLOOR_NAME = "/Floor"  # Tên floor/ground

# ============================================
# Camera Specifications
# ============================================
CAMERA_WIDTH = 640  # pixels
CAMERA_HEIGHT = 480  # pixels
CAMERA_FOV = 60.0  # degrees - Field of View
CAMERA_FAR_PLANE = 10.0  # meters
CAMERA_NEAR_PLANE = 0.01  # meters
VISION_SENSOR_FLIP_VERTICAL = True  # CoppeliaSim image origin is bottom-left

# ============================================
# Line Reference Specifications
# ============================================
# Tọa độ hai đầu của đường chuẩn trong hệ tọa độ world (global)
# Sẽ được cập nhật sau khi lấy từ CoppeliaSim
LINE_START_POINT = [0.0, -3.0, 0.01]  # [x, y, z] - điểm đầu
LINE_END_POINT = [0.0, 3.0, 0.01]  # [x, y, z] - điểm cuối

# ============================================
# Robot Start Position (for phase reset)
# ============================================
START_POSITION = [0.0, -1.0, 0.15]  # [x, y, z] - vị trí xuất phát
START_ORIENTATION = [0.0, 0.0, 0.0]  # [roll, pitch, yaw] - hướng xuất phát
RESET_PAUSE_SECONDS = 1.0  # Chờ ổn định sau khi reset position

# ============================================
# Image Processing Parameters
# ============================================
# Preprocessing
BLUR_KERNEL_SIZE = (5, 5)

# Canny Edge Detection
CANNY_THRESHOLD1 = 50  # Lower threshold
CANNY_THRESHOLD2 = 150  # Upper threshold

# HoughLinesP - Phát hiện đoạn thẳng
HOUGH_RHO = 1  # Distance resolution in pixels
HOUGH_THETA = 1 * 3.14159 / 180  # Angle resolution in radians (1 degree)
HOUGH_THRESHOLD = 30  # Minimum number of votes
HOUGH_MIN_LINE_LENGTH = 30  # Minimum line length in pixels
HOUGH_MAX_LINE_GAP = 10  # Maximum gap between line segments

# Line Fitting Parameters
MIN_LINE_LENGTH_PIXELS = 20  # Minimum length of detected line
COLLINEAR_DISTANCE_THRESHOLD = 2.0  # pixels - để gom các segment cùng đường

# ============================================
# Calibration Parameters
# ============================================
# Với camera top-down hoặc xác định từ hiệu chuẩn
CAMERA_HEIGHT_FROM_GROUND = 0.15  # meters - chiều cao camera từ mặt đất
PIXELS_PER_METER = None  # Sẽ tính từ FOV nếu là camera perspective

# ============================================
# Experiment Parameters
# ============================================
# Danh sách khoảng cách test (meters)
TEST_DISTANCES = [0.1, 0.3, 0.6, 1.0]

# Danh sách góc test (degrees)
TEST_ANGLES = [-30, -15, 0, 15, 30]

# Số vị trí dọc line
TEST_POSITIONS_ALONG_LINE = 5

# Delay giữa các test (seconds)
TEST_DELAY = 0.5

# ============================================
# Simulation Control Parameters
# ============================================
SIMULATION_DURATION = 60  # Total simulation time in seconds
FRAMES_PER_CASE = 15  # Number of frames to capture for each control case
CAPTURE_INTERVAL = 0.3  # Capture frame every N seconds
CASE_DURATION_MAX = 5.0  # Safety timeout for each control case
USE_STEPPING = True  # Use stepping mode (True) or continuous (False)
SIMULATION_TIME_STEP = 0.01  # seconds - for continuous mode
PHASE_DURATION = CASE_DURATION_MAX  # seconds per control case
EMA_ALPHA_DISTANCE = 0.3  # Smoothing factor for measured_distance

# ============================================
# Robot Motor Configuration
# ============================================
# Motor names for PioneerP3DX
LEFT_MOTOR_NAME = "/PioneerP3DX/leftMotor"
RIGHT_MOTOR_NAME = "/PioneerP3DX/rightMotor"

# Motor velocity limits
MAX_MOTOR_VELOCITY = 4.0  # m/s
MIN_MOTOR_VELOCITY = -4.0  # m/s

# Robot physical parameters
WHEEL_RADIUS = 0.0975  # meters (PioneerP3DX)
WHEEL_BASE = 0.33  # meters - distance between wheels

# Control case defaults
CONTROL_STRAIGHT_LEFT_VEL = 1.0
CONTROL_STRAIGHT_RIGHT_VEL = 1.0
CONTROL_SLOW_LEFT_VEL = 0.7
CONTROL_SLOW_RIGHT_VEL = 0.7
ANGLE_TEST_DISTANCE = 0.5
ALONG_LINE_DISTANCE = 0.5
POSITIONS_ALONG_LINE = [-1.0, -0.5, 0.0, 0.5, 1.0]

# ============================================
# Movement Phases Configuration
# ============================================
# Phase 1: Drive forward slow (0-10s)
PHASE1_DURATION = 10
PHASE1_SPEED = 0.3  # m/s
PHASE1_LEFT_VEL = 0.3
PHASE1_RIGHT_VEL = 0.3

# Phase 2: Rotate left slightly (10-20s)
PHASE2_DURATION = 10
PHASE2_LEFT_VEL = 0.2
PHASE2_RIGHT_VEL = 0.4  # Right faster = turn left

# Phase 3: Drive forward (20-30s)
PHASE3_DURATION = 10
PHASE3_LEFT_VEL = 0.5
PHASE3_RIGHT_VEL = 0.5

# Phase 4: Rotate right slightly (30-40s)
PHASE4_DURATION = 10
PHASE4_LEFT_VEL = 0.4
PHASE4_RIGHT_VEL = 0.2  # Left faster = turn right

# Phase 5: Drive along line (40-60s)
PHASE5_DURATION = 20
PHASE5_LEFT_VEL = 0.4
PHASE5_RIGHT_VEL = 0.4

# ============================================
# Output Paths
# ============================================
BASE_OUTPUT_DIR = os.path.join(os.path.dirname(__file__), "outputs")
OUTPUT_IMAGES_DIR = os.path.join(BASE_OUTPUT_DIR, "images")
OUTPUT_LOGS_DIR = os.path.join(BASE_OUTPUT_DIR, "logs")
OUTPUT_PLOTS_DIR = os.path.join(BASE_OUTPUT_DIR, "plots")

# Tên file CSV log
LOG_FILENAME = "detection_log.csv"
LOG_FILEPATH = os.path.join(OUTPUT_LOGS_DIR, LOG_FILENAME)

# ============================================
# Logging & Visualization
# ============================================
SAVE_DEBUG_IMAGES = True  # Lưu ảnh debug
SAVE_DETECTION_IMAGES = True  # Lưu ảnh có vẽ line detect
DEBUG_IMAGE_INTERVAL = 1  # Lưu ảnh cứ mấy frame

# ============================================
# Simulation Settings
# ============================================
SIMULATION_TIMESTEP = 0.05  # seconds - thời gian mỗi step
SYNCHRONOUS_MODE = True  # Chạy synchronous nếu có thể
VERBOSITY = 1  # 0=silent, 1=normal, 2=detailed


def ensure_output_dirs():
    """Tạo các thư mục output cần thiết."""
    for output_dir in (OUTPUT_IMAGES_DIR, OUTPUT_LOGS_DIR, OUTPUT_PLOTS_DIR):
        os.makedirs(output_dir, exist_ok=True)
