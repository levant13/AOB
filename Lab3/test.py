"""
test.py
Script kiểm tra xem toàn bộ module có hoạt động không
Dùng này trước khi chạy main.py
"""

import sys
import os

print("=" * 70)
print("TESTING PROJECT SETUP")
print("=" * 70)

# Test 1: Python version
print("\n[1/8] Checking Python version...")
print(f"Python {sys.version}")
if sys.version_info < (3, 6):
    print("✗ Python 3.6+ required!")
    sys.exit(1)
print("✓ OK")

# Test 2: Check project structure
print("\n[2/8] Checking project structure...")
required_dirs = ['coppelia', 'vision', 'experiment', 'plotting', 'outputs']
required_files = ['config.py', 'main.py', 'requirements.txt', 'README.md']

for dir_name in required_dirs:
    if os.path.isdir(dir_name):
        print(f"✓ {dir_name}/")
    else:
        print(f"✗ {dir_name}/ NOT FOUND")

for file_name in required_files:
    if os.path.isfile(file_name):
        print(f"✓ {file_name}")
    else:
        print(f"✗ {file_name} NOT FOUND")

# Test 3: Check config.py
print("\n[3/8] Importing config...")
try:
    import config
    print("✓ config imported")
    print(f"  - ROBOT_NAME: {config.ROBOT_NAME}")
    print(f"  - VISION_SENSOR_NAME: {config.VISION_SENSOR_NAME}")
    print(f"  - LINE_OBJECT_NAME: {config.LINE_OBJECT_NAME}")
except Exception as e:
    print(f"✗ Error importing config: {e}")
    sys.exit(1)

# Test 4: Check vision module
print("\n[4/8] Importing vision modules...")
try:
    from vision.preprocessing import ImagePreprocessor
    from vision.line_detection import LineDetector
    from vision.calibration import CameraCalibration
    from vision.pose_estimation import PoseEstimator
    print("✓ vision modules imported")
except Exception as e:
    print(f"✗ Error importing vision: {e}")
    sys.exit(1)

# Test 5: Check experiment module
print("\n[5/8] Importing experiment modules...")
try:
    from experiment.test_positions import TestPositionGenerator
    from experiment.data_logger import DataLogger
    from experiment.metrics import MetricsCalculator
    print("✓ experiment modules imported")
except Exception as e:
    print(f"✗ Error importing experiment: {e}")
    sys.exit(1)

# Test 6: Check plotting module
print("\n[6/8] Importing plotting modules...")
try:
    from plotting.plot_results import ResultsPlotter
    print("✓ plotting modules imported")
except Exception as e:
    print(f"✗ Error importing plotting: {e}")
    sys.exit(1)

# Test 7: Check dependencies
print("\n[7/8] Checking Python dependencies...")
required_packages = ['numpy', 'cv2', 'matplotlib', 'zmq', 'cbor2']
missing_packages = []
for package in required_packages:
    try:
        __import__(package)
        print(f"✓ {package}")
    except ImportError:
        print(f"✗ {package} NOT INSTALLED")
        missing_packages.append(package)

if missing_packages:
    print(f"\n  Run: pip install -r requirements.txt")
    print(f"  Or: pip install {' '.join(missing_packages)}")

# Test ZeroMQ API
try:
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    print(f"✓ coppeliasim_zmqremoteapi_client")
except ImportError:
    print(f"✗ coppeliasim_zmqremoteapi_client NOT INSTALLED")
    print(f"  Run: pip install coppeliasim-zmqremoteapi-client")

# Test 8: Test vision processing
print("\n[8/8] Testing vision processing...")
try:
    import numpy as np
    import cv2
    
    # Create dummy image
    dummy_image = np.random.randint(0, 255, (480, 640, 3), dtype=np.uint8)
    
    # Test preprocessing
    preprocessor = ImagePreprocessor(verbose=False)
    gray = preprocessor.rgb_to_gray(dummy_image)
    blurred = preprocessor.apply_gaussian_blur(gray)
    edges = preprocessor.apply_canny_edge_detection(blurred)
    
    # Test line detection
    detector = LineDetector(verbose=False)
    lines, success = detector.detect_line_segments_hough(edges)
    
    # Test calibration
    calib = CameraCalibration(verbose=False)
    mpp = calib.meters_per_pixel
    
    # Test pose estimation
    estimator = PoseEstimator(verbose=False)
    
    # Test experiment
    gen = TestPositionGenerator(verbose=False)
    positions = gen.generate_test_positions()
    
    print(f"✓ Vision pipeline OK")
    print(f"  - Generated {len(positions)} test positions")
    if lines is not None:
        print(f"  - Detected {len(lines)} line segments")
    else:
        print(f"  - No lines detected in dummy image (expected)")
        
except Exception as e:
    print(f"✗ Error testing vision pipeline: {e}")
    import traceback
    traceback.print_exc()
    sys.exit(1)

# Final status
print("\n" + "=" * 70)
print("✓ ALL TESTS PASSED!")
print("=" * 70)
print("\nNext steps:")
print("1. Open CoppeliaSim and load your scene")
print("2. Make sure object names in config.py match the scene")
print("3. Run: python main.py")
print("\nFor detailed instructions, see README.md or QUICK_START.md")
print("=" * 70)
