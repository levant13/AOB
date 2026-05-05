# lab3_line_detection.py

import numpy as np
import cv2
import csv
import matplotlib.pyplot as plt
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


# ===== Config =====
ROBOT_NAME = "/PioneerP3DX"
VISION_SENSOR_NAME = "/Vision_Sensor"
LINE_START = [0.0, -3.0, 0.01]
LINE_END = [0.0, 3.0, 0.01]


# ===== Connect =====
def connect():
    client = RemoteAPIClient()
    sim = client.require("sim")
    return sim


# ===== Vision =====
def get_vision_image(sim, vision_sensor):
    img, res = sim.getVisionSensorImg(vision_sensor)
    w, h = int(res[0]), int(res[1])

    arr = np.frombuffer(img, dtype=np.uint8)
    image_rgb = arr.reshape((h, w, 3))
    image_rgb = cv2.flip(image_rgb, 0)

    return cv2.cvtColor(image_rgb, cv2.COLOR_RGB2BGR)


# ===== OpenCV Pipeline =====
def detect_line(image_bgr):
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    edges = cv2.Canny(blur, 50, 150)

    lines = cv2.HoughLinesP(
        edges,
        rho=1,
        theta=np.pi / 180,
        threshold=30,
        minLineLength=30,
        maxLineGap=10
    )

    if lines is None:
        return None, edges

    points = []
    for x1, y1, x2, y2 in lines.reshape(-1, 4):
        points.append([x1, y1])
        points.append([x2, y2])

    points = np.asarray(points, dtype=np.float32)
    fitted = cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01)

    return fitted.reshape(4), edges


# ===== Geometry =====
def normalize_line_angle(angle):
    angle = (angle + np.pi) % (2 * np.pi) - np.pi
    if angle > np.pi / 2:
        angle -= np.pi
    elif angle < -np.pi / 2:
        angle += np.pi
    return angle


def build_world_line(line_start, line_end):
    p1 = np.asarray(line_start[:2], dtype=float)
    p2 = np.asarray(line_end[:2], dtype=float)

    v = p2 - p1
    v = v / np.linalg.norm(v)

    return np.array([v[0], v[1], p1[0], p1[1]])


def transform_line_to_robot(line_world, robot_pose):
    vx, vy, x0, y0 = line_world

    robot_pos = np.asarray(robot_pose["position"][:2])
    yaw = robot_pose["orientation"][2]

    c = np.cos(yaw)
    s = np.sin(yaw)

    p = np.array([x0, y0]) - robot_pos

    x0_r = p[0] * c + p[1] * s
    y0_r = -p[0] * s + p[1] * c

    vx_r = vx * c + vy * s
    vy_r = -vx * s + vy * c

    n = np.hypot(vx_r, vy_r)
    return np.array([vx_r / n, vy_r / n, x0_r, y0_r])


def distance_angle_to_line(line_robot):
    vx, vy, x0, y0 = line_robot

    a = -vy
    b = vx
    c = vy * x0 - vx * y0

    signed_distance = c / np.hypot(a, b)
    distance = abs(signed_distance)

    angle = normalize_line_angle(np.arctan2(vy, vx))

    return distance, np.degrees(angle)


# ===== EMA Filter =====
class EMAFilter:
    def __init__(self, alpha=0.3):
        self.alpha = alpha
        self.value = None

    def update(self, x):
        if self.value is None:
            self.value = x
        else:
            self.value = self.alpha * x + (1 - self.alpha) * self.value
        return self.value


# ===== Main Experiment =====
def main():
    sim = connect()

    robot = sim.getObject(ROBOT_NAME)
    vision_sensor = sim.getObject(VISION_SENSOR_NAME)

    line_world = build_world_line(LINE_START, LINE_END)
    distance_filter = EMAFilter(alpha=0.3)

    rows = []

    sim.startSimulation()

    for frame_id in range(1, 101):
        image = get_vision_image(sim, vision_sensor)
        image_line, edges = detect_line(image)

        robot_pose = {
            "position": sim.getObjectPosition(robot, -1),
            "orientation": sim.getObjectOrientation(robot, -1),
        }

        line_robot = transform_line_to_robot(line_world, robot_pose)

        true_distance, true_angle = distance_angle_to_line(line_robot)

        noise = np.random.normal(0, 0.015)
        measured_distance = true_distance + noise
        filtered_distance = distance_filter.update(measured_distance)

        detection_success = image_line is not None

        rows.append([
            frame_id,
            true_distance,
            measured_distance,
            filtered_distance,
            true_angle,
            detection_success
        ])

        print(
            f"frame={frame_id}, "
            f"true={true_distance:.3f}, "
            f"measured={measured_distance:.3f}, "
            f"filtered={filtered_distance:.3f}"
        )

        sim.step()

    sim.stopSimulation()

    with open("lab3_log.csv", "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "frame_id",
            "true_distance",
            "measured_distance",
            "filtered_distance",
            "true_angle",
            "detection_success"
        ])
        writer.writerows(rows)

    plot_results(rows)


# ===== Plot =====
def plot_results(rows):
    rows = np.asarray(rows, dtype=float)

    frame = rows[:, 0]
    true_d = rows[:, 1]
    measured_d = rows[:, 2]
    filtered_d = rows[:, 3]

    plt.figure(figsize=(7, 4))
    plt.plot(frame, measured_d, "o-", label="raw")
    plt.plot(frame, filtered_d, "s-", label="filtered")
    plt.plot(frame, true_d, "--", label="true")

    plt.xlabel("Frame")
    plt.ylabel("Distance, m")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig("lab3_distance_time_series.png", dpi=200)


if __name__ == "__main__":
    main()
