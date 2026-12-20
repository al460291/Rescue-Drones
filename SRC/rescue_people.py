"""Robotics Academy / Unibotics: autonomous rescue mission.
Run as code.py in the Rescue People exercise with the HAL backend.
The simulator's individual survivor poses are NOT used by this program.
"""
import HAL
import WebGUI
import Frequency
import cv2
import numpy as np
import time
import math
import csv
import json

# ---------- Mission configuration ----------
FLIGHT_HEIGHT = 3.0
FREQUENCY = 10
HOME_X, HOME_Y = 0.0, 0.0
TARGET_X, TARGET_Y = 34.0, -35.5
SEARCH_HALF_SIZE = 9.0
LANE_STEP = 2.0
POSITION_TOLERANCE = 0.5
LAND_TOLERANCE = 0.30
YAW_COMMAND = 0.0

# ---------- Camera calibration ----------
# Values read from /drone/ventral_cam/camera_info.
CALIB_WIDTH, CALIB_HEIGHT = 320, 240
FX, FY = 282.800407, 282.800446
CX, CY = 160.0, 120.0
# quadrotor.urdf.xacro: xyz="0 0 0", rpy="0 1.57 0".
# Some other quadrotor variants use a -0.05 m Z offset.
CAMERA_OFFSET = np.array([0.0, 0.0, 0.0])
CAMERA_PITCH = 1.57
SEA_LEVEL = 0.0

# ---------- Detector and tracking ----------
CASCADE_PATH = "/resources/exercises/rescue_people/haarcascade_frontalface_default.xml"
ANGLES = [-90, 0, 90, 180, -45, 45, -135, 135]
DETECTION_INTERVAL = 0.25  # wall-clock seconds between image processing cycles
MATCH_RADIUS = 1.5         # metres
MIN_CONFIRMATIONS = 3      # separate changed-image observations
PENDING_TIMEOUT = 10.0    # wall-clock seconds
MIN_CONTRAST = 10.0
MIN_EDGE_DENSITY = 0.02

face_cascade = cv2.CascadeClassifier(CASCADE_PATH)
if face_cascade.empty():
    raise RuntimeError("Could not load Haar Cascade: " + CASCADE_PATH)


def rotation_matrix(roll, pitch, yaw):
    """Body-to-world rotation: Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
        [-sp, cp*sr, cp*cr],
    ])


def estimate_face_position(box, image_shape, position, orientation):
    """Project the detected face centre onto the sea plane.

    Gazebo camera axes: +X forward, +Y left, +Z up.
    Image coordinates u increase rightward and v downward.
    Output is an estimated FACE centre, not the model body's origin.
    """
    height, width = image_shape[:2]
    bx, by, bw, bh = box
    u, v = bx + bw / 2.0, by + bh / 2.0

    # Adjust intrinsic coordinates if WebGUI/HAL provides a resized image.
    fx = FX * width / CALIB_WIDTH
    fy = FY * height / CALIB_HEIGHT
    cx = CX * width / CALIB_WIDTH
    cy = CY * height / CALIB_HEIGHT

    ray_camera = np.array([1.0, -(u-cx)/fx, -(v-cy)/fy])
    body_to_world = rotation_matrix(*orientation)
    camera_to_body = rotation_matrix(0.0, CAMERA_PITCH, 0.0)
    ray_world = body_to_world @ camera_to_body @ ray_camera
    origin = np.asarray(position, dtype=float) + body_to_world @ CAMERA_OFFSET

    # Reject rays that do not intersect the sea in front of the camera.
    if ray_world[2] >= -1e-6 or origin[2] <= SEA_LEVEL:
        return None

    t = (SEA_LEVEL - origin[2]) / ray_world[2]
    point = origin + t * ray_world
    return point[:2] if np.all(np.isfinite(point)) else None


def generate_waypoints():
    """Centre approach followed by alternating parallel scan lines."""
    xmin, xmax = TARGET_X-SEARCH_HALF_SIZE, TARGET_X+SEARCH_HALF_SIZE
    ymin, ymax = TARGET_Y-SEARCH_HALF_SIZE, TARGET_Y+SEARCH_HALF_SIZE
    rows = np.linspace(xmin, xmax,
                       int(math.ceil((xmax-xmin)/LANE_STEP)) + 1)
    points = [(TARGET_X, TARGET_Y)]
    for i, x in enumerate(rows):
        if i % 2 == 0:
            points.extend([(float(x), ymin), (float(x), ymax)])
        else:
            points.extend([(float(x), ymax), (float(x), ymin)])
    return points


def inside_search_area(x, y, margin=0.0):
    return (abs(x-TARGET_X) <= SEARCH_HALF_SIZE+margin
            and abs(y-TARGET_Y) <= SEARCH_HALF_SIZE+margin)


def detect_faces(image):
    """Rotation-tolerant Haar detection with texture rejection."""
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    height, width = gray.shape[:2]
    center = (width/2.0, height/2.0)
    detected = []

    for angle in ANGLES:
        matrix = cv2.getRotationMatrix2D(center, angle, 1.0)
        cos, sin = abs(matrix[0, 0]), abs(matrix[0, 1])
        new_width = int(np.ceil(width*cos + height*sin))
        new_height = int(np.ceil(height*cos + width*sin))
        matrix[0, 2] += new_width/2.0 - center[0]
        matrix[1, 2] += new_height/2.0 - center[1]

        rotated = cv2.warpAffine(gray, matrix, (new_width, new_height),
                                 borderMode=cv2.BORDER_REPLICATE)
        faces = face_cascade.detectMultiScale(
            rotated, scaleFactor=1.1, minNeighbors=5, minSize=(24, 24)
        )
        inverse = cv2.invertAffineTransform(matrix)

        for x, y, w, h in faces:
            roi = rotated[y:y+h, x:x+w]
            if roi.size == 0 or float(np.std(roi)) < MIN_CONTRAST:
                continue
            edges = cv2.Canny(roi, 35, 90)
            if np.count_nonzero(edges)/edges.size < MIN_EDGE_DENSITY:
                continue

            corners = np.array([[[x, y], [x+w, y], [x+w, y+h], [x, y+h]]],
                               dtype=np.float32)
            original = cv2.transform(corners, inverse)
            rx, ry, rw, rh = cv2.boundingRect(original)
            x1, y1 = max(0, rx), max(0, ry)
            x2, y2 = min(width, rx+rw), min(height, ry+rh)
            if x2 <= x1 or y2 <= y1:
                continue

            # Discard heavily clipped / out-of-image rotation artefacts.
            if (x2-x1)*(y2-y1) < 0.75*rw*rh:
                continue

            box = (x1, y1, x2-x1, y2-y1)
            cx, cy = x1+box[2]/2.0, y1+box[3]/2.0
            duplicate = any(
                np.hypot(cx-(px+pw/2.0), cy-(py+ph/2.0))
                < 0.5*max(box[2], box[3], pw, ph)
                for px, py, pw, ph in detected
            )
            if not duplicate:
                detected.append(box)

    return detected


def confirmed_tracks(tracks):
    return [t for t in tracks if t["id"] is not None]


def record_observation(point, tracks, sample_id, now):
    """Associate nearby world positions; confirm only after repeated observations."""
    point = np.asarray(point, dtype=float)
    tracks[:] = [t for t in tracks if t["id"] is not None
                 or now-t["last_seen"] <= PENDING_TIMEOUT]
    nearby = [
        (float(np.linalg.norm(t["position"]-point)), t)
        for t in tracks
        if np.linalg.norm(t["position"]-point) <= MATCH_RADIUS
    ]

    if nearby:
        _, track = min(nearby, key=lambda pair: pair[0])
        if track["sample"] != sample_id:
            track["hits"] += 1
            track["position"] += (point-track["position"])/track["hits"]
            track["sample"] = sample_id
            track["last_seen"] = now
    else:
        track = {"position": point.copy(), "hits": 1, "id": None,
                 "last_seen": now, "sample": sample_id}
        tracks.append(track)

    if track["id"] is None and track["hits"] >= MIN_CONFIRMATIONS:
        track["id"] = len(confirmed_tracks(tracks)) + 1
        px, py = track["position"]
        print(f"SURVIVOR #{track['id']} CONFIRMED: X={px:.2f} Y={py:.2f}",
              flush=True)
    return track


def save_results(tracks, search_time, total_time, waypoints_reached,
                 total_waypoints, max_faces, detection_frames, path_m, status):
    """Persist estimated face positions and actual mission metrics."""
    rows = confirmed_tracks(tracks)
    summary = {
        "status": status,
        "flight_height_m": FLIGHT_HEIGHT,
        "search_center_m": [TARGET_X, TARGET_Y],
        "search_side_m": 2*SEARCH_HALF_SIZE,
        "lane_step_m": LANE_STEP,
        "waypoints_reached": waypoints_reached,
        "waypoints_total": total_waypoints,
        "search_elapsed_wall_s": round(search_time, 2),
        "mission_elapsed_wall_s": round(total_time, 2),
        "horizontal_path_m": round(path_m, 2),
        "max_faces_one_image": max_faces,
        "images_with_detections": detection_frames,
        "confirmed_survivor_candidates": len(rows),
        "ground_truth_verified": False
    }

    print("\n========== RESCUE RESULTS ==========", flush=True)
    for key, value in summary.items():
        print(f"{key}: {value}", flush=True)

    for t in rows:
        px, py = t["position"]
        print(f"Survivor {t['id']}: X={px:.2f} Y={py:.2f} "
              f"observations={t['hits']}", flush=True)

    try:
        with open("/tmp/rescue_survivors.csv", "w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["id", "face_x_m", "face_y_m", "observations"])
            for t in rows:
                px, py = t["position"]
                writer.writerow([t["id"], round(float(px), 3),
                                 round(float(py), 3), t["hits"]])
        with open("/tmp/rescue_summary.json", "w") as file:
            json.dump(summary, file, indent=2)
        print("Saved /tmp/rescue_survivors.csv and /tmp/rescue_summary.json",
              flush=True)
    except OSError as error:
        print("Results export failed:", error, flush=True)


# ---------- Mission initialization ----------
waypoints = generate_waypoints()
tracks = []
waypoint_index = 0
waypoints_reached = 0
state = "TAKEOFF"

last_log = 0.0
last_detection = 0.0
last_image = None
sample_id = 0
max_faces = 0
face_count = 0
detection_frames = 0
horizontal_path = 0.0
previous_pos = None
search_time = 0.0
start_time = time.monotonic()
land_requested_time = None
landing_warning = False

print(f"Mission starting: {len(waypoints)} waypoints", flush=True)
HAL.takeoff(FLIGHT_HEIGHT)

# ---------- Main control loop ----------
while True:
    Frequency.tick(FREQUENCY)
    now = time.monotonic()

    position = np.asarray(HAL.get_position(), dtype=float).reshape(-1)
    if position.size != 3 or not np.all(np.isfinite(position)):
        continue
    x, y, z = position
    if previous_pos is not None and state != "DONE":
        horizontal_path += float(np.linalg.norm(position[:2]-previous_pos[:2]))
    previous_pos = position.copy()

    if state == "TAKEOFF" and z >= FLIGHT_HEIGHT-0.3:
        state = "APPROACH"
        print("Flight altitude reached", flush=True)

    distance = 0.0
    if state in ("APPROACH", "SEARCH"):
        tx, ty = waypoints[waypoint_index]
        distance = float(np.hypot(tx-x, ty-y))
        HAL.set_cmd_pos(tx, ty, FLIGHT_HEIGHT, YAW_COMMAND)

        if distance <= POSITION_TOLERANCE:
            waypoints_reached = waypoint_index+1
            print(f"Waypoint {waypoints_reached}/{len(waypoints)} reached",
                  flush=True)
            if waypoint_index+1 < len(waypoints):
                waypoint_index += 1
                state = "SEARCH"
            else:
                search_time = now-start_time
                state = "RETURN"
                print("SEARCH COMPLETED! Returning to the boat.", flush=True)
                save_results(tracks, search_time, search_time,
                             waypoints_reached, len(waypoints), max_faces,
                             detection_frames, horizontal_path, "returning")

    elif state == "RETURN":
        distance = float(np.hypot(HOME_X-x, HOME_Y-y))
        HAL.set_cmd_pos(HOME_X, HOME_Y, FLIGHT_HEIGHT, YAW_COMMAND)
        if distance <= LAND_TOLERANCE:
            state = "LANDING"
            land_requested_time = now
            print("Boat reached. Landing.", flush=True)
            HAL.land()

    elif state == "LANDING":
        if HAL.get_landed_state() == 1:
            state = "DONE"
            save_results(tracks, search_time, now-start_time,
                         waypoints_reached, len(waypoints), max_faces,
                         detection_frames, horizontal_path, "landed")
            print("MISSION COMPLETED!", flush=True)
        elif now-land_requested_time > 30 and not landing_warning:
            landing_warning = True
            print("Landing not yet confirmed; inspect Gazebo.", flush=True)

    # Keep computer vision separate from the 10 Hz control loop.
    if now-last_detection >= DETECTION_INTERVAL:
        last_detection = now
        frontal = HAL.get_frontal_image()
        ventral = HAL.get_ventral_image()
        if frontal is not None and frontal.size > 0:
            WebGUI.showImage(frontal)

        face_count = 0
        if ventral is not None and ventral.size > 0:
            output = ventral.copy()
            active_search = (state in ("APPROACH", "SEARCH")
                             and inside_search_area(x, y, margin=1.0))

            if active_search:
                faces = detect_faces(ventral)
                face_count = len(faces)
                max_faces = max(max_faces, face_count)
                new_image = (last_image is None
                             or not np.array_equal(last_image, ventral))
                if new_image:
                    sample_id += 1
                    if face_count:
                        detection_frames += 1
                    last_image = ventral.copy()

                # Read attitude at the image processing cycle; this is an
                # approximation because HAL frames and positions lack a common timestamp.
                orientation = np.asarray(HAL.get_orientation(),
                                         dtype=float).reshape(-1)
                if orientation.size == 3 and np.all(np.isfinite(orientation)):
                    for box in faces:
                        bx, by, bw, bh = box
                        label = "Candidate"
                        color = (0, 165, 255)
                        # Avoid localising a face clipped by the frame border.
                        h, w = ventral.shape[:2]
                        valid_box = (bx > 0 and by > 0 and bx+bw < w and by+bh < h)
                        if new_image and valid_box:
                            point = estimate_face_position(
                                box, ventral.shape, position, orientation
                            )
                            if point is not None and inside_search_area(*point,
                                                                        margin=1.5):
                                track = record_observation(point, tracks, sample_id, now)
                                if track["id"] is not None:
                                    label = f"Survivor #{track['id']}"
                                    color = (0, 255, 0)
                                else:
                                    label = f"Candidate {track['hits']}/{MIN_CONFIRMATIONS}"
                        cv2.rectangle(output, (bx, by), (bx+bw, by+bh), color, 2)
                        cv2.putText(output, label, (bx, max(12, by-4)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, color, 1)

            cv2.putText(output, f"Faces: {face_count}", (5, 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.putText(output, f"Confirmed: {len(confirmed_tracks(tracks))}", (5, 34),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.putText(output, f"{state} {waypoints_reached}/{len(waypoints)}", (5, 52),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 0), 1)
            WebGUI.showLeftImage(output)

    if state != "DONE" and now-last_log >= 2.0:
        print(f"{state} | WP {waypoints_reached}/{len(waypoints)} "
              f"| XYZ=({x:.2f}, {y:.2f}, {z:.2f}) | Dist={distance:.2f} "
              f"| Faces={face_count} | Confirmed={len(confirmed_tracks(tracks))}",
              flush=True)
        last_log = now

