import cv2
import numpy as np
import requests
import threading
import socket
import time

# ==========================================
# Network Configuration
# ==========================================
ROVER_BASE_URL = "http://10.155.90.241"  # ESP32-S3 Rover Dashboard URL
CAM_HOST = "10.155.90.216"             # Sirf IP (baghair "http://")
CAM_PORT = 81

# Approximate distance mapping from contour area (tune with real cm measurements)
KNOWN_AREA_AT_20CM = 12000.0
KNOWN_DIST_CM = 20.0

# ==========================================
# 1. Calibrated HSV Color Boundaries
# ==========================================
LOWER_RED_1 = np.array([0, 120, 70])
UPPER_RED_1 = np.array([10, 255, 255])
LOWER_RED_2 = np.array([170, 120, 70])
UPPER_RED_2 = np.array([180, 255, 255])

LOWER_GREEN = np.array([35, 100, 60])
UPPER_GREEN = np.array([85, 255, 255])

LOWER_BLUE = np.array([95, 120, 60])
UPPER_BLUE = np.array([135, 255, 255])

COLOR_MAP = {
    'R': ((0, 0, 255), "Red"),
    'G': ((0, 255, 0), "Green"),
    'B': ((255, 0, 0), "Blue")
}

# ESP32-S3 /cmd?c= ke mutabiq commands
CMD_MAP = {
    "FWD": "FORWARD",
    "BACK": "BACKWARD",
    "LEFT": "LEFT",
    "RIGHT": "RIGHT",
    "STOP": "STOP"
}


# ==========================================
# 2. Background Camera Stream Thread
# ==========================================
class CameraStream:
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.latest_jpg = None
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.thread.start()

    def _connect(self):
        for attempt in range(1, 6):
            try:
                print(f"[INFO] Connecting to ESP32-CAM ({self.host}:{self.port}) - Attempt {attempt}/5...")
                s = socket.create_connection((self.host, self.port), timeout=5.0)
                s.settimeout(3.0)
                http_req = (
                    f"GET /stream HTTP/1.1\r\n"
                    f"Host: {self.host}:{self.port}\r\n"
                    f"Connection: keep-alive\r\n\r\n"
                ).encode("utf-8")
                s.sendall(http_req)
                print("[SUCCESS] Connected to ESP32-CAM stream!")
                return s
            except Exception as e:
                print(f"[WARN] Attempt {attempt} failed ({e}), retrying...")
                time.sleep(1.5)
        return None

    def _reader_loop(self):
        sock = self._connect()
        buf = b""
        while self.running:
            if sock is None:
                time.sleep(2.0)
                sock = self._connect()
                continue
            try:
                chunk = sock.recv(16384)
                if not chunk:
                    raise ConnectionError("Stream closed")
                buf += chunk

                end = buf.rfind(b"\xff\xd9")
                if end != -1:
                    start = buf.rfind(b"\xff\xd8", 0, end)
                    if start != -1:
                        with self.lock:
                            self.latest_jpg = buf[start:end + 2]
                        buf = buf[end + 2:]
                if len(buf) > 200000:
                    buf = b""
            except Exception as e:
                print(f"[WARN] Stream stalled ({e}), reconnecting...")
                try:
                    sock.close()
                except Exception:
                    pass
                sock = None
                buf = b""

    def read_frame(self):
        with self.lock:
            jpg = self.latest_jpg
            self.latest_jpg = None
        if jpg is None:
            return None
        return cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)

    def stop(self):
        self.running = False


# ==========================================
# 3. Non-Blocking Rover HTTP Worker
# ==========================================
class RoverController:
    def __init__(self, base_url):
        self.base_url = base_url.rstrip("/")
        self.session = requests.Session()
        self.pending_cmd = None
        self.pending_dist = None
        self.target_color = "NONE"
        self.last_poll = 0.0
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._sender_loop, daemon=True)
        self.thread.start()

    def send_cmd(self, short_cmd):
        with self.lock:
            self.pending_cmd = CMD_MAP.get(short_cmd, "STOP")

    def send_dist(self, dist_cm, pos="CENTER"):
        with self.lock:
            self.pending_dist = (round(float(dist_cm), 1), pos)

    def get_target_color(self):
        with self.lock:
            return self.target_color

    def _sender_loop(self):
        while self.running:
            cmd_to_send = None
            dist_to_send = None

            with self.lock:
                if self.pending_cmd is not None:
                    cmd_to_send = self.pending_cmd
                    self.pending_cmd = None
                if self.pending_dist is not None:
                    dist_to_send = self.pending_dist
                    self.pending_dist = None

            if cmd_to_send is not None:
                try:
                    resp = self.session.get(
                        f"{self.base_url}/cmd",
                        params={"c": cmd_to_send},
                        headers={"Connection": "close"},
                        timeout=0.4
                    )
                    if resp.status_code == 200:
                        print(f"[S3 CMD ACK]: {resp.text.strip()}")
                except Exception:
                    pass

            if dist_to_send is not None:
                dist_val, pos_val = dist_to_send
                try:
                    resp = self.session.get(
                        f"{self.base_url}/dist",
                        params={"cm": dist_val, "pos": pos_val},
                        headers={"Connection": "close"},
                        timeout=0.4
                    )
                    if resp.status_code == 200:
                        print(f"[S3 DIST ACK]: {resp.text.strip()}")
                except Exception:
                    pass

            now = time.time()
            if now - self.last_poll >= 0.4:
                self.last_poll = now
                try:
                    resp = self.session.get(
                        f"{self.base_url}/status",
                        headers={"Connection": "close"},
                        timeout=0.4
                    )
                    if resp.status_code == 200:
                        for line in resp.text.splitlines():
                            if line.startswith("TARGET_COLOR:"):
                                val = line.split(":", 1)[1].strip().upper()
                                with self.lock:
                                    self.target_color = val
                                break
                except Exception:
                    pass

            if cmd_to_send is None and dist_to_send is None:
                time.sleep(0.02)

    def stop(self):
        self.running = False


def estimate_distance_cm(area):
    if area <= 0:
        return -1.0
    # Area barhne par distance kam hota hai (inverse square-root scaling)
    return KNOWN_DIST_CM * np.sqrt(KNOWN_AREA_AT_20CM / float(area))


# ==========================================
# Main Program
# ==========================================
rover = RoverController(ROVER_BASE_URL)

try:
    test_resp = requests.get(f"{ROVER_BASE_URL}/status", headers={"Connection": "close"}, timeout=2.0)
    if test_resp.status_code == 200:
        print(f"[SUCCESS] Connected to Rover Dashboard at {ROVER_BASE_URL}")
except Exception as e:
    print(f"[WARN] Rover Dashboard ({ROVER_BASE_URL}) not responding yet ({e})")

cam = CameraStream(CAM_HOST, CAM_PORT)

FRAME_WIDTH = 320
FRAME_HEIGHT = 240
CENTER_X = FRAME_WIDTH // 2
TOLERANCE = 35
TARGET_AREA = 12000
KERNEL = np.ones((5, 5), np.uint8)

last_cmd = ""
last_send_time = 0.0
last_dist_send_time = 0.0
HEARTBEAT_INTERVAL = 1.5
MIN_CMD_INTERVAL = 0.25
DIST_SEND_INTERVAL = 0.35
sorting_until = 0.0
SORTING_DURATION = 3.5

print("[INFO] Smooth Multi-Color Tracker Running! Press ESC to quit.")

while True:
    frame = cam.read_frame()
    if frame is None:
        if cv2.waitKey(1) & 0xFF == 27:
            break
        time.sleep(0.005)
        continue

    if frame.shape[1] != FRAME_WIDTH or frame.shape[0] != FRAME_HEIGHT:
        frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    mask_r1 = cv2.inRange(hsv, LOWER_RED_1, UPPER_RED_1)
    mask_r2 = cv2.inRange(hsv, LOWER_RED_2, UPPER_RED_2)
    mask_red = cv2.morphologyEx(cv2.bitwise_or(mask_r1, mask_r2), cv2.MORPH_OPEN, KERNEL)

    mask_green = cv2.morphologyEx(cv2.inRange(hsv, LOWER_GREEN, UPPER_GREEN), cv2.MORPH_OPEN, KERNEL)
    mask_blue = cv2.morphologyEx(cv2.inRange(hsv, LOWER_BLUE, UPPER_BLUE), cv2.MORPH_OPEN, KERNEL)

    active_target = rover.get_target_color()
    best_target = None
    max_area = 0.0

    target_masks = []
    if active_target == "R":
        target_masks = [("R", mask_red)]
    elif active_target == "G":
        target_masks = [("G", mask_green)]
    elif active_target == "B":
        target_masks = [("B", mask_blue)]

    for color_key, mask in target_masks:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest = max(contours, key=cv2.contourArea)
            area = float(cv2.contourArea(largest))
            if area > 800.0 and area > max_area:
                max_area = area
                best_target = (color_key, largest, area)

    now = time.time()
    current_cmd = "STOP"
    est_dist_cm = -1.0
    obj_pos = "CENTER"

    if best_target:
        color_key, contour, area = best_target
        bgr_color, color_name = COLOR_MAP[color_key]
        est_dist_cm = estimate_distance_cm(area)

        M = cv2.moments(contour)
        if M["m00"] != 0:
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])

            if cx < CENTER_X - TOLERANCE:
                obj_pos = "LEFT"
            elif cx > CENTER_X + TOLERANCE:
                obj_pos = "RIGHT"
            else:
                obj_pos = "CENTER"

            x, y, w, h = cv2.boundingRect(contour)
            cv2.rectangle(frame, (x, y), (x + w, y + h), bgr_color, 2)
            cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
            cv2.putText(
                frame,
                f"{color_name}: {int(area)} ({est_dist_cm:.1f}cm) {obj_pos}",
                (x, max(15, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                bgr_color,
                2
            )

            if area >= TARGET_AREA:
                current_cmd = f"PICK_{color_key}"
            elif cx < CENTER_X - TOLERANCE:
                current_cmd = "LEFT"
            elif cx > CENTER_X + TOLERANCE:
                current_cmd = "RIGHT"
            else:
                current_cmd = "FWD"

    # Distance aur object position ESP32-S3 tak bhejein taake arm usi side ghoome
    if est_dist_cm > 0 and (now - last_dist_send_time >= DIST_SEND_INTERVAL):
        rover.send_dist(est_dist_cm, obj_pos)
        last_dist_send_time = now

    # Dispatch Command Smoothly (Sirf range mein aane par STOP bheje, khud move na kare)
    if now < sorting_until:
        status_text = "SORTING IN PROGRESS..."
    else:
        status_text = f"TARGET: {active_target} | CMD: {current_cmd}"
        cmd_changed = (current_cmd != last_cmd) and (now - last_send_time > MIN_CMD_INTERVAL)

        if cmd_changed and current_cmd.startswith("PICK_"):
            rover.send_cmd("STOP")
            print(f"\n>>> [TARGET LOCKED] In Range -> Sent STOP & Executing {current_cmd} Routine <<<\n")
            sorting_until = now + SORTING_DURATION
            last_cmd = current_cmd
            last_send_time = now
        elif not current_cmd.startswith("PICK_"):
            last_cmd = current_cmd

    cv2.line(frame, (CENTER_X - TOLERANCE, 0), (CENTER_X - TOLERANCE, FRAME_HEIGHT), (255, 255, 0), 1)
    cv2.line(frame, (CENTER_X + TOLERANCE, 0), (CENTER_X + TOLERANCE, FRAME_HEIGHT), (255, 255, 0), 1)
    cv2.putText(frame, status_text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)

    if active_target == "R":
        combined_mask = mask_red
    elif active_target == "G":
        combined_mask = mask_green
    elif active_target == "B":
        combined_mask = mask_blue
    else:
        combined_mask = np.zeros((FRAME_HEIGHT, FRAME_WIDTH), dtype=np.uint8)

    cv2.imshow("Multi-Color Autonomous Tracker", frame)
    cv2.imshow("Active Color Masks", combined_mask)

    if cv2.waitKey(1) & 0xFF == 27:
        break

rover.send_cmd("STOP")
time.sleep(0.2)
cam.stop()
rover.stop()
cv2.destroyAllWindows()
print("[INFO] Clean exit.")
