# ESP32-S3 Autonomous Rover with Robotic Arm

A **human-in-the-loop** vision-guided rover built with **ESP32-S3**, **ESP32-CAM**, **Python (OpenCV)**, and **Firebase Realtime Database**. The rover is driven manually via a low-latency, browser-based control deck while the camera tracks a selected target color in real time. The moment the object enters the pickup window (**5–20 cm**), the rover automatically stops, aligns its stepper base to the object's position (`LEFT` / `CENTER` / `RIGHT`), and triggers the robotic arm pickup sequence.

---

## ✨ Key Features

- **Manual-First + Autonomous Arm Trigger:** Smooth browser-based manual driving (`FORWARD`, `BACKWARD`, `LEFT`, `RIGHT`, `STOP`) with instant release-to-stop control.
- **Dual-Core ESP32-S3 Architecture (FreeRTOS):**
  - **Core 0:** Dedicated background task for non-blocking **Firebase HTTPS/TLS (`PUT`)** telemetry sync.
  - **Core 1:** Dedicated to the local HTTP web server, motor PWM control, stepper sequencing, and servo actuation.
- **Low-Latency Web Dashboard:** Built-in responsive HTML/CSS/JS interface served directly by the ESP32-S3 with `WiFi.setSleep(false)` and paused status polling during active driving.
- **Fallback Access Point Mode:** Automatically starts a local Wi-Fi AP if the primary Wi-Fi router is unavailable.
- **Real-Time Color Tracking & Distance Estimation:** Python (`OpenCV`) reads the ESP32-CAM MJPEG stream, tracks the target color (`R`, `G`, `B`), estimates distance in cm, and sends commands to the ESP32-S3.

---

## 🛠️ Hardware Components

| Component | Purpose |
| :--- | :--- |
| **ESP32-S3** | Main controller (WebServer, motors, arm, dual-core Firebase sync) |
| **ESP32-CAM (OV2640)** | Live MJPEG video streaming for color tracking |
| **L298N Motor Driver** | Dual DC drive motor direction & PWM speed control |
| **DC Gear Motors + Wheels** | Rover chassis drivetrain |
| **28BYJ-48 Stepper Motor + ULN2003** | Robotic arm rotating base (`±256` half-steps ≈ `±22.5°`) |
| **2× Shoulder Servo Motors** | Arm lifting & lowering (`90°` home, `65°`/`110°` pick position) |
| **1× Gripper Servo** *(Optional)* | Disabled by default (`ENABLE_GRIPPER = false`) |

---

## 🔌 ESP32-S3 Pinout Table

| Module / Function | Pin / Label | ESP32-S3 GPIO | Signal Type |
| :--- | :--- | :---: | :--- |
| **Shoulder Servo (L)** | Signal | `GPIO 17` | 50 Hz PWM |
| **Shoulder Servo (R)** | Signal | `GPIO 18` | 50 Hz PWM |
| **Stepper Base (28BYJ-48)** | `IN1`, `IN2`, `IN3`, `IN4` | `GPIO 4, 5, 6, 7` | Digital GPIO (8-step half-step) |
| **L298N Direction** | `IN1`, `IN2`, `IN3`, `IN4` | `GPIO 8, 9, 10, 11` | Digital GPIO (`HIGH`/`LOW`) |
| **L298N Speed (PWM)** | `ENA`, `ENB` | `GPIO 12, 13` | 1 kHz, 8-bit PWM (`0–255`) |

> **Note:** `GPIO 19` and `GPIO 20` are native USB pins on the ESP32-S3. If enabling the optional gripper servo, move it to a safe free GPIO (e.g., `GPIO 21`, `14`, `15`, or `16`).

---

## 📡 Communication Protocols

| Link | Protocol / Interface | Details |
| :--- | :--- | :--- |
| **ESP32-S3 → L298N** | Digital GPIO + PWM | Direction via `IN1–IN4`; speed via `ENA`/`ENB` |
| **ESP32-S3 → 28BYJ-48** | Digital GPIO | 4-wire 8-step half-step sequence (`STEP_SEQ[8][4]`) |
| **ESP32-S3 → Servos** | PWM (50 Hz) | 500–2400 µs pulse width for angle control |
| **ESP32-CAM → Python** | Wi-Fi / HTTP / MJPEG | Port `81` (`GET /stream`) |
| **Python → ESP32-S3** | Wi-Fi / HTTP GET | Port `80` (`/dist?cm=...&pos=...`, `/cmd?c=STOP`, `/status`) |
| **Browser → ESP32-S3** | Wi-Fi / HTTP GET | Port `80` (`/`, `/cmd`, `/target`, `/status`) |
| **ESP32-S3 → Firebase** | HTTPS (TLS) / PUT / JSON | Port `443` (Core 0 background task) |
| **ESP32-S3 ↔ PC** | UART (USB Serial) | `115200` baud rate for upload & debugging |

---

## 📂 Repository Structure

```text
esp32-s3-autonomous-rover-arm/
├── esp32_s3_rover/
│   └── rover_controller.ino      # Main ESP32-S3 firmware
├── esp32_cam/
│   └── camera_stream.ino         # ESP32-CAM MJPEG server
├── python_tracker/
│   ├── manual_tracker.py         # OpenCV color tracking & distance script
│   └── requirements.txt          # Python dependencies
├── media/
│   └── demo.gif                  # Project demo (optional)
└── README.md
```

---

## ⚙️ Setup & Installation

### 1. ESP32-S3 Firmware (`esp32_s3_rover/rover_controller.ino`)
1. Open the sketch in **Arduino IDE**.
2. Install the **ESP32** board package and the **ESP32Servo** library.
3. Replace the placeholder credentials with your own before flashing:
   ```cpp
   const char* WIFI_SSID       = "YOUR_WIFI_SSID";
   const char* WIFI_PASSWORD   = "YOUR_WIFI_PASSWORD";

   const bool ENABLE_FIREBASE  = true; // Set to false for 100% offline hotspot mode
   const char* FIREBASE_DB_URL = "[https://YOUR-PROJECT-default-rtdb.firebaseio.com](https://YOUR-PROJECT-default-rtdb.firebaseio.com)";
   ```
4. Upload to your **ESP32-S3** and open the Serial Monitor at **`115200` baud** to view the assigned IP address.

### 2. ESP32-CAM Firmware (`esp32_cam/camera_stream.ino`)
1. Open in **Arduino IDE** and select **AI Thinker ESP32-CAM**.
2. Update the Wi-Fi credentials to match the **same 2.4 GHz network** as the ESP32-S3:
   ```cpp
   const char* ssid     = "YOUR_WIFI_SSID";
   const char* password = "YOUR_WIFI_PASSWORD";
   ```
3. Flash the board and note its IP address from the Serial Monitor.

### 3. Python Vision Tracker (`python_tracker/manual_tracker.py`)
1. Install dependencies:
   ```bash
   pip install -r python_tracker/requirements.txt
   ```
   *(Packages: `opencv-python`, `numpy`, `requests`)*
2. Set the ESP32-S3 and ESP32-CAM IP addresses inside `manual_tracker.py`.
3. Run the tracker:
   ```bash
   python python_tracker/manual_tracker.py
   ```

---

## 🔐 Security Note

Never commit real Wi-Fi passwords or private Firebase URLs to a public repository. Always use placeholders before pushing changes to GitHub.

---

## 📜 License

This project is open-source and available under the **MIT License**.
