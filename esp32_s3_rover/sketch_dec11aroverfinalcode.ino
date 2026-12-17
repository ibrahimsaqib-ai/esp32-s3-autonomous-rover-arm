#include <WiFi.h>
#include <WebServer.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ESP32Servo.h>

// ================= Wi-Fi Settings =================
const char* WIFI_SSID     = "******";
const char* WIFI_PASSWORD = "******";

// Fallback AP (agar STA Wi-Fi connect na ho)
const char* AP_SSID = "EEZYbotARM-Ctrl";
const char* AP_PASS = "12345678";

// ================= Firebase Realtime Database Settings =================
const bool ENABLE_FIREBASE = true; // Core 0 par real-time sync (DRIVE aur ARM_BUSY dono update honge)
const char* FIREBASE_DB_URL = "add your firebase url";
const char* FIREBASE_PATH   = "/rover/dashboard.json";
const unsigned long FIREBASE_SYNC_INTERVAL_MS = 2500;

WebServer server(80);

// ================= Hardware Pins =================
Servo shoulderL;
Servo shoulderR;
Servo gripperServo;

const int PIN_SHOULDER_L = 17;
const int PIN_SHOULDER_R = 18;
const int PIN_GRIPPER    = 20;

// Arm Stepper Base Pins (28BYJ-48 / IN1-IN4)
const int STEPPER_IN1 = 4;
const int STEPPER_IN2 = 5;
const int STEPPER_IN3 = 6;
const int STEPPER_IN4 = 7;

// Car / Drive Motor Driver Pins
const int DRIVE_IN1 = 8;
const int DRIVE_IN2 = 9;
const int DRIVE_IN3 = 10;
const int DRIVE_IN4 = 11;

// Car PWM Enable Pins (ENA & ENB jumpers hata kar in free GPIOs par lagayein)
const int PIN_ENA = 12;
const int PIN_ENB = 13;

// ================= Feature & Car Speed Settings =================
const bool ENABLE_DRIVE    = true;
const bool ENABLE_PWM      = true;
const bool ENABLE_STEPPER  = true;
const bool ENABLE_GRIPPER  = false;

const int PWM_FREQ = 1000;
const int PWM_RES  = 8;
int driveSpeed = 200; // Forward/Backward ke liye
int turnSpeed  = 255; // Left/Right zameen par ghoomane ke liye full torque

// ================= Arm Stepper Settings =================
const int STEPPER_STEP_DELAY_US = 1800;
const long ARM_BASE_SWING_STEPS = 256;
long stepperPosSteps            = 0;

// 8-step half-step sequence for 28BYJ-48
const uint8_t STEP_SEQ[8][4] = {
  {1, 0, 0, 0},
  {1, 1, 0, 0},
  {0, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 0},
  {0, 0, 1, 1},
  {0, 0, 0, 1},
  {1, 0, 0, 1}
};
int stepPhase = 0;

// ================= Arm Angles & Distance Thresholds =================
const int UP_L_ANGLE   = 90;
const int UP_R_ANGLE   = 90;
const int DOWN_L_ANGLE = 65;
const int DOWN_R_ANGLE = 110;

const float PICK_MIN_DISTANCE_CM = 5.0;
const float PICK_MAX_DISTANCE_CM = 20.0;

const int SHOULDER_STEP_DELAY_MS      = 18;
const int PICK_HOLD_MS                = 1200;
const unsigned long TRIGGER_COOLDOWN_MS = 4000;

// ================= State Variables =================
int currentL = UP_L_ANGLE;
int currentR = UP_R_ANGLE;

float latestDistanceCm = -1.0;
String latestObjPos = "CENTER";
bool wasInRange = false;
unsigned long lastTriggerTime = 0;
volatile bool isArmBusy = false;
String lastDriveState = "STOP";
String lastAck = "BOOT";
String ipAddressStr = "";
String activeTargetColor = "NONE";

unsigned long lastFirebaseSync = 0;
volatile bool firebaseDirty = true;

// ================= Ultra-Smooth & Lag-Free Dashboard HTML =================
const char INDEX_HTML[] PROGMEM =
  "<!DOCTYPE html>"
  "<html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1.0,maximum-scale=1.0,user-scalable=no'>"
  "<title>ROVER // TACTICAL DECK</title>"
  "<style>"
  ":root{--bg:#090d16;--panel:#111827;--panel2:#0b101b;--border:#1f2937;--accent:#38bdf8;--accent2:#22c55e;--danger:#ef4444;--text:#f8fafc;--muted:#94a3b8;}"
  "*{box-sizing:border-box;}"
  "body{margin:0;padding:16px;font-family:'Segoe UI',system-ui,Arial,sans-serif;background:radial-gradient(circle at top,#132038 0%,var(--bg) 60%);color:var(--text);min-height:100vh;}"
  ".deck{max-width:540px;margin:auto;background:rgba(17,24,39,0.94);border:1px solid var(--border);border-radius:18px;padding:20px;box-shadow:0 20px 50px rgba(0,0,0,0.55);}"
  ".topbar{display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid var(--border);padding-bottom:12px;margin-bottom:16px;}"
  ".brand{font-size:16px;font-weight:800;letter-spacing:1.2px;color:var(--accent);}"
  ".pill{font-size:11px;font-weight:700;padding:5px 10px;border-radius:999px;background:#0f293a;color:var(--accent);border:1px solid rgba(56,189,248,0.3);}"
  ".pill.moving{background:#0b2e1d;color:var(--accent2);border-color:rgba(34,197,94,0.35);}"
  ".color-bar{display:grid;grid-template-columns:repeat(4,1fr);gap:8px;margin-bottom:14px;}"
  ".c-btn{height:44px;border-radius:10px;border:1px solid var(--border);font-size:12px;font-weight:800;cursor:pointer;color:#fff;opacity:0.7;transition:opacity 0.1s;}"
  ".c-btn.selected{opacity:1;border:2px solid #fff;}"
  ".c-r{background:#dc2626;}.c-g{background:#16a34a;}.c-b{background:#2563eb;}.c-n{background:#334155;}"
  ".pad{display:grid;grid-template-columns:repeat(3,1fr);gap:12px;margin:18px 0;}"
  ".drive-btn{height:68px;border:1px solid rgba(56,189,248,0.22);border-radius:14px;background:linear-gradient(180deg,#18263b,#0f172a);color:var(--text);font-size:14px;font-weight:800;letter-spacing:0.8px;cursor:pointer;touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none;}"
  ".drive-btn.active{background:linear-gradient(180deg,#0284c7,#0369a1);border-color:#7dd3fc;transform:scale(0.98);}"
  ".stop-btn{height:68px;border:1px solid rgba(239,68,68,0.45);border-radius:14px;background:linear-gradient(180deg,#dc2626,#991b1b);color:#fff;font-size:14px;font-weight:900;letter-spacing:1px;cursor:pointer;touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none;}"
  ".stop-btn:active{transform:scale(0.96);}"
  ".dist-box{background:var(--panel2);border:1px solid var(--border);border-radius:12px;padding:12px;display:flex;gap:10px;align-items:center;}"
  ".dist-box input{flex:1;background:#070b12;border:1px solid #263244;border-radius:10px;padding:11px 12px;color:var(--text);font-size:14px;outline:none;}"
  ".dist-box input:focus{border-color:var(--accent);}"
  ".dist-btn{padding:11px 16px;border-radius:10px;border:none;background:var(--accent);color:#06101a;font-weight:800;font-size:13px;cursor:pointer;}"
  ".telemetry{margin-top:16px;background:var(--panel2);border:1px solid var(--border);border-radius:12px;padding:14px;font-family:'Consolas','Courier New',monospace;font-size:12.5px;line-height:1.65;color:#cbd5e1;white-space:pre-line;min-height:145px;}"
  ".hint{margin-top:10px;font-size:11.5px;color:var(--muted);text-align:center;}"
  "</style></head><body>"
  "<div class='deck'>"
  "<div class='topbar'><div class='brand'>ROVER DRIVE DECK</div><div id='statePill' class='pill'>STATE: STOP</div></div>"
  "<div class='color-bar'>"
  "<button class='c-btn c-r' id='btnR' onclick=\"setTarget('R')\">RED</button>"
  "<button class='c-btn c-g' id='btnG' onclick=\"setTarget('G')\">GREEN</button>"
  "<button class='c-btn c-b' id='btnB' onclick=\"setTarget('B')\">BLUE</button>"
  "<button class='c-btn c-n selected' id='btnNONE' onclick=\"setTarget('NONE')\">NONE</button>"
  "</div>"
  "<div class='pad'>"
  "<div></div><button class='drive-btn' data-cmd='FORWARD'>&#9650; FWD</button><div></div>"
  "<button class='drive-btn' data-cmd='LEFT'>&#9664; LEFT</button>"
  "<button class='stop-btn' id='btnStop'>STOP</button>"
  "<button class='drive-btn' data-cmd='RIGHT'>RIGHT &#9654;</button>"
  "<div></div><button class='drive-btn' data-cmd='BACKWARD'>&#9660; REV</button><div></div>"
  "</div>"
  "<div class='dist-box'>"
  "<input id='distInput' type='number' step='0.1' placeholder='Distance override (cm), e.g. 14.5'>"
  "<button class='dist-btn' onclick='sendDist()'>SET DIST</button>"
  "</div>"
  "<div class='telemetry' id='statusBox'>Connected — Waiting for telemetry...</div>"
  "<div class='hint'>Hold direction button to move &bull; Release stops immediately</div>"
  "</div>"
  "<script>"
  "let heldCmd=null,activeBtn=null,busyStatus=false;"
  "const pill=document.getElementById('statePill');"
  "const sBox=document.getElementById('statusBox');"
  "function setTargetUi(t){['R','G','B','NONE'].forEach(k=>{const b=document.getElementById('btn'+k);if(b){if(k===t)b.classList.add('selected');else b.classList.remove('selected');}});}"
  "function setUiState(cmd){"
  "  if(cmd==='STOP'||!cmd){pill.textContent='STATE: STOP';pill.classList.remove('moving');}"
  "  else{pill.textContent='STATE: '+cmd;pill.classList.add('moving');}"
  "}"
  "function sendCmdFast(cmd){"
  "  fetch('/cmd?c='+encodeURIComponent(cmd),{cache:'no-store',keepalive:true}).catch(()=>{});"
  "}"
  "function setTarget(c){"
  "  setTargetUi(c);"
  "  fetch('/target?color='+encodeURIComponent(c),{cache:'no-store'}).then(()=>setTimeout(refreshStatus,120)).catch(()=>{});"
  "}"
  "function pressMove(btn,cmd){"
  "  if(heldCmd===cmd)return;"
  "  if(activeBtn&&activeBtn!==btn)activeBtn.classList.remove('active');"
  "  activeBtn=btn;heldCmd=cmd;btn.classList.add('active');"
  "  setUiState(cmd);"
  "  sendCmdFast(cmd);"
  "}"
  "function releaseMove(){"
  "  if(activeBtn){activeBtn.classList.remove('active');activeBtn=null;}"
  "  if(heldCmd===null)return;"
  "  heldCmd=null;"
  "  setUiState('STOP');"
  "  sendCmdFast('STOP');"
  "  setTimeout(refreshStatus,180);"
  "}"
  "document.querySelectorAll('.drive-btn').forEach(btn=>{"
  "  const cmd=btn.dataset.cmd;"
  "  btn.addEventListener('pointerdown',e=>{e.preventDefault();try{btn.setPointerCapture(e.pointerId);}catch(_){}pressMove(btn,cmd);},{passive:false});"
  "  btn.addEventListener('pointerup',e=>{e.preventDefault();releaseMove();},{passive:false});"
  "  btn.addEventListener('pointercancel',e=>{e.preventDefault();releaseMove();},{passive:false});"
  "  btn.addEventListener('lostpointercapture',()=>releaseMove());"
  "});"
  "document.getElementById('btnStop').addEventListener('pointerdown',e=>{e.preventDefault();releaseMove();sendCmdFast('STOP');setUiState('STOP');},{passive:false});"
  "window.addEventListener('pointerup',()=>releaseMove());"
  "window.addEventListener('blur',()=>releaseMove());"
  "document.addEventListener('visibilitychange',()=>{if(document.hidden)releaseMove();});"
  "function sendDist(){"
  "  const v=document.getElementById('distInput').value;if(v==='')return;"
  "  fetch('/dist?cm='+encodeURIComponent(v),{cache:'no-store'}).then(()=>setTimeout(refreshStatus,120)).catch(()=>{});"
  "}"
  "function refreshStatus(){"
  "  if(heldCmd!==null||busyStatus)return;" // Driving ke waqt status poll pause rahega (0ms delay!)
  "  busyStatus=true;"
  "  fetch('/status',{cache:'no-store'})"
  "    .then(r=>r.ok?r.text():'')"
  "    .then(txt=>{if(txt){sBox.textContent=txt;const m=txt.match(/TARGET_COLOR:\\s*([A-Z]+)/);if(m)setTargetUi(m[1]);}})"
  "    .catch(()=>{})"
  "    .finally(()=>{busyStatus=false;});"
  "}"
  "setInterval(refreshStatus,1500);refreshStatus();"
  "</script></body></html>";

// ================= Helpers =================
String escapeJson(const String& in) {
  String out = in;
  out.replace("\\", "\\\\");
  out.replace("\"", "\\\"");
  out.replace("\n", "\\n");
  out.replace("\r", "");
  return out;
}

String buildStatusText() {
  String s = "IP: " + ipAddressStr + "\n";
  s += "TARGET_COLOR: " + activeTargetColor + "\n";
  s += "DRIVE: " + lastDriveState + "\n";
  s += "SPEED: " + String(ENABLE_PWM ? driveSpeed : 255) + "\n";
  s += "LAST_ACK: " + lastAck + "\n";
  s += "LATEST_DIST_CM: " + String(latestDistanceCm, 1) + "\n";
  s += "RANGE_WINDOW_CM: " + String(PICK_MIN_DISTANCE_CM, 1) + " - " + String(PICK_MAX_DISTANCE_CM, 1) + "\n";
  s += "ARM_BUSY: " + String(isArmBusy ? "YES" : "NO") + "\n";
  s += "GRIPPER: " + String(ENABLE_GRIPPER ? "ON" : "OFF");
  return s;
}

void markFirebaseDirty() {
  firebaseDirty = true;
}

void syncDashboardToFirebase() {
  if (!ENABLE_FIREBASE) return;
  if (WiFi.status() != WL_CONNECTED) return;

  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient https;
  String url = String(FIREBASE_DB_URL) + FIREBASE_PATH;

  if (!https.begin(client, url)) {
    return;
  }

  https.addHeader("Content-Type", "application/json");
  https.setTimeout(600);

  String rangeWindow = String(PICK_MIN_DISTANCE_CM, 1) + " - " + String(PICK_MAX_DISTANCE_CM, 1);

  String json = "{";
  json += "\"IP\":\"" + escapeJson(ipAddressStr) + "\",";
  json += "\"TARGET_COLOR\":\"" + escapeJson(activeTargetColor) + "\",";
  json += "\"DRIVE\":\"" + escapeJson(lastDriveState) + "\",";
  json += "\"SPEED\":" + String(ENABLE_PWM ? driveSpeed : 255) + ",";
  json += "\"LAST_ACK\":\"" + escapeJson(lastAck) + "\",";
  json += "\"LATEST_DIST_CM\":" + String(latestDistanceCm, 1) + ",";
  json += "\"RANGE_WINDOW_CM\":\"" + escapeJson(rangeWindow) + "\",";
  json += "\"ARM_BUSY\":\"" + String(isArmBusy ? "YES" : "NO") + "\",";
  json += "\"GRIPPER\":\"" + String(ENABLE_GRIPPER ? "ON" : "OFF") + "\",";
  json += "\"STEPPER_POS\":" + String(stepperPosSteps) + ",";
  json += "\"STATUS_TEXT\":\"" + escapeJson(buildStatusText()) + "\",";
  json += "\"UPTIME_MS\":" + String(millis());
  json += "}";

  int code = https.PUT(json);
  if (code == 200) {
    firebaseDirty = false;
    lastFirebaseSync = millis();
  }

  https.end();
}

// ================= Background Firebase Task (Core 0) =================
void firebaseTask(void* parameter) {
  for (;;) {
    if (ENABLE_FIREBASE && WiFi.status() == WL_CONNECTED &&
        (firebaseDirty || (millis() - lastFirebaseSync >= FIREBASE_SYNC_INTERVAL_MS))) {
      syncDashboardToFirebase();
    }
    vTaskDelay(pdMS_TO_TICKS(150));
  }
}

// ================= Arm Stepper Functions =================
void setStepperCoils(uint8_t c1, uint8_t c2, uint8_t c3, uint8_t c4) {
  digitalWrite(STEPPER_IN1, c1);
  digitalWrite(STEPPER_IN2, c2);
  digitalWrite(STEPPER_IN3, c3);
  digitalWrite(STEPPER_IN4, c4);
}

void releaseStepperCoils() {
  setStepperCoils(0, 0, 0, 0);
}

void moveStepperSteps(long steps) {
  if (!ENABLE_STEPPER || steps == 0) return;

  int dir = (steps > 0) ? 1 : -1;
  long total = abs(steps);

  for (long i = 0; i < total; i++) {
    stepPhase = (stepPhase + dir + 8) % 8;
    setStepperCoils(
      STEP_SEQ[stepPhase][0],
      STEP_SEQ[stepPhase][1],
      STEP_SEQ[stepPhase][2],
      STEP_SEQ[stepPhase][3]
    );
    stepperPosSteps += dir;
    delayMicroseconds(STEPPER_STEP_DELAY_US);
    if ((i & 15) == 0) {
      server.handleClient();
      yield();
    }
  }

  releaseStepperCoils();
}

// ================= Drive Functions =================
void applyDrivePwm(int duty) {
  if (!ENABLE_DRIVE || !ENABLE_PWM) return;
  duty = constrain(duty, 0, 255);
  ledcWrite(PIN_ENA, duty);
  ledcWrite(PIN_ENB, duty);
}

void setDriveOutputs(int in1, int in2, int in3, int in4, int duty) {
  if (!ENABLE_DRIVE) return;
  digitalWrite(DRIVE_IN1, in1);
  digitalWrite(DRIVE_IN2, in2);
  digitalWrite(DRIVE_IN3, in3);
  digitalWrite(DRIVE_IN4, in4);
  applyDrivePwm(duty);
}

void carStop() {
  if (ENABLE_PWM) {
    ledcWrite(PIN_ENA, 0);
    ledcWrite(PIN_ENB, 0);
  }
  digitalWrite(DRIVE_IN1, LOW);
  digitalWrite(DRIVE_IN2, LOW);
  digitalWrite(DRIVE_IN3, LOW);
  digitalWrite(DRIVE_IN4, LOW);
  lastDriveState = "STOP";
  lastAck = "ACK:STOP";
  markFirebaseDirty();
}

// Calibrated to actual rover wiring:
void carForward() {
  setDriveOutputs(LOW, HIGH, HIGH, LOW, driveSpeed);
  lastDriveState = "FORWARD";
  lastAck = "ACK:FORWARD";
  markFirebaseDirty();
}

void carBackward() {
  setDriveOutputs(HIGH, LOW, LOW, HIGH, driveSpeed);
  lastDriveState = "BACKWARD";
  lastAck = "ACK:BACKWARD";
  markFirebaseDirty();
}

void carLeft() {
  setDriveOutputs(HIGH, LOW, HIGH, LOW, turnSpeed);
  lastDriveState = "LEFT";
  lastAck = "ACK:LEFT";
  markFirebaseDirty();
}

void carRight() {
  setDriveOutputs(LOW, HIGH, LOW, HIGH, turnSpeed);
  lastDriveState = "RIGHT";
  lastAck = "ACK:RIGHT";
  markFirebaseDirty();
}

// ================= Autonomous Arm Functions =================
void moveShouldersSmooth(int targetL, int targetR, int stepDelay = SHOULDER_STEP_DELAY_MS) {
  while (currentL != targetL || currentR != targetR) {
    if (currentL < targetL) currentL++;
    else if (currentL > targetL) currentL--;

    if (currentR < targetR) currentR++;
    else if (currentR > targetR) currentR--;

    shoulderL.write(currentL);
    shoulderR.write(currentR);
    server.handleClient();
    delay(stepDelay);
  }
}

void triggerAutonomousArm(float distCm) {
  isArmBusy = true;
  lastTriggerTime = millis();
  lastAck = "AUTO_ARM_TRIGGERED";
  markFirebaseDirty();

  Serial.print("AUTO_ARM: Object at ");
  Serial.print(distCm);
  Serial.print(" cm (");
  Serial.print(latestObjPos);
  Serial.println(") -> Stepper Base & Shoulders");

  // 1) Stepper base swing according to actual object position in camera
  long swingSteps = 0;
  if (latestObjPos == "LEFT") {
    swingSteps = ARM_BASE_SWING_STEPS;       // Left side (+256)
  } else if (latestObjPos == "RIGHT") {
    swingSteps = -ARM_BASE_SWING_STEPS;      // Right side (-256)
  } else {
    swingSteps = 0;                          // Center (seedha)
  }
  moveStepperSteps(swingSteps);

  // 2) Shoulders down
  moveShouldersSmooth(DOWN_L_ANGLE, DOWN_R_ANGLE, SHOULDER_STEP_DELAY_MS);

  unsigned long holdStart = millis();
  while (millis() - holdStart < PICK_HOLD_MS) {
    server.handleClient();
    delay(10);
  }

  // 3) Shoulders up to 90 deg
  Serial.println("AUTO_ARM: Returning to 90 deg Up");
  moveShouldersSmooth(UP_L_ANGLE, UP_R_ANGLE, SHOULDER_STEP_DELAY_MS);

  // 4) Stepper base return to home/zero
  moveStepperSteps(-stepperPosSteps);

  while (Serial.available() > 0) {
    Serial.read();
  }

  activeTargetColor = "NONE";
  latestDistanceCm = -1.0;
  latestObjPos = "CENTER";
  isArmBusy = false;
  lastAck = "AUTO_ARM_DONE";
  markFirebaseDirty();
  Serial.println("AUTO_ARM: Done (at 90 deg)");
}

// ================= Command & Distance Parsing =================
void handleCommandString(String cmd) {
  cmd.trim();
  cmd.toUpperCase();
  if (cmd.length() == 0) return;

  if (cmd == "STOP" || cmd == "S") {
    carStop();
  } else if (cmd == "FORWARD" || cmd == "FWD" || cmd == "F") {
    carForward();
  } else if (cmd == "BACKWARD" || cmd == "BACK" || cmd == "REV" || cmd == "B") {
    carBackward();
  } else if (cmd == "LEFT" || cmd == "L") {
    carLeft();
  } else if (cmd == "RIGHT" || cmd == "R") {
    carRight();
  } else if (cmd.startsWith("SPEED:")) {
    driveSpeed = constrain(cmd.substring(6).toInt(), 0, 255);
    if (lastDriveState == "FORWARD") carForward();
    else if (lastDriveState == "BACKWARD") carBackward();
    else if (lastDriveState == "LEFT") carLeft();
    else if (lastDriveState == "RIGHT") carRight();
    lastAck = "SPEED:" + String(driveSpeed);
    markFirebaseDirty();
  } else if (cmd.startsWith("DIST:")) {
    latestDistanceCm = cmd.substring(5).toFloat();
    lastAck = "RX_DIST:" + String(latestDistanceCm, 1);
    markFirebaseDirty();
    Serial.println(lastAck);
  } else if (cmd.startsWith("D:")) {
    latestDistanceCm = cmd.substring(2).toFloat();
    lastAck = "RX_DIST:" + String(latestDistanceCm, 1);
    markFirebaseDirty();
    Serial.println(lastAck);
  } else if (cmd == "NONE" || cmd == "LOST" || cmd == "NO_TARGET") {
    latestDistanceCm = -1.0;
    lastAck = "RX_DIST:-1.0";
    markFirebaseDirty();
    Serial.println(lastAck);
  } else {
    char firstChar = cmd.charAt(0);
    if (isDigit(firstChar) || firstChar == '-') {
      latestDistanceCm = cmd.toFloat();
      lastAck = "RX_DIST:" + String(latestDistanceCm, 1);
      markFirebaseDirty();
      Serial.println(lastAck);
    } else {
      lastAck = "UNKNOWN:" + cmd;
      markFirebaseDirty();
      Serial.println(lastAck);
    }
  }
}

// ================= HTTP Routes =================
void setupWebServer() {
  server.on("/", []() {
    server.sendHeader("Connection", "close");
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/target", []() {
    server.sendHeader("Connection", "close");
    if (server.hasArg("color")) {
      String c = server.arg("color");
      c.trim();
      c.toUpperCase();
      if (c == "RED") c = "R";
      else if (c == "GREEN") c = "G";
      else if (c == "BLUE") c = "B";
      if (c == "R" || c == "G" || c == "B" || c == "NONE") {
        activeTargetColor = c;
        latestDistanceCm = -1.0;
        if (c == "NONE") carStop();
        lastAck = "TARGET:" + activeTargetColor;
        markFirebaseDirty();
        server.send(200, "text/plain", lastAck);
      } else {
        server.send(400, "text/plain", "Invalid color");
      }
    } else {
      server.send(400, "text/plain", "Missing 'color' param");
    }
  });

  server.on("/cmd", []() {
    server.sendHeader("Connection", "close");
    if (server.hasArg("c")) {
      String c = server.arg("c");
      c.trim();
      c.toUpperCase();
      if (c == "STOP" || c == "S") {
        carStop();
        server.send(200, "text/plain", "ACK:STOP");
        return;
      }
      handleCommandString(c);
      server.send(200, "text/plain", lastAck);
    } else {
      server.send(400, "text/plain", "Missing 'c' param");
    }
  });

  server.on("/dist", []() {
    server.sendHeader("Connection", "close");
    if (server.hasArg("cm")) {
      latestDistanceCm = server.arg("cm").toFloat();
      if (server.hasArg("pos")) {
        latestObjPos = server.arg("pos");
        latestObjPos.trim();
        latestObjPos.toUpperCase();
      }
      lastAck = "RX_DIST:" + String(latestDistanceCm, 1) + "_" + latestObjPos;
      markFirebaseDirty();
      Serial.println(lastAck);
      server.send(200, "text/plain", lastAck);
    } else {
      server.send(400, "text/plain", "Missing 'cm' param");
    }
  });

  server.on("/status", []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", buildStatusText());
  });

  server.begin();
}

void setupWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // Wi-Fi power saving off = instant response!
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 12000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    ipAddressStr = WiFi.localIP().toString();
    Serial.print("Wi-Fi connected! Open Dashboard: http://");
    Serial.println(ipAddressStr);
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    ipAddressStr = WiFi.softAPIP().toString();
    Serial.print("Fallback AP started (");
    Serial.print(AP_SSID);
    Serial.print("). Open Dashboard: http://");
    Serial.println(ipAddressStr);
  }
}

void setupServos() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  shoulderL.setPeriodHertz(50);
  shoulderR.setPeriodHertz(50);

  shoulderL.attach(PIN_SHOULDER_L, 500, 2400);
  shoulderL.write(UP_L_ANGLE);
  delay(150);

  shoulderR.attach(PIN_SHOULDER_R, 500, 2400);
  shoulderR.write(UP_R_ANGLE);
  delay(150);

  if (ENABLE_GRIPPER) {
    gripperServo.setPeriodHertz(50);
    gripperServo.attach(PIN_GRIPPER, 500, 2400);
  }

  currentL = UP_L_ANGLE;
  currentR = UP_R_ANGLE;
}

void setupStepper() {
  if (!ENABLE_STEPPER) return;
  pinMode(STEPPER_IN1, OUTPUT);
  pinMode(STEPPER_IN2, OUTPUT);
  pinMode(STEPPER_IN3, OUTPUT);
  pinMode(STEPPER_IN4, OUTPUT);
  releaseStepperCoils();
}

void setupDrive() {
  pinMode(DRIVE_IN1, OUTPUT);
  pinMode(DRIVE_IN2, OUTPUT);
  pinMode(DRIVE_IN3, OUTPUT);
  pinMode(DRIVE_IN4, OUTPUT);
  digitalWrite(DRIVE_IN1, LOW);
  digitalWrite(DRIVE_IN2, LOW);
  digitalWrite(DRIVE_IN3, LOW);
  digitalWrite(DRIVE_IN4, LOW);

  pinMode(PIN_ENA, OUTPUT);
  pinMode(PIN_ENB, OUTPUT);
  digitalWrite(PIN_ENA, LOW);
  digitalWrite(PIN_ENB, LOW);

  if (ENABLE_DRIVE && ENABLE_PWM) {
    ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES);
    ledcAttach(PIN_ENB, PWM_FREQ, PWM_RES);
  }

  setDriveOutputs(0, 0, 0, 0, 0);
  lastDriveState = "STOP";
}

void setup() {
  Serial.begin(115200);
  delay(200);

  setupDrive();
  setupStepper();
  setupServos();
  setupWiFi();
  setupWebServer();

  // Firebase sync ko Core 0 par alag background task mein start karein
  if (ENABLE_FIREBASE) {
    xTaskCreatePinnedToCore(
      firebaseTask,   // Task function
      "FirebaseTask", // Task ka naam
      8192,           // Stack size (HTTPS ke liye 8KB)
      NULL,           // Parameters
      1,              // Priority
      NULL,           // Task handle
      0               // Core 0 par chalayein (Core 1 web server aur motors ke liye free)
    );
  }

  Serial.println("READY: Ultra-Smooth Dashboard + Instant Commands + Real-Time Firebase");
}

void loop() {
  server.handleClient();

  while (Serial.available() > 0) {
    String incoming = Serial.readStringUntil('\n');
    handleCommandString(incoming);
  }

  if (!isArmBusy && activeTargetColor != "NONE") {
    bool inRange = (latestDistanceCm >= PICK_MIN_DISTANCE_CM) &&
                   (latestDistanceCm <= PICK_MAX_DISTANCE_CM);

    unsigned long now = millis();
    bool cooldownOver = (now - lastTriggerTime >= TRIGGER_COOLDOWN_MS);

    if (inRange && (!wasInRange || cooldownOver)) {
      triggerAutonomousArm(latestDistanceCm);
      wasInRange = true;
    } else if (!inRange) {
      wasInRange = false;
    }
  }
}
