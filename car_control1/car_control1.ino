/*
  TWO-CAR SMOOTH DRIVE + OBSTACLE AVOIDANCE
  ------------------------------------------
  Flash this SAME sketch to both ESP32 boards.
  Only change CAR_NAME below for the second car (e.g. "CarBot2").

  Wiring (must match exactly, or swap pins in the #define block):
    GPIO27 -> Driver A IN1 + Driver B IN1   (LEFT side direction)
    GPIO26 -> Driver A IN2 + Driver B IN2   (LEFT side direction)
    GPIO14 -> Driver A ENA + Driver B ENA   (LEFT side speed/PWM)
    GPIO25 -> Driver A IN3 + Driver B IN3   (RIGHT side direction)
    GPIO33 -> Driver A IN4 + Driver B IN4   (RIGHT side direction)
    GPIO32 -> Driver A ENB + Driver B ENB   (RIGHT side speed/PWM)
    GPIO4  -> HC-SR04 Trig
    GPIO34 -> HC-SR04 Echo (through 1k/2k divider!)

  Connect to the car's WiFi hotspot, then open http://192.168.4.1 in a browser.
*/

#include <WiFi.h>
#include <WebServer.h>

// ------------- CHANGE THIS PER CAR -------------
const char* CAR_NAME = "CarBot1";      // second car: "CarBot2"
const char* AP_PASSWORD = "drive1234"; // same or different, min 8 chars
// -------------------------------------------------

// Motor control pins
#define LEFT_IN1   27
#define LEFT_IN2   26
#define LEFT_PWM   14
#define RIGHT_IN1  25
#define RIGHT_IN2  33
#define RIGHT_PWM  32

// Ultrasonic pins
#define TRIG_PIN   4
#define ECHO_PIN   34

// PWM setup
#define PWM_FREQ   5000
#define PWM_RES    8      // 0-255
#define PWM_CH_L   0
#define PWM_CH_R   1

// Behavior tuning
#define OBSTACLE_CM        20     // stop/avoid distance
#define MANUAL_TIMEOUT_MS  400    // stop if no command received (safety, avoids runaway on disconnect)
#define MAX_SPEED          255
#define ACCEL_STEP         12     // higher = snappier, lower = smoother ramp
#define ACCEL_INTERVAL_MS  15

WebServer server(80);

bool autoMode = false;
int targetLeft = 0, targetRight = 0;     // -255..255, what we WANT
int currentLeft = 0, currentRight = 0;   // what's ACTUALLY being written (ramped)
unsigned long lastCommandTime = 0;
unsigned long lastAccelTick = 0;

// ---------- Low level motor helpers ----------
void applyLeft(int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(LEFT_IN1, speed >= 0 ? HIGH : LOW);
  digitalWrite(LEFT_IN2, speed >= 0 ? LOW  : HIGH);
  ledcWrite(LEFT_PWM, abs(speed));
}
void applyRight(int speed) {
  speed = constrain(speed, -255, 255);
  digitalWrite(RIGHT_IN1, speed >= 0 ? HIGH : LOW);
  digitalWrite(RIGHT_IN2, speed >= 0 ? LOW  : HIGH);
  ledcWrite(RIGHT_PWM, abs(speed));
}

// Smoothly step current speed toward target speed - this is what makes the drive feel smooth
void rampMotors() {
  if (millis() - lastAccelTick < ACCEL_INTERVAL_MS) return;
  lastAccelTick = millis();

  if (currentLeft < targetLeft)  currentLeft  = min(currentLeft + ACCEL_STEP, targetLeft);
  if (currentLeft > targetLeft)  currentLeft  = max(currentLeft - ACCEL_STEP, targetLeft);
  if (currentRight < targetRight) currentRight = min(currentRight + ACCEL_STEP, targetRight);
  if (currentRight > targetRight) currentRight = max(currentRight - ACCEL_STEP, targetRight);

  applyLeft(currentLeft);
  applyRight(currentRight);
}

void setTarget(int l, int r) {
  targetLeft = l;
  targetRight = r;
  lastCommandTime = millis();
}

// ---------- Ultrasonic ----------
long readDistanceCM() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 25000); // 25ms timeout (~4m range)
  if (duration == 0) return 400; // no echo = treat as clear
  return duration / 58;          // convert to cm
}

// ---------- Autonomous obstacle avoidance ----------
unsigned long autoStateTimer = 0;
int autoState = 0; // 0=forward, 1=stop, 2=reverse, 3=turn

void runAutoMode() {
  long dist = readDistanceCM();
  unsigned long now = millis();

  switch (autoState) {
    case 0: // forward
      setTarget(180, 180);
      if (dist < OBSTACLE_CM) {
        autoState = 1;
        autoStateTimer = now;
      }
      break;
    case 1: // brief stop
      setTarget(0, 0);
      if (now - autoStateTimer > 200) {
        autoState = 2;
        autoStateTimer = now;
      }
      break;
    case 2: // reverse a bit
      setTarget(-160, -160);
      if (now - autoStateTimer > 400) {
        autoState = 3;
        autoStateTimer = now;
      }
      break;
    case 3: // turn (right pivot)
      setTarget(160, -160);
      if (now - autoStateTimer > 450) {
        autoState = 0;
        autoStateTimer = now;
      }
      break;
  }
}

// ---------- Web page ----------
const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Car Control</title>
<style>
body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:16px;user-select:none}
h2{margin:8px 0 16px}
.grid{display:grid;grid-template-columns:80px 80px 80px;grid-gap:10px;justify-content:center;margin:16px auto}
button{font-size:22px;padding:20px 0;border-radius:12px;border:none;background:#2b6cff;color:#fff;touch-action:manipulation}
button:active{background:#1b4dcc}
#stopBtn{background:#d33}
.slider{width:80%;max-width:400px;margin:20px auto;display:block}
#modeBtn{padding:14px 24px;font-size:16px;border-radius:10px;border:none;background:#444;color:#fff;margin-top:20px}
#modeBtn.active{background:#1b9e56}
#dist{font-size:18px;margin-top:10px;color:#9cf}
</style></head><body>
<h2 id="title">Car Control</h2>
<div class="grid">
<div></div><button ontouchstart="go('forward')" ontouchend="go('stop')" onmousedown="go('forward')" onmouseup="go('stop')">^</button><div></div>
<button ontouchstart="go('left')" ontouchend="go('stop')" onmousedown="go('left')" onmouseup="go('stop')">&lt;</button>
<button id="stopBtn" onclick="go('stop')">X</button>
<button ontouchstart="go('right')" ontouchend="go('stop')" onmousedown="go('right')" onmouseup="go('stop')">&gt;</button>
<div></div><button ontouchstart="go('backward')" ontouchend="go('stop')" onmousedown="go('backward')" onmouseup="go('stop')">v</button><div></div>
</div>
<input type="range" class="slider" id="speed" min="80" max="255" value="200" oninput="setSpeed(this.value)">
<div>Speed: <span id="spdVal">200</span></div>
<button id="modeBtn" onclick="toggleMode()">Enable Auto-Avoid</button>
<div id="dist">-- cm</div>
<script>
let speed = 200;
let auto = false;
function setSpeed(v){ speed=v; document.getElementById('spdVal').innerText=v; }
function go(dir){ if(auto) return; fetch('/move?dir='+dir+'&speed='+speed); }
function toggleMode(){
  auto = !auto;
  fetch('/mode?auto='+(auto?1:0));
  const b = document.getElementById('modeBtn');
  b.innerText = auto ? 'Disable Auto-Avoid' : 'Enable Auto-Avoid';
  b.classList.toggle('active', auto);
}
setInterval(()=>{ fetch('/status').then(r=>r.json()).then(d=>{ document.getElementById('dist').innerText = d.dist + ' cm'; }); }, 500);
</script></body></html>
)HTML";

// ---------- HTTP handlers ----------
void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleMove() {
  if (autoMode) { server.send(200, "text/plain", "ignored (auto mode)"); return; }
  String dir = server.arg("dir");
  int spd = server.hasArg("speed") ? server.arg("speed").toInt() : 200;
  spd = constrain(spd, 0, MAX_SPEED);

  if (dir == "forward")       setTarget(spd, spd);
  else if (dir == "backward") setTarget(-spd, -spd);
  else if (dir == "left")     setTarget(-spd, spd);
  else if (dir == "right")    setTarget(spd, -spd);
  else                        setTarget(0, 0);

  server.send(200, "text/plain", "ok");
}

void handleMode() {
  autoMode = server.arg("auto") == "1";
  if (!autoMode) setTarget(0, 0);
  server.send(200, "text/plain", "ok");
}

void handleStatus() {
  long d = readDistanceCM();
  String json = "{\"dist\":" + String(d) + ",\"auto\":" + String(autoMode ? 1 : 0) + "}";
  server.send(200, "application/json", json);
}

void setup() {
  pinMode(LEFT_IN1, OUTPUT); pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);

  ledcAttach(LEFT_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(RIGHT_PWM, PWM_FREQ, PWM_RES); 

  WiFi.softAP(CAR_NAME, AP_PASSWORD);

  server.on("/", handleRoot);
  server.on("/move", handleMove);
  server.on("/mode", handleMode);
  server.on("/status", handleStatus);
  server.begin();
}

void loop() {
  server.handleClient();

  // Safety: if in manual mode and no command for a while, stop (handles dropped WiFi)
  if (!autoMode && millis() - lastCommandTime > MANUAL_TIMEOUT_MS && (targetLeft != 0 || targetRight != 0)) {
    setTarget(0, 0);
  }

  if (autoMode) runAutoMode();

  rampMotors();
}
