
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>

// =====================================================
// 1. HARDWARE CONFIGURATION
// =====================================================

// Set to 1 after installing encoder motors.
// Keep 0 for your current motors without encoders.

#define USE_ENCODERS 0

// Change to HIGH if your IR module detects obstacles HIGH.

#define IR_ACTIVE_LEVEL LOW

// =====================================================
// 2. WIFI SETTINGS
// =====================================================

const char* apSsid = "ESP32_Smart_Car";
const char* apPassword = "12345678";

WebServer server(80);

// =====================================================
// 3. L298N MOTOR DRIVER
// =====================================================

#define IN1 14
#define IN2 27
#define IN3 26
#define IN4 25

#define ENA_PIN 33
#define ENB_PIN 32

const int PWM_FREQ = 20000;
const int PWM_RES = 8;

// =====================================================
// 4. SENSOR PINS
// =====================================================

#define IR_PIN 18

#define TRIG_PIN 4
#define ECHO_PIN 5

#define SERVO_PIN 13

#define LEFT_ENCODER 34
#define RIGHT_ENCODER 35

#define BATTERY_PIN 36

// =====================================================
// 5. SERVO CONFIGURATION
// =====================================================

Servo scanServo;

const int SERVO_LEFT = 150;
const int SERVO_CENTER = 90;
const int SERVO_RIGHT = 30;

// =====================================================
// 6. ENCODER CONFIGURATION
// =====================================================

// EXAMPLE VALUE ONLY.
// Replace with your actual encoder pulses per
// OUTPUT WHEEL REVOLUTION.

const float ENCODER_PPR = 330.0;

// Calibrate using your actual motors.

const float MAX_MOTOR_RPM = 120.0;

volatile long leftPulses = 0;
volatile long rightPulses = 0;

portMUX_TYPE encoderMux =
  portMUX_INITIALIZER_UNLOCKED;

long previousLeftPulses = 0;
long previousRightPulses = 0;

float leftRPM = 0;
float rightRPM = 0;

// =====================================================
// 7. PID CONFIGURATION
// =====================================================

// Initial tuning values. These require calibration.

float Kp = 1.6;
float Ki = 0.8;
float Kd = 0.02;

float leftIntegral = 0;
float rightIntegral = 0;

float leftPreviousError = 0;
float rightPreviousError = 0;

float targetLeftRPM = 0;
float targetRightRPM = 0;

float leftBasePWM = 0;
float rightBasePWM = 0;

unsigned long lastPIDTime = 0;

const unsigned long PID_INTERVAL = 100;

// =====================================================
// 8. SPEED SETTINGS
// =====================================================

uint8_t manualSpeed = 242;
uint8_t autoSpeed = 180;

bool boostEnabled = false;

// =====================================================
// 9. BATTERY MONITORING
// =====================================================

// Battery positive -> 100k resistor -> GPIO36
// GPIO36 -> 33k resistor -> GND

const float R1 = 100000.0;
const float R2 = 33000.0;

const float LOW_BATTERY_VOLTAGE = 6.6;

float batteryVoltage = 0;

unsigned long lastBatteryRead = 0;

// =====================================================
// 10. SENSOR VARIABLES
// =====================================================

bool irObstacle = false;
bool ultrasonicObstacle = false;

float currentDistance = -1;

float leftDistance = -1;
float rightDistance = -1;

const float OBSTACLE_DIST_CM = 20.0;

unsigned long lastSensorRead = 0;

// =====================================================
// 11. MANUAL CONTROL
// =====================================================

bool forwardCmd = false;
bool backCmd = false;
bool leftCmd = false;
bool rightCmd = false;

bool obstacleMode = false;

unsigned long lastCommandTime = 0;

const unsigned long COMMAND_TIMEOUT = 1000;

// =====================================================
// 12. AUTONOMOUS STATE MACHINE
// =====================================================

enum AutoState {

  AUTO_IDLE,
  AUTO_FORWARD,
  AUTO_SCAN_LEFT,
  AUTO_SCAN_RIGHT,
  AUTO_CENTER,
  AUTO_BACKWARD,
  AUTO_TURN

};

AutoState autoState = AUTO_IDLE;

unsigned long autoStateStart = 0;

bool selectedTurnLeft = true;
bool turnLeftNext = true;

const unsigned long SCAN_WAIT = 350;
const unsigned long BACK_TIME = 600;
const unsigned long TURN_TIME = 700;

// =====================================================
// 13. ENCODER INTERRUPTS
// =====================================================

void IRAM_ATTR leftEncoderISR() {

  portENTER_CRITICAL_ISR(&encoderMux);

  leftPulses++;

  portEXIT_CRITICAL_ISR(&encoderMux);

}

void IRAM_ATTR rightEncoderISR() {

  portENTER_CRITICAL_ISR(&encoderMux);

  rightPulses++;

  portEXIT_CRITICAL_ISR(&encoderMux);

}

// =====================================================
// 14. MOTOR DIRECTION CONTROL
// =====================================================

// Direction values:
//  1 = Forward
// -1 = Reverse
//  0 = Stop

int previousLeftDirection = 0;
int previousRightDirection = 0;

void setMotorDirections(int leftDirection,
                        int rightDirection) {

  // Left motor

  digitalWrite(IN1,
    leftDirection > 0 ? HIGH : LOW);

  digitalWrite(IN2,
    leftDirection < 0 ? HIGH : LOW);

  // Right motor

  digitalWrite(IN3,
    rightDirection > 0 ? HIGH : LOW);

  digitalWrite(IN4,
    rightDirection < 0 ? HIGH : LOW);

}

void resetPID() {

  leftIntegral = 0;
  rightIntegral = 0;

  leftPreviousError = 0;
  rightPreviousError = 0;

}

// =====================================================
// 15. APPLY MOTOR COMMANDS
// =====================================================

void applyDrive(int leftDirection,
                int rightDirection,
                uint8_t leftPWM,
                uint8_t rightPWM) {

  if (leftDirection != previousLeftDirection ||
      rightDirection != previousRightDirection) {

    resetPID();

    previousLeftDirection = leftDirection;
    previousRightDirection = rightDirection;

  }

  setMotorDirections(leftDirection, rightDirection);

  leftBasePWM = leftPWM;
  rightBasePWM = rightPWM;

  if (leftDirection == 0) {
    leftBasePWM = 0;
  }

  if (rightDirection == 0) {
    rightBasePWM = 0;
  }

  targetLeftRPM =
    leftBasePWM / 255.0 * MAX_MOTOR_RPM;

  targetRightRPM =
    rightBasePWM / 255.0 * MAX_MOTOR_RPM;

#if !USE_ENCODERS

  ledcWrite(ENA_PIN, (uint8_t)leftBasePWM);
  ledcWrite(ENB_PIN, (uint8_t)rightBasePWM);

#endif

}

// =====================================================
// 16. MOVEMENT FUNCTIONS
// =====================================================

void driveStop() {

  applyDrive(0, 0, 0, 0);

  ledcWrite(ENA_PIN, 0);
  ledcWrite(ENB_PIN, 0);

}

void driveForward(uint8_t speed) {

  applyDrive(1, 1, speed, speed);

}

void driveBackward(uint8_t speed) {

  applyDrive(-1, -1, speed, speed);

}

void driveLeft(uint8_t speed) {

  applyDrive(-1, 1, speed, speed);

}

void driveRight(uint8_t speed) {

  applyDrive(1, -1, speed, speed);

}

// =====================================================
// 17. PID CALCULATION
// =====================================================

float calculatePID(float target,
                   float actual,
                   float basePWM,
                   float &integral,
                   float &previousError,
                   float dt) {

  if (target <= 0) {

    integral = 0;
    previousError = 0;

    return 0;

  }

  float error = target - actual;

  integral += error * dt;

  integral = constrain(integral, -100.0, 150.0);

  float derivative =
    (error - previousError) / dt;

  previousError = error;

  // Feed-forward PWM plus PID correction.

  float output =
    basePWM +
    Kp * error +
    Ki * integral +
    Kd * derivative;

  return constrain(output, 0.0, 255.0);

}

// =====================================================
// 18. ENCODER RPM + PID UPDATE
// =====================================================

void updatePID() {

#if USE_ENCODERS

  unsigned long now = millis();

  if (now - lastPIDTime < PID_INTERVAL) {
    return;
  }

  float dt =
    (now - lastPIDTime) / 1000.0;

  lastPIDTime = now;

  long leftCount;
  long rightCount;

  portENTER_CRITICAL(&encoderMux);

  leftCount = leftPulses;
  rightCount = rightPulses;

  portEXIT_CRITICAL(&encoderMux);

  long leftDelta =
    labs(leftCount - previousLeftPulses);

  long rightDelta =
    labs(rightCount - previousRightPulses);

  previousLeftPulses = leftCount;
  previousRightPulses = rightCount;

  if (dt <= 0 || ENCODER_PPR <= 0) {
    return;
  }

  leftRPM =
    (leftDelta * 60.0) /
    (ENCODER_PPR * dt);

  rightRPM =
    (rightDelta * 60.0) /
    (ENCODER_PPR * dt);

  float leftOutput = calculatePID(
    targetLeftRPM,
    leftRPM,
    leftBasePWM,
    leftIntegral,
    leftPreviousError,
    dt
  );

  float rightOutput = calculatePID(
    targetRightRPM,
    rightRPM,
    rightBasePWM,
    rightIntegral,
    rightPreviousError,
    dt
  );

  ledcWrite(ENA_PIN, (uint8_t)leftOutput);
  ledcWrite(ENB_PIN, (uint8_t)rightOutput);

#endif

}

// =====================================================
// 19. ULTRASONIC SENSOR
// =====================================================

float getDistanceCm() {

  digitalWrite(TRIG_PIN, LOW);

  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);

  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration =
    pulseIn(ECHO_PIN, HIGH, 25000UL);

  if (duration == 0) {
    return -1;
  }

  return (duration * 0.0343) / 2.0;

}

// =====================================================
// 20. IR SENSOR
// =====================================================

bool readIRSensor() {

  return digitalRead(IR_PIN) == IR_ACTIVE_LEVEL;

}

bool obstacleDetected() {

  return irObstacle || ultrasonicObstacle;

}

// =====================================================
// 21. SENSOR UPDATES
// =====================================================

void updateSensors() {

  irObstacle = readIRSensor();

  unsigned long now = millis();

  // Only measure ultrasonic distance when it
  // is facing forward.

  bool sensorFacingForward =
    !obstacleMode ||
    autoState == AUTO_FORWARD ||
    autoState == AUTO_IDLE;

  if (sensorFacingForward &&
      now - lastSensorRead >= 80) {

    lastSensorRead = now;

    currentDistance = getDistanceCm();

    ultrasonicObstacle =
      currentDistance > 0 &&
      currentDistance < OBSTACLE_DIST_CM;

  }

}

// =====================================================
// 22. SERVO SCANNING
// =====================================================

void startLeftScan() {

  driveStop();

  scanServo.write(SERVO_LEFT);

  autoState = AUTO_SCAN_LEFT;

  autoStateStart = millis();

}

void startRightScan() {

  scanServo.write(SERVO_RIGHT);

  autoState = AUTO_SCAN_RIGHT;

  autoStateStart = millis();

}

void startCenterScan() {

  scanServo.write(SERVO_CENTER);

  autoState = AUTO_CENTER;

  autoStateStart = millis();

}

// =====================================================
// 23. AUTONOMOUS OBSTACLE AVOIDANCE
// =====================================================

void handleAutoObstacle() {

  unsigned long now = millis();

  switch (autoState) {

    case AUTO_IDLE:

      driveStop();

      scanServo.write(SERVO_CENTER);

      autoState = AUTO_FORWARD;

      break;


    case AUTO_FORWARD:

      scanServo.write(SERVO_CENTER);

      if (obstacleDetected()) {

        startLeftScan();

      }

      else {

        driveForward(autoSpeed);

      }

      break;


    case AUTO_SCAN_LEFT:

      driveStop();

      if (now - autoStateStart >= SCAN_WAIT) {

        leftDistance = getDistanceCm();

        startRightScan();

      }

      break;


    case AUTO_SCAN_RIGHT:

      driveStop();

      if (now - autoStateStart >= SCAN_WAIT) {

        rightDistance = getDistanceCm();

        startCenterScan();

      }

      break;


    case AUTO_CENTER:

      driveStop();

      if (now - autoStateStart >= SCAN_WAIT) {

        bool leftClear =
          leftDistance >= OBSTACLE_DIST_CM;

        bool rightClear =
          rightDistance >= OBSTACLE_DIST_CM;

        if (leftClear && rightClear) {

          selectedTurnLeft =
            leftDistance >= rightDistance;

        }

        else if (leftClear) {

          selectedTurnLeft = true;

        }

        else if (rightClear) {

          selectedTurnLeft = false;

        }

        else {

          // Neither side is confirmed clear.
          // Alternate direction and try cautiously.

          selectedTurnLeft = turnLeftNext;

        }

        turnLeftNext = !selectedTurnLeft;

        autoState = AUTO_BACKWARD;

        autoStateStart = now;

      }

      break;


    case AUTO_BACKWARD:

      if (now - autoStateStart >= BACK_TIME) {

        driveStop();

        autoState = AUTO_TURN;

        autoStateStart = now;

      }

      else {

        driveBackward(autoSpeed);

      }

      break;


    case AUTO_TURN:

      if (selectedTurnLeft) {

        driveLeft(autoSpeed);

      }

      else {

        driveRight(autoSpeed);

      }

      if (now - autoStateStart >= TURN_TIME) {

        driveStop();

        scanServo.write(SERVO_CENTER);

        autoState = AUTO_FORWARD;

      }

      break;

  }

}

// =====================================================
// 24. MANUAL CONTROL + SAFETY
// =====================================================

void handleManualMovement() {

  bool moving =
    forwardCmd ||
    backCmd ||
    leftCmd ||
    rightCmd;

  // Wi-Fi failsafe

  if (moving &&
      millis() - lastCommandTime > COMMAND_TIMEOUT) {

    forwardCmd = false;
    backCmd = false;
    leftCmd = false;
    rightCmd = false;

    driveStop();

    return;

  }

  uint8_t speed =
    boostEnabled ? 255 : manualSpeed;

  // Collision prevention

  if (forwardCmd && obstacleDetected()) {

    forwardCmd = false;

    driveStop();

    return;

  }

  if (forwardCmd) {

    driveForward(speed);

  }

  else if (backCmd) {

    driveBackward(speed);

  }

  else if (leftCmd) {

    driveLeft(speed);

  }

  else if (rightCmd) {

    driveRight(speed);

  }

  else {

    driveStop();

  }

}

// =====================================================
// 25. BATTERY VOLTAGE MONITORING
// =====================================================

void updateBattery() {

  if (millis() - lastBatteryRead < 1000) {
    return;
  }

  lastBatteryRead = millis();

  uint32_t millivolts =
    analogReadMilliVolts(BATTERY_PIN);

  float adcVoltage =
    millivolts / 1000.0;

  batteryVoltage =
    adcVoltage * ((R1 + R2) / R2);

}

// =====================================================
// 26. HTML WEB DASHBOARD
// =====================================================

const char index_html[] PROGMEM = R"rawliteral(

<!DOCTYPE html>
<html>

<head>

<meta charset="UTF-8">

<meta name="viewport"
content="width=device-width, initial-scale=1">

<title>ESP32 Smart Car</title>

<style>

body {
  background:#111;
  color:white;
  font-family:Arial,sans-serif;
  text-align:center;
  margin:12px;
}

h1 {
  color:#00d4ff;
}

.card {
  background:#222;
  padding:16px;
  margin:12px auto;
  border-radius:12px;
  max-width:460px;
}

button {
  padding:16px;
  margin:5px;
  border:0;
  border-radius:10px;
  background:#333;
  color:white;
  font-size:16px;
  min-width:95px;
  touch-action:none;
  user-select:none;
}

button:active {
  background:#008cff;
}

input {
  width:85%;
}

.stop {
  background:#c62828;
}

.mode {
  background:#1565c0;
}

.boost {
  background:#e65100;
}

.status {
  color:#00e676;
  font-weight:bold;
}

</style>

</head>

<body>

<h1>ESP32 SMART ROBOTIC CAR</h1>

<p>Wi-Fi Autonomous Vehicle Control</p>

<div class="card">

<h2>Manual Control</h2>

<div>

<button
onpointerdown="startMove(event,'f')"
onpointerup="releaseMove('f')"
onpointercancel="releaseMove('f')"
onpointerleave="releaseMove('f')">
Forward
</button>

</div>

<div>

<button
onpointerdown="startMove(event,'l')"
onpointerup="releaseMove('l')"
onpointercancel="releaseMove('l')"
onpointerleave="releaseMove('l')">
Left
</button>

<button class="stop"
onclick="stopCar()">
STOP
</button>

<button
onpointerdown="startMove(event,'r')"
onpointerup="releaseMove('r')"
onpointercancel="releaseMove('r')"
onpointerleave="releaseMove('r')">
Right
</button>

</div>

<div>

<button
onpointerdown="startMove(event,'b')"
onpointerup="releaseMove('b')"
onpointercancel="releaseMove('b')"
onpointerleave="releaseMove('b')">
Backward
</button>

</div>

</div>


<div class="card">

<h2>Speed Controller</h2>

<p>PWM: <span id="speed">242</span>/255</p>

<input
type="range"
id="slider"
min="80"
max="255"
value="230"
oninput="setSpeed(this.value)">

<br><br>

<button
class="boost"
id="boostBtn"
onclick="toggleBoost()">
Speed Boost OFF
</button>

</div>


<div class="card">

<h2>Driving Mode</h2>

<button
class="mode"
onclick="setMode(0)">
Manual Mode
</button>

<button
class="mode"
onclick="setMode(1)">
Autonomous Mode
</button>

<p class="status" id="mode">Manual</p>

</div>


<div class="card">

<h2>Live Sensor Dashboard</h2>

<p>Distance:
<span id="distance">--</span> cm</p>

<p>IR Sensor:
<span id="ir">--</span></p>

<p>Obstacle:
<span id="obstacle">--</span></p>

<p>Left Wheel RPM:
<span id="leftRPM">--</span></p>

<p>Right Wheel RPM:
<span id="rightRPM">--</span></p>

<p>Target RPM:
<span id="targetRPM">--</span></p>

<p>Battery:
<span id="battery">--</span> V</p>

<p>Battery Status:
<span id="batteryStatus">--</span></p>

<p>Encoder PID:
<span id="pidStatus">--</span></p>

</div>


<script>

let heldDirection = null;
let boost = false;

function sendCommand(dir,state) {

  fetch('/cmd?dir='+dir+'&state='+state)
    .catch(console.log);

}

function startMove(event,dir) {

  event.preventDefault();

  heldDirection = dir;

  sendCommand(dir,1);

}

function releaseMove(dir) {

  if(heldDirection === dir) {

    heldDirection = null;

    sendCommand(dir,0);

  }

}

function stopCar() {

  heldDirection = null;

  sendCommand('s',1);

}

function setMode(value) {

  heldDirection = null;

  stopCar();

  fetch('/mode?auto='+value)
    .catch(console.log);

}

function setSpeed(value) {

  let pwm = Math.round(
    165+(Number(value)-80)*90/175
  );

  document.getElementById('speed').textContent =
    pwm;

  fetch('/speed?value='+value)
    .catch(console.log);

}

function toggleBoost() {

  boost = !boost;

  fetch('/boost?on='+(boost?1:0))
    .catch(console.log);

  document.getElementById('boostBtn').textContent =
    'Speed Boost '+(boost?'ON':'OFF');

}

function updateDashboard() {

  fetch('/status')

  .then(response => response.json())

  .then(data => {

    document.getElementById('distance').textContent =
      data.distance;

    document.getElementById('ir').textContent =
      data.ir ? 'DETECTED' : 'CLEAR';

    document.getElementById('obstacle').textContent =
      data.obstacle ? 'YES' : 'NO';

    document.getElementById('leftRPM').textContent =
      data.leftRPM;

    document.getElementById('rightRPM').textContent =
      data.rightRPM;

    document.getElementById('targetRPM').textContent =
      data.targetRPM;

    document.getElementById('battery').textContent =
      data.battery;

    document.getElementById('batteryStatus').textContent =
      data.lowBattery ? 'LOW' : 'NORMAL';

    document.getElementById('pidStatus').textContent =
      data.pidEnabled ? 'ENABLED' : 'DISABLED';

    document.getElementById('mode').textContent =
      data.auto ? 'Autonomous' : 'Manual';

  })

  .catch(console.log);

}

// Keep communication alive while a button is held.

setInterval(() => {

  if(heldDirection) {

    sendCommand(heldDirection,1);

  }

},300);

setInterval(updateDashboard,500);

</script>

</body>
</html>

)rawliteral";

// =====================================================
// 27. HTTP HANDLERS
// =====================================================

void handleRoot() {

  server.send_P(200,"text/html",index_html);

}


void handleCmd() {

  if (!server.hasArg("dir") ||
      !server.hasArg("state")) {

    server.send(400,"text/plain","Missing parameters");

    return;

  }

  lastCommandTime = millis();

  if (obstacleMode) {

    server.send(200,"text/plain","Automatic mode active");

    return;

  }

  String dir = server.arg("dir");

  bool pressed =
    server.arg("state").toInt() != 0;

  if (dir == "f") {

    forwardCmd = pressed;

    if (pressed) {
      backCmd = leftCmd = rightCmd = false;
    }

  }

  else if (dir == "b") {

    backCmd = pressed;

    if (pressed) {
      forwardCmd = leftCmd = rightCmd = false;
    }

  }

  else if (dir == "l") {

    leftCmd = pressed;

    if (pressed) {
      forwardCmd = backCmd = rightCmd = false;
    }

  }

  else if (dir == "r") {

    rightCmd = pressed;

    if (pressed) {
      forwardCmd = backCmd = leftCmd = false;
    }

  }

  else if (dir == "s") {

    forwardCmd = false;
    backCmd = false;
    leftCmd = false;
    rightCmd = false;

    driveStop();

  }

  server.send(200,"text/plain","OK");

}


void handleMode() {

  if (!server.hasArg("auto")) {

    server.send(400,"text/plain","Missing mode");

    return;

  }

  int value = server.arg("auto").toInt();

  forwardCmd = false;
  backCmd = false;
  leftCmd = false;
  rightCmd = false;

  driveStop();

  if (value == 1) {

    obstacleMode = true;

    scanServo.write(SERVO_CENTER);

    autoState = AUTO_FORWARD;

  }

  else {

    obstacleMode = false;

    autoState = AUTO_IDLE;

    scanServo.write(SERVO_CENTER);

  }

  lastCommandTime = millis();

  server.send(200,"text/plain","Mode updated");

}


void handleSpeed() {

  if (!server.hasArg("value")) {

    server.send(400,"text/plain","Missing speed");

    return;

  }

  int value = server.arg("value").toInt();

  value = constrain(value,80,255);

  manualSpeed =
    map(value,80,255,165,255);

  server.send(200,"text/plain","Speed updated");

}


void handleBoost() {

  if (!server.hasArg("on")) {

    server.send(400,"text/plain","Missing boost");

    return;

  }

  boostEnabled =
    server.arg("on").toInt() == 1;

  server.send(200,"text/plain","Boost updated");

}


void handleStatus() {

  String json = "{";

  json += "\"distance\":";
  json += String(currentDistance,1);

  json += ",\"ir\":";
  json += (irObstacle ? "true" : "false");

  json += ",\"obstacle\":";
  json += (obstacleDetected() ? "true" : "false");

  json += ",\"auto\":";
  json += (obstacleMode ? "true" : "false");

  json += ",\"leftRPM\":";
  json += String(leftRPM,1);

  json += ",\"rightRPM\":";
  json += String(rightRPM,1);

  json += ",\"targetRPM\":";
  json += String(targetLeftRPM,1);

  json += ",\"battery\":";
  json += String(batteryVoltage,2);

  json += ",\"lowBattery\":";
  json += ((batteryVoltage > 0 &&
            batteryVoltage < LOW_BATTERY_VOLTAGE)
            ? "true" : "false");

  json += ",\"pidEnabled\":";
  json += (USE_ENCODERS ? "true" : "false");

  json += "}";

  server.send(200,"application/json",json);

}


void handleNotFound() {

  server.send(404,"text/plain","Not found");

}

// =====================================================
// 28. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  // Motor GPIO

  pinMode(IN1,OUTPUT);
  pinMode(IN2,OUTPUT);

  pinMode(IN3,OUTPUT);
  pinMode(IN4,OUTPUT);

  pinMode(ENA_PIN,OUTPUT);
  pinMode(ENB_PIN,OUTPUT);

  // PWM

  bool pwmLeft =
    ledcAttach(ENA_PIN,PWM_FREQ,PWM_RES);

  bool pwmRight =
    ledcAttach(ENB_PIN,PWM_FREQ,PWM_RES);

  if (!pwmLeft || !pwmRight) {

    Serial.println("ERROR: PWM initialization failed");

  }

  driveStop();

  // Ultrasonic

  pinMode(TRIG_PIN,OUTPUT);
  pinMode(ECHO_PIN,INPUT);

  digitalWrite(TRIG_PIN,LOW);

  // IR

  pinMode(IR_PIN,INPUT);

  // Servo

  scanServo.setPeriodHertz(50);

  scanServo.attach(
    SERVO_PIN,
    500,
    2400
  );

  scanServo.write(SERVO_CENTER);

  // Encoders

#if USE_ENCODERS

  pinMode(LEFT_ENCODER,INPUT);
  pinMode(RIGHT_ENCODER,INPUT);

  attachInterrupt(
    digitalPinToInterrupt(LEFT_ENCODER),
    leftEncoderISR,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(RIGHT_ENCODER),
    rightEncoderISR,
    RISING
  );

  Serial.println("Encoder PID enabled");

#else

  Serial.println("Encoder PID disabled - PWM mode");

#endif

  // Battery ADC

  pinMode(BATTERY_PIN,INPUT);

  analogReadResolution(12);

  analogSetPinAttenuation(
    BATTERY_PIN,
    ADC_11db
  );

  // Timers

  lastPIDTime = millis();

  lastCommandTime = millis();

  // Wi-Fi AP

  WiFi.mode(WIFI_AP);

  WiFi.softAP(apSsid,apPassword);

  Serial.println();
  Serial.println("SMART ESP32 ROBOTIC CAR");

  Serial.print("Wi-Fi SSID: ");
  Serial.println(apSsid);

  Serial.print("IP Address: ");
  Serial.println(WiFi.softAPIP());

  // HTTP routes

  server.on("/",handleRoot);

  server.on("/cmd",handleCmd);

  server.on("/mode",handleMode);

  server.on("/speed",handleSpeed);

  server.on("/boost",handleBoost);

  server.on("/status",handleStatus);

  server.onNotFound(handleNotFound);

  server.begin();

  Serial.println("Web server started");

}

// =====================================================
// 29. MAIN LOOP
// =====================================================

void loop() {

  server.handleClient();

  updateSensors();

  updateBattery();

  if (obstacleMode) {

    handleAutoObstacle();

  }

  else {

    handleManualMovement();

  }

  updatePID();

  delay(5);

}
