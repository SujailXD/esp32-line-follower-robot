/*
  LFR_ESP32.ino  -  Competition line follower robot
  Board:  "ESP32 Dev Module"  (ESP32 Arduino core 3.x, install via Boards Manager: "esp32 by Espressif")

  ---------------- PINOUT (ESP32 DevKit V1, 30-pin) ----------------
  Sensors (8x TCRT5000) -> 74HC4051 mux Y0..Y7 (Y0 = leftmost)  [matches PCB v1]
    MUX Z (pin 3) -> GPIO36 (VP)   S0 (pin 11) -> GPIO16   S1 (pin 10) -> GPIO17   S2 (pin 9) -> GPIO18
    E (pin 6), VEE (pin 7), GND (pin 8) -> GND,  VCC (pin 16) -> 3.3V
  Battery divider  VBAT-100k-[GPIO39]-33k-GND, 0.1uF to GND
  TB6612FNG
    PWMA -> GPIO25   AIN1 -> GPIO26   AIN2 -> GPIO27   (LEFT motor  on AO1/AO2)
    PWMB -> GPIO13   BIN1 -> GPIO14   BIN2 -> GPIO4    (RIGHT motor on BO1/BO2)
    STBY -> GPIO12   + 10k pull-DOWN to GND (required: keeps motors off during boot)
  Encoders (optional, reserved)  L_A 34, L_B 35, R_A 32, R_B 33 (10k pull-ups to 3.3V)
  OLED (optional)                SDA 21, SCL 22
  START button GPIO5 -> GND,  CAL button GPIO15 -> GND,  LED GPIO2 (onboard)

  ---------------- CONTROLS ----------------
  CAL button   : robot sweeps over the line for 3 s and stores calibration in flash.
  START button : starts after 1 s; press again to stop.
  Bluetooth "LFR" (or USB Serial 115200), commands (end with newline):
    p0.07  i0  d1.2  s450  -> set Kp / Ki / Kd / base speed
    go  stop  cal  save  show  raw  bat
*/

#include <BluetoothSerial.h>
#include <Preferences.h>

// ---------------- Pins ----------------
const int MUX_S0 = 16, MUX_S1 = 17, MUX_S2 = 18;
const int MUX_SIG = 36;
const int BATT_PIN = 39;

const int PWMA = 25, AIN1 = 26, AIN2 = 27;   // left motor
const int PWMB = 13, BIN1 = 14, BIN2 = 4;    // right motor
const int STBY = 12;

const int BTN_START = 5;
const int BTN_CAL   = 15;
const int LED       = 2;

// ---------------- Settings ----------------
const int  NUM_SENSORS   = 8;
const bool LINE_IS_BLACK = true;    // false = white line on black track
const bool INVERT_LEFT   = false;   // flip if a motor spins the wrong way
const bool INVERT_RIGHT  = false;

const int  PWM_FREQ    = 20000;     // 20 kHz: silent motors
const int  PWM_BITS    = 10;        // duty 0..1023
const int  MOTOR_LIMIT = 767;       // 75% cap: 6V N20 motors on a 2S (8.4V) LiPo

const float DIVIDER_RATIO = (100.0f + 33.0f) / 33.0f;
const float BATT_LOW_V    = 6.4f;   // stop below this (2S LiPo under load)

const unsigned long LOOP_US = 2000; // 500 Hz control loop

// ---------------- Tunables (saved in flash) ----------------
float Kp = 0.07f, Ki = 0.0f, Kd = 1.2f;
int   baseSpeed = 400;

// ---------------- State ----------------
BluetoothSerial SerialBT;
Preferences prefs;

int raw[NUM_SENSORS];
int minV[NUM_SENSORS], maxV[NUM_SENSORS];
int norm[NUM_SENSORS];
bool calibrated = false;

bool running = false;
int lastPos = 3500;
float integral = 0, lastError = 0;
unsigned long lastLoop = 0, lastBattCheck = 0;

// ---------------- Mux / sensors ----------------
int readMux(int ch) {
  digitalWrite(MUX_S0, ch & 1);
  digitalWrite(MUX_S1, (ch >> 1) & 1);
  digitalWrite(MUX_S2, (ch >> 2) & 1);
  delayMicroseconds(8);                 // let the analog value settle
  return analogRead(MUX_SIG);           // 0..4095
}

void readRaw() {
  for (int i = 0; i < NUM_SENSORS; i++) raw[i] = readMux(i);
}

float readBattery() {
  uint32_t mv = analogReadMilliVolts(BATT_PIN);
  return (mv / 1000.0f) * DIVIDER_RATIO;
}

// Returns line position 0 (far left) .. 7000 (far right), 3500 = centred.
int readLine() {
  readRaw();
  long weighted = 0, sum = 0;
  bool onLine = false;

  for (int i = 0; i < NUM_SENSORS; i++) {
    int range = maxV[i] - minV[i];
    int v = 0;
    if (range > 50) v = constrain((long)(raw[i] - minV[i]) * 1000 / range, 0, 1000);
    if (!LINE_IS_BLACK) v = 1000 - v;   // black gives HIGH raw values with this circuit
    norm[i] = v;
    if (v > 200) onLine = true;
    if (v > 50) { weighted += (long)v * i * 1000; sum += v; }
  }

  if (!onLine) {                         // line lost: keep turning towards last side
    lastPos = (lastPos < 3500) ? 0 : (NUM_SENSORS - 1) * 1000;
    return lastPos;
  }
  lastPos = weighted / sum;
  return lastPos;
}

// ---------------- Motors ----------------
void setMotor(int pwmPin, int in1, int in2, int speed) {
  speed = constrain(speed, -MOTOR_LIMIT, MOTOR_LIMIT);
  if (speed >= 0) { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else            { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); speed = -speed; }
  ledcWrite(pwmPin, speed);
}

void setMotors(int left, int right) {
  if (INVERT_LEFT)  left  = -left;
  if (INVERT_RIGHT) right = -right;
  setMotor(PWMA, AIN1, AIN2, left);
  setMotor(PWMB, BIN1, BIN2, right);
}

void stopRobot() {
  running = false;
  setMotors(0, 0);
  digitalWrite(STBY, LOW);
  digitalWrite(LED, LOW);
}

// ---------------- Calibration ----------------
void saveCalibration() {
  prefs.putBytes("min", minV, sizeof(minV));
  prefs.putBytes("max", maxV, sizeof(maxV));
  prefs.putBool("cal", true);
}

void calibrate() {
  for (int i = 0; i < NUM_SENSORS; i++) { minV[i] = 4095; maxV[i] = 0; }
  digitalWrite(STBY, HIGH);
  digitalWrite(LED, HIGH);

  // Sweep right/left over the line and end back where it started.
  unsigned long t0 = millis();
  while (millis() - t0 < 3000) {
    unsigned long e = millis() - t0;
    int dir = (((e + 250) / 500) % 2 == 0) ? 1 : -1;
    setMotors(dir * 300, -dir * 300);
    readRaw();
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (raw[i] < minV[i]) minV[i] = raw[i];
      if (raw[i] > maxV[i]) maxV[i] = raw[i];
    }
  }
  setMotors(0, 0);
  digitalWrite(STBY, LOW);
  digitalWrite(LED, LOW);

  calibrated = true;
  for (int i = 0; i < NUM_SENSORS; i++)
    if (maxV[i] - minV[i] < 300) calibrated = false;   // sensor never saw both colours

  if (calibrated) saveCalibration();
}

// ---------------- Commands (Bluetooth + USB) ----------------
void printBoth(const String &s) { Serial.println(s); if (SerialBT.hasClient()) SerialBT.println(s); }

void startRun() {
  if (!calibrated) { printBoth("Not calibrated - press CAL first"); return; }
  integral = 0; lastError = 0;
  digitalWrite(LED, HIGH);
  delay(1000);                         // hands off
  digitalWrite(STBY, HIGH);
  running = true;
}

void handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  char c = cmd.charAt(0);
  float val = cmd.substring(1).toFloat();

  if      (cmd == "go")   startRun();
  else if (cmd == "stop") stopRobot();
  else if (cmd == "cal")  { stopRobot(); calibrate(); printBoth(calibrated ? "Calibrated" : "Calibration FAILED - check sensors"); }
  else if (cmd == "save") {
    prefs.putFloat("kp", Kp); prefs.putFloat("ki", Ki); prefs.putFloat("kd", Kd); prefs.putInt("bs", baseSpeed);
    printBoth("Saved");
  }
  else if (cmd == "bat")  printBoth("Battery: " + String(readBattery(), 2) + " V");
  else if (cmd == "raw")  { readRaw(); String s; for (int i = 0; i < NUM_SENSORS; i++) s += String(raw[i]) + " "; printBoth(s); }
  else if (cmd == "show") {
    printBoth("Kp=" + String(Kp, 4) + " Ki=" + String(Ki, 4) + " Kd=" + String(Kd, 4) + " base=" + String(baseSpeed));
    int pos = readLine();
    String s = "pos=" + String(pos) + " | ";
    for (int i = 0; i < NUM_SENSORS; i++) s += String(norm[i]) + " ";
    printBoth(s);
  }
  else if (c == 'p') Kp = val;
  else if (c == 'i') { Ki = val; integral = 0; }
  else if (c == 'd') Kd = val;
  else if (c == 's') baseSpeed = constrain((int)val, 0, MOTOR_LIMIT);
  else printBoth("Unknown: " + cmd);
}

void pollStream(Stream &s, String &buf) {
  while (s.available()) {
    char ch = s.read();
    if (ch == '\n' || ch == '\r') { handleCommand(buf); buf = ""; }
    else if (buf.length() < 32) buf += ch;
  }
}

// ---------------- Buttons ----------------
bool pressed(int pin) {
  if (digitalRead(pin) == LOW) {
    delay(20);
    if (digitalRead(pin) == LOW) {
      while (digitalRead(pin) == LOW) delay(5);   // wait for release
      return true;
    }
  }
  return false;
}

// ---------------- Setup / loop ----------------
void setup() {
  pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);   // motors off first
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(MUX_S0, OUTPUT); pinMode(MUX_S1, OUTPUT);
  pinMode(MUX_S2, OUTPUT);
  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_CAL, INPUT_PULLUP);
  pinMode(LED, OUTPUT);

  ledcAttach(PWMA, PWM_FREQ, PWM_BITS);
  ledcAttach(PWMB, PWM_FREQ, PWM_BITS);
  setMotors(0, 0);

  analogReadResolution(12);

  Serial.begin(115200);
  SerialBT.begin("LFR");

  prefs.begin("lfr", false);
  Kp = prefs.getFloat("kp", Kp);
  Ki = prefs.getFloat("ki", Ki);
  Kd = prefs.getFloat("kd", Kd);
  baseSpeed = prefs.getInt("bs", baseSpeed);
  if (prefs.getBool("cal", false)) {
    prefs.getBytes("min", minV, sizeof(minV));
    prefs.getBytes("max", maxV, sizeof(maxV));
    calibrated = true;
  }

  printBoth("LFR ready. Battery " + String(readBattery(), 2) + " V" + (calibrated ? "" : "  (NOT calibrated)"));
}

String usbBuf, btBuf;

void loop() {
  pollStream(Serial, usbBuf);
  pollStream(SerialBT, btBuf);

  // Battery guard
  if (millis() - lastBattCheck > 1000) {
    lastBattCheck = millis();
    float v = readBattery();
    if (v > 3.0f && v < BATT_LOW_V) {        // > 3 V: ignore if divider not fitted
      if (running) printBoth("LOW BATTERY " + String(v, 2) + " V - stopped");
      stopRobot();
      digitalWrite(LED, (millis() / 200) % 2);
      return;
    }
  }

  if (!running) {
    if (pressed(BTN_CAL)) { calibrate(); printBoth(calibrated ? "Calibrated" : "Calibration FAILED - check sensors"); }
    if (pressed(BTN_START)) startRun();
    if (!calibrated) digitalWrite(LED, (millis() / 100) % 2);   // fast blink = needs calibration
    return;
  }

  if (pressed(BTN_START)) { stopRobot(); return; }

  // Fixed-rate PID loop
  unsigned long now = micros();
  if (now - lastLoop < LOOP_US) return;
  lastLoop = now;

  int pos = readLine();
  float error = pos - 3500;                  // negative = line is to the left
  integral = constrain(integral + error, -50000.0f, 50000.0f);
  float derivative = error - lastError;
  lastError = error;

  float correction = Kp * error + Ki * integral + Kd * derivative;
  setMotors(baseSpeed + correction, baseSpeed - correction);
}
