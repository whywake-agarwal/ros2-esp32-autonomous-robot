#include <ESP32Servo.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>

// ───────── DISPLAY CONFIG ─────────
#define TFT_CS    D10
#define TFT_DC    D9
#define TFT_RST   D8
#define BTN_TEAM  D12
#define BTN_START D6

Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

// ───────── SERIAL CONFIG ─────────
const long SERIAL_BAUD = 96500;

// ───────── SENSOR + SERVO CONFIG ─────────
const int sensorPins[4] = {D5, D4, D3, D2};
const int servoPin = D7;

// ───────── MATCH / FIRE CONFIG ─────────
const unsigned long DEBOUNCE_MS = 50;
const int COUNTDOWN_SECONDS = 150;

const int MAX_SHOTS_TOTAL = 6;
const int MAX_SHOTS_PER_WAYPOINT = 2;

const int centerAngle = 90;
const int fireAngle   = 0;

const unsigned long sweepDuration = 200;
const unsigned long cooldown      = 2000;
const unsigned long NEXT_CMD_GAP_MS = 1200;

// ───────── ISR DATA ─────────
volatile unsigned long lastMicros[4]  = {0, 0, 0, 0};
volatile unsigned long periods[4]     = {0, 0, 0, 0};
volatile unsigned long lastISRTime[4] = {0, 0, 0, 0};

void IRAM_ATTR isr0() { unsigned long n = micros(); periods[0] = n - lastMicros[0]; lastMicros[0] = n; lastISRTime[0] = n; }
void IRAM_ATTR isr1() { unsigned long n = micros(); periods[1] = n - lastMicros[1]; lastMicros[1] = n; lastISRTime[1] = n; }
void IRAM_ATTR isr2() { unsigned long n = micros(); periods[2] = n - lastMicros[2]; lastMicros[2] = n; lastISRTime[2] = n; }
void IRAM_ATTR isr3() { unsigned long n = micros(); periods[3] = n - lastMicros[3]; lastMicros[3] = n; lastISRTime[3] = n; }

void (*isrTable[4])() = {isr0, isr1, isr2, isr3};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ───────── SERVO ─────────
Servo myservo;

bool fired = false;
unsigned long fireTime = 0;
unsigned long lastFireFinished = 0;
bool pendingHomeAfterShot = false;

// ───────── GAME STATE ─────────
enum State { STATE_SELECTING, STATE_RUNNING, STATE_DONE };
State currentState = STATE_SELECTING;

enum DetectionResult { DETECT_NONE, DETECT_TEAM, DETECT_ENEMY };

int remainingSeconds = COUNTDOWN_SECONDS;
unsigned long lastTickMs = 0;

bool isRedTeam = false;
uint16_t bgColor = ST77XX_BLUE;
String colorName = "BLUE";

bool robotBusy = false;
bool sentNextForCurrentView = false;

int totalShotsFired = 0;
int shotsThisWaypoint = 0;
unsigned long lastNextCmdMs = 0;

// ───────── BUTTONS ─────────
struct Button {
  int           pin;
  bool          lastReading;
  bool          stableState;
  unsigned long lastChangeMs;
};

bool buttonPressed(Button &btn);
void showSelectionScreen();
void showTimer(int totalSeconds);
void showTimeUp();
void clearSensorData();
void sendCommand(const String &cmd);
void processPiLine(String line);
void readPiSerial();
DetectionResult classifyPeriod(unsigned long p);
void requestNextWaypoint();
void requestHome();
void fireShot();
void resetWaypointState();

Button btn1 = { BTN_TEAM,  HIGH, HIGH, 0 };
Button btn2 = { BTN_START, HIGH, HIGH, 0 };

bool buttonPressed(Button &btn) {
  bool reading = digitalRead(btn.pin);

  if (reading != btn.lastReading) {
    btn.lastChangeMs = millis();
    btn.lastReading = reading;
  }

  if ((millis() - btn.lastChangeMs) >= DEBOUNCE_MS) {
    if (btn.stableState == HIGH && reading == LOW) {
      btn.stableState = LOW;
      return true;
    }
    if (btn.stableState == LOW && reading == HIGH) {
      btn.stableState = HIGH;
    }
  }
  return false;
}

void showSelectionScreen() {
  tft.fillScreen(bgColor);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(3);
  tft.setCursor(20, 80);
  tft.println(colorName);

  tft.setTextSize(2);
  tft.setCursor(10, 140);
  tft.println("BTN1 = Toggle team");
  tft.setCursor(10, 165);
  tft.println("BTN2 = Start game");
}

void showTimer(int totalSeconds) {
  int minutes = totalSeconds / 60;
  int seconds = totalSeconds % 60;

  tft.fillScreen(bgColor);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(3);
  tft.setCursor(20, 30);
  tft.println(colorName);

  tft.setTextSize(2);
  tft.setCursor(10, 70);
  tft.print("Shots: ");
  tft.print(totalShotsFired);
  tft.print("/");
  tft.println(MAX_SHOTS_TOTAL);

  tft.setTextSize(5);
  tft.setCursor(35, 110);
  if (minutes < 10) tft.print("0");
  tft.print(minutes);
  tft.print(":");
  if (seconds < 10) tft.print("0");
  tft.println(seconds);
}

void showTimeUp() {
  tft.fillScreen(bgColor);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(3);
  tft.setCursor(50, 100);
  tft.println("TIME UP");
}

void clearSensorData() {
  portENTER_CRITICAL(&mux);
  for (int i = 0; i < 4; i++) {
    lastMicros[i] = 0;
    periods[i] = 0;
    lastISRTime[i] = 0;
  }
  portEXIT_CRITICAL(&mux);
}

void resetWaypointState() {
  shotsThisWaypoint = 0;
  sentNextForCurrentView = false;
  clearSensorData();
}

void sendCommand(const String &cmd) {
  Serial.println(cmd);
}

void processPiLine(String line) {
  line.trim();
  line.toLowerCase();

  if (line.length() == 0) return;

  if (line == "ready") {
    robotBusy = false;
  }
  else if (line.startsWith("moving:")) {
    robotBusy = true;
    resetWaypointState();
  }
  else if (line == "reached:home") {
    robotBusy = false;
    totalShotsFired = 0;
    pendingHomeAfterShot = false;
    resetWaypointState();
    showTimer(remainingSeconds);
  }
  else if (line.startsWith("reached:")) {
    robotBusy = false;
    resetWaypointState();
  }
  else if (line.startsWith("failed:")) {
    robotBusy = false;
    resetWaypointState();
  }
  else if (line == "busy") {
    robotBusy = true;
  }
  else if (line == "timeout") {
    currentState = STATE_DONE;
    robotBusy = false;
    showTimeUp();
  }
  else if (line == "stopped") {
    currentState = STATE_SELECTING;
    robotBusy = false;
    remainingSeconds = COUNTDOWN_SECONDS;
    showSelectionScreen();
  }
}

void readPiSerial() {
  static String rx = "";

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r') continue;

    if (c == '\n') {
      processPiLine(rx);
      rx = "";
    } else {
      rx += c;
      if (rx.length() > 80) rx = "";
    }
  }
}

DetectionResult classifyPeriod(unsigned long p) {
  bool lowBand  = (p > 600  && p < 750);
  bool highBand = (p > 1350 && p < 1600);

  if (isRedTeam) {
    if (lowBand)  return DETECT_TEAM;
    if (highBand) return DETECT_ENEMY;
  } else {
    if (highBand) return DETECT_TEAM;
    if (lowBand)  return DETECT_ENEMY;
  }

  return DETECT_NONE;
}

void requestNextWaypoint() {
  if (currentState != STATE_RUNNING) return;
  if (robotBusy) return;
  if (millis() - lastNextCmdMs < NEXT_CMD_GAP_MS) return;

  sendCommand("next");
  lastNextCmdMs = millis();
  robotBusy = true;
  sentNextForCurrentView = true;
}

void requestHome() {
  if (currentState != STATE_RUNNING) return;

  sendCommand("home");
  robotBusy = true;
  resetWaypointState();
}

void fireShot() {
  myservo.write(fireAngle);
  fired = true;
  fireTime = millis();
  shotsThisWaypoint++;
  totalShotsFired++;
  showTimer(remainingSeconds);

  if (totalShotsFired >= MAX_SHOTS_TOTAL) {
    pendingHomeAfterShot = true;
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  pinMode(BTN_TEAM, INPUT_PULLUP);
  pinMode(BTN_START, INPUT_PULLUP);

  tft.init(240, 240);
  tft.setRotation(0);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  myservo.setPeriodHertz(50);
  myservo.attach(servoPin, 1000, 2000);
  myservo.write(centerAngle);

  for (int i = 0; i < 4; i++) {
    pinMode(sensorPins[i], INPUT);
    attachInterrupt(digitalPinToInterrupt(sensorPins[i]), isrTable[i], FALLING);
  }

  showSelectionScreen();
}

void loop() {
  readPiSerial();

  bool btn1Pressed = buttonPressed(btn1);
  bool btn2Pressed = buttonPressed(btn2);

  if (currentState == STATE_SELECTING) {
    if (btn1Pressed) {
      isRedTeam = !isRedTeam;
      bgColor   = isRedTeam ? ST77XX_RED : ST77XX_BLUE;
      colorName = isRedTeam ? "RED" : "BLUE";
      showSelectionScreen();
    }

    if (btn2Pressed) {
      remainingSeconds = COUNTDOWN_SECONDS;
      lastTickMs = millis();
      currentState = STATE_RUNNING;

      fired = false;
      pendingHomeAfterShot = false;
      robotBusy = false;
      totalShotsFired = 0;
      lastNextCmdMs = 0;

      resetWaypointState();

      myservo.write(centerAngle);
      showTimer(remainingSeconds);

      sendCommand(isRedTeam ? "start:red" : "start:blue");
    }
  }
  else if (currentState == STATE_RUNNING) {
    if (millis() - lastTickMs >= 1000) {
      lastTickMs += 1000;
      remainingSeconds--;

      if (remainingSeconds <= 0) {
        currentState = STATE_DONE;
        robotBusy = false;
        showTimeUp();
        sendCommand("stop");
      } else {
        showTimer(remainingSeconds);
      }
    }

    if (fired && millis() - fireTime >= sweepDuration) {
      myservo.write(centerAngle);
      fired = false;
      lastFireFinished = millis();

      if (pendingHomeAfterShot) {
        pendingHomeAfterShot = false;
        requestHome();
        return;
      }
    }

    if (fired) return;
    if (robotBusy) return;
    if (millis() - lastFireFinished < cooldown) return;

    unsigned long now = micros();

    for (int i = 0; i < 4; i++) {
      unsigned long p, t;

      portENTER_CRITICAL(&mux);
      p = periods[i];
      t = lastISRTime[i];
      portEXIT_CRITICAL(&mux);

      if (p == 0) continue;
      if (now - t > 50000) continue;

      DetectionResult result = classifyPeriod(p);

      if (result == DETECT_TEAM) {
        if (!sentNextForCurrentView) {
          requestNextWaypoint();
        }
        break;
      }

      if (result == DETECT_ENEMY) {
        if (totalShotsFired >= MAX_SHOTS_TOTAL) {
          requestHome();
          break;
        }

        if (shotsThisWaypoint < MAX_SHOTS_PER_WAYPOINT) {
          fireShot();
          break;
        } else {
          requestNextWaypoint();
          break;
        }
      }
    }
  }
  else if (currentState == STATE_DONE) {
    if (btn2Pressed) {
      remainingSeconds = COUNTDOWN_SECONDS;
      currentState = STATE_SELECTING;
      robotBusy = false;
      fired = false;
      pendingHomeAfterShot = false;
      myservo.write(centerAngle);
      showSelectionScreen();
    }
  }
}
