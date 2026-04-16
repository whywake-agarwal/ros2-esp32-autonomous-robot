#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <SPI.h>

#define TFT_CS    D10
#define TFT_DC    D9
#define TFT_RST   D8
#define BTN_TEAM  D12
#define BTN_START D6

const unsigned long DEBOUNCE_MS     = 50;
const int           COUNTDOWN_SECONDS = 150;

Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);

enum State { STATE_SELECTING, STATE_RUNNING, STATE_DONE };
State currentState = STATE_SELECTING;

unsigned long lastTickMs    = 0;
int           remainingSeconds = COUNTDOWN_SECONDS;

bool     isRedTeam = false;
uint16_t bgColor   = ST77XX_BLUE;
String   colorName = "BLUE";

struct Button {
  int           pin;
  bool          lastReading;
  bool          stableState;
  unsigned long lastChangeMs;
};

Button btn1 = { BTN_TEAM,  HIGH, HIGH, 0 };
Button btn2 = { BTN_START, HIGH, HIGH, 0 };

bool buttonPressed(Button &btn) {
  bool reading = digitalRead(btn.pin);
  if (reading != btn.lastReading) {
    btn.lastChangeMs = millis();
    btn.lastReading  = reading;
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
  tft.println("BTN2 = Start timer");
}

void showTimer(int totalSeconds) {
  int minutes = totalSeconds / 60;
  int seconds = totalSeconds % 60;

  tft.fillScreen(bgColor);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(3);
  tft.setCursor(20, 30);
  tft.println(colorName);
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

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(BTN_TEAM,  INPUT_PULLUP);
  pinMode(BTN_START, INPUT_PULLUP);

  tft.init(240, 240);
  tft.setRotation(0);

  showSelectionScreen();
  Serial.println("Ready — BTN1 toggles team, BTN2 starts timer");
}

void loop() {
  bool btn1Pressed = buttonPressed(btn1);
  bool btn2Pressed = buttonPressed(btn2);

  if (btn1Pressed) Serial.println(">> BTN1 PRESSED");
  if (btn2Pressed) Serial.println(">> BTN2 PRESSED");

  // ── SELECTING ────────────────────────────────────────
  if (currentState == STATE_SELECTING) {

    if (btn1Pressed) {
      isRedTeam = !isRedTeam;
      bgColor   = isRedTeam ? ST77XX_RED  : ST77XX_BLUE;
      colorName = isRedTeam ? "RED"       : "BLUE";
      Serial.print("Team toggled: "); Serial.println(colorName);
      showSelectionScreen();
    }

    if (btn2Pressed) {
      Serial.print("Starting timer — Team: "); Serial.println(colorName);
      remainingSeconds = COUNTDOWN_SECONDS;
      lastTickMs       = millis();
      currentState     = STATE_RUNNING;
      showTimer(remainingSeconds);
    }
  }

  // ── RUNNING ──────────────────────────────────────────
  else if (currentState == STATE_RUNNING) {
    if (millis() - lastTickMs >= 1000) {
      lastTickMs += 1000;
      remainingSeconds--;
      Serial.print("Time left: "); Serial.println(remainingSeconds);

      if (remainingSeconds <= 0) {
        currentState = STATE_DONE;
        showTimeUp();
        Serial.println("TIME UP");
      } else {
        showTimer(remainingSeconds);
      }
    }
  }

  // ── DONE ─────────────────────────────────────────────
  // BTN2 resets back to selection screen
  else if (currentState == STATE_DONE) {
    if (btn2Pressed) {
      remainingSeconds = COUNTDOWN_SECONDS;
      currentState     = STATE_SELECTING;
      showSelectionScreen();
      Serial.println("Reset — back to selection");
    }
  }
}
