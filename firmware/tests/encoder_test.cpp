#include <Arduino.h>

#define ENC_L_A 34
#define ENC_L_B 35
#define ENC_R_A 36
#define ENC_R_B 39

volatile long enc_left = 0;
volatile long enc_right = 0;

void IRAM_ATTR isr_left() {
  enc_left += (digitalRead(ENC_L_B) == HIGH) ? 1 : -1;
}

void IRAM_ATTR isr_right() {
  enc_right += (digitalRead(ENC_R_B) == HIGH) ? 1 : -1;
}

void setup() {
  Serial.begin(115200);

  pinMode(ENC_L_A, INPUT);
  pinMode(ENC_L_B, INPUT);
  pinMode(ENC_R_A, INPUT);
  pinMode(ENC_R_B, INPUT);

  attachInterrupt(digitalPinToInterrupt(ENC_L_A), isr_left, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), isr_right, RISING);
}

void loop() {
  static long last_l = 0;
  static long last_r = 0;

  noInterrupts();
  long l = enc_left;
  long r = enc_right;
  interrupts();

  if (l != last_l || r != last_r) {
    Serial.print("L: ");
    Serial.print(l);
    Serial.print("   R: ");
    Serial.println(r);
    last_l = l;
    last_r = r;
  }

  delay(100);
}