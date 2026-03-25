// Pin Assignments
#define PIN_GM 2 // Game Mode
#define PIN_IR 3 // Hill allegiance
#define PIN_IMU 4 // Orientation
#define PIN_LI 5 // At Hill
#define PIN_BS 6 // Ball Sensor
#define PIN_US 7 // Unit Sensor
#define PIN_RL 8 // Reload
#define PIN_D 9 // Drive
#define PIN_T 10 // Turn
#define PIN_S 11 // Shoot

// States
#define S0_HOME 0
#define S1_SEARCH 1
#define S2_ALLEGIANCE 2
#define S3_CLEAR_HILL 3
#define S4_SHOOT 4
#define S5_STOP 5

int state = S0_HOME;

void setOutputs(int d, int t, int s) {
  digitalWrite(PIN_D, d);
  digitalWrite(PIN_T, t);
  digitalWrite(PIN_S, s);
}

void setup() {
  pinMode(PIN_GM, INPUT);
  pinMode(PIN_IR, INPUT);
  pinMode(PIN_IMU, INPUT);
  pinMode(PIN_LI, INPUT);
  pinMode(PIN_BS, INPUT);
  pinMode(PIN_US, INPUT);
  pinMode(PIN_RL, INPUT);  
  pinMode(PIN_D,  OUTPUT);
  pinMode(PIN_T,  OUTPUT);
  pinMode(PIN_S,  OUTPUT);

  state = S0_HOME;
  setOutputs(0, 0, 0);
}


void loop() {
  int GM = digitalRead(PIN_GM);
  int IR = digitalRead(PIN_IR);
  int IMU = digitalRead(PIN_IMU);
  int LI = digitalRead(PIN_LI);
  int BS = digitalRead(PIN_BS);
  int US = digitalRead(PIN_US);
  int RL = digitalRead(PIN_RL);

  switch (state) {
    case S0_HOME:
      if (GM && US) {
        state = S5_STOP;
        setOutputs(0, 0, 0);
      } else if (GM && !LI && BS && RL) {
        state = S1_SEARCH;
        setOutputs(1, 0, 0);
      } 
      break;

    case S1_SEARCH:
      if (!GM || US) {
        state = S5_STOP;
        setOutputs(0, 0, 0);
      } else if (!BS) {
        state = S0_HOME;
        setOutputs(1, 0, 0);
      } else if (LI && IMU && IR) {
        state = S4_SHOOT;
        setOutputs(0, 0, 1);
      } else if (LI && !IR) {
        state = S3_CLEAR_HILL;
        setOutputs(1, 0, 0);            
      } else if (LI) {
        state = S2_ALLEGIANCE;
        setOutputs(0, 1, 0);    
      }
      break;


    case S2_ALLEGIANCE:
      if (!GM || US) {
        state = S5_STOP;
        setOutputs(0, 0, 0);
      } else if (!BS) {
        state = S0_HOME;
        setOutputs(1, 0, 0);
      } else if (!LI) {
        state = S1_SEARCH;
        setOutputs(1, 0, 0);
      } else if (!IR) {
        state = S3_CLEAR_HILL;
        setOutputs(1, 0, 0);    
      } else if (IMU) {
        state = S4_SHOOT;
        setOutputs(0, 0, 1);
      }
      break;

    case S3_CLEAR_HILL:
      if (!GM || US) {
        state = S5_STOP;
        setOutputs(0, 0, 0);
      } else if (!BS) {
        state = S0_HOME;
        setOutputs(1, 0, 0);
      } else if (!LI) {
        state = S1_SEARCH;
        setOutputs(1, 0, 0);
      } else if (IR && !IMU) {
        state = S2_ALLEGIANCE;
        setOutputs(0, 1, 0);    
      } else if (IR && IMU) {
        state = S4_SHOOT;
        setOutputs(0, 0, 1);
      }
      break;

    case S4_SHOOT:
      if (!GM) {
        state = S5_STOP;
        setOutputs(0, 0, 0);
      } else if (!BS) {
        state = S0_HOME;
        setOutputs(1, 0, 0);
      } else if (!LI) {
        state = S1_SEARCH;
        setOutputs(1, 0, 0);
      } else if (!IR) {
        state = S3_CLEAR_HILL;
        setOutputs(1, 0, 0);    
      } else if (!IMU) {
        state = S2_ALLEGIANCE;
        setOutputs(0, 0, 1);
      } else if (US) {
        // Wait for 2 seconds logic
      }
      break;


    case S5_STOP:
      break; // termianal
  }
}
