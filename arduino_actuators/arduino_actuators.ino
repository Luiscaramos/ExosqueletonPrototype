// Finger exoskeleton motor controller (ESP32)
//
// Receives one line per update from the PC:   Thumb,Index,Middle,Ring,Pinky\n
// (curl percentages 0-100, e.g. "10,85,90,100,95\n") and drives each motor
// until its potentiometer position (0-100) matches the target of its finger.
//
// Feedback sent back to the PC every PRINT_PERIOD_MS, one line:
//   target0<TAB>position0 [<TAB>target1<TAB>position1 ...]
//
// Safety: motors stay stopped until the first command arrives, and stop again
// if no command is received for TIMEOUT_MS (hand lost / script closed).

// ----------------------------- configuration -----------------------------
const int NUM_MOTORS = 1;   // how many motors are wired

// One entry per motor. To add a motor, raise NUM_MOTORS and extend all arrays.
const int POT_PIN[NUM_MOTORS] = {35};
const int IN3[NUM_MOTORS]     = {25};
const int IN4[NUM_MOTORS]     = {26};

// Which finger drives each motor: 0=Thumb 1=Index 2=Middle 3=Ring 4=Pinky
const int FINGER_OF_MOTOR[NUM_MOTORS] = {1};

const float TOLERANCIA = 5.0;                 // dead band (% of range)
const unsigned long CONTROL_PERIOD_MS = 20;   // control loop period
const unsigned long PRINT_PERIOD_MS   = 50;   // feedback period
const unsigned long TIMEOUT_MS        = 1000; // stop if no command for this long

// -------------------------------- state ----------------------------------
int fingerTarget[5] = {0, 0, 0, 0, 0};
float posicion[NUM_MOTORS];

bool haveCommand = false;
unsigned long lastCmdMs = 0;
unsigned long lastControlMs = 0;
unsigned long lastPrintMs = 0;

char rxBuf[48];
uint8_t rxLen = 0;

// ------------------------------- helpers ---------------------------------
void detenerMotor(int m) {
  analogWrite(IN3[m], 0);
  analogWrite(IN4[m], 0);
}

void parseCommand(char* line) {
  int vals[5];
  int n = 0;
  char* tok = strtok(line, ",");
  while (tok != NULL && n < 5) {
    vals[n++] = atoi(tok);
    tok = strtok(NULL, ",");
  }
  if (n != 5) return;  // malformed line: ignore it

  for (int i = 0; i < 5; i++) {
    fingerTarget[i] = constrain(vals[i], 0, 100);
  }
  haveCommand = true;
  lastCmdMs = millis();
}

// Non-blocking: collects characters until '\n', then parses the line
void readSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      rxBuf[rxLen] = '\0';
      parseCommand(rxBuf);
      rxLen = 0;
    } else if (c != '\r') {
      if (rxLen < sizeof(rxBuf) - 1) {
        rxBuf[rxLen++] = c;
      } else {
        rxLen = 0;  // overflow: discard the garbage
      }
    }
  }
}

void controlStep() {
  bool active = haveCommand && (millis() - lastCmdMs <= TIMEOUT_MS);

  for (int m = 0; m < NUM_MOTORS; m++) {
    int adc = analogRead(POT_PIN[m]);
    posicion[m] = adc * 100.0 / 4095.0;

    if (!active) {
      detenerMotor(m);
      continue;
    }

    float error = fingerTarget[FINGER_OF_MOTOR[m]] - posicion[m];

    if (abs(error) <= TOLERANCIA) {
      detenerMotor(m);
    } else if (error > 0) {
      analogWrite(IN3[m], 0);
      analogWrite(IN4[m], 255);
    } else {
      analogWrite(IN3[m], 255);
      analogWrite(IN4[m], 0);
    }
  }
}

void printFeedback() {
  for (int m = 0; m < NUM_MOTORS; m++) {
    if (m > 0) Serial.print('\t');
    Serial.print(fingerTarget[FINGER_OF_MOTOR[m]]);
    Serial.print('\t');
    Serial.print(posicion[m], 2);
  }
  Serial.println();
}

// --------------------------------- main ----------------------------------
void setup() {
  Serial.begin(115200);
  for (int m = 0; m < NUM_MOTORS; m++) {
    pinMode(IN3[m], OUTPUT);
    pinMode(IN4[m], OUTPUT);
    detenerMotor(m);
  }
}

void loop() {
  readSerial();  // runs every iteration so no data is missed

  unsigned long now = millis();

  if (now - lastControlMs >= CONTROL_PERIOD_MS) {
    lastControlMs = now;
    controlStep();
  }

  if (now - lastPrintMs >= PRINT_PERIOD_MS) {
    lastPrintMs = now;
    printFeedback();
  }
}
