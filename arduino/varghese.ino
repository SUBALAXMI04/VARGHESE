/* =========================================================
   MEDICAL AGV – INDUSTRIAL-CORRECT FINAL CODE
   ========================================================= */

/* ---------------- PIN DEFINITIONS ---------------- */

// IR sensors (LOW = black)
#define IR_LEFT     2
#define IR_CENTER   3
#define IR_RIGHT    4

// Ultrasonic
#define TRIG_PIN    5
#define ECHO_PIN    6

// Buttons
#define BTN_ON      7
#define BTN_OT1     A0
#define BTN_OT2     A1
#define BTN_OT3     A2
#define BTN_OT4     A3

// Buzzers
#define BUZZ_OBSTACLE A4
#define BUZZ_OT       A5

// Motors (L298N)
#define IN1  8
#define IN2  9
#define ENA  10
#define IN3  11
#define IN4  12
#define ENB  13

/* ---------------- CONSTANTS ---------------- */

#define SPEED            150
#define TURN_SPEED       120
#define OBSTACLE_LIMIT   50   // cm

/* ---------------- LOCATION IDS ---------------- */

#define AUTOCLAVE 0
#define OT1 1
#define OT2 2
#define OT3 3
#define OT4 4

/* ---------------- LOCATION COORDINATES ---------------- */

struct Location {
  int x;
  int y;
};

Location locations[] = {
  {0, 0},    // AUTOCLAVE
  {4, 16},   // OT1
  {16, 16},  // OT2
  {16, 4},   // OT3
  {4, 4}     // OT4
};

/* ---------------- STATES ---------------- */

enum State {
  IDLE,
  MOVING,
  WAITING_AT_OT,
  RETURNING
};

State state = IDLE;

/* ---------------- TURN COMMANDS ---------------- */

enum TurnCmd {
  GO_STRAIGHT,
  TURN_LEFT,
  TURN_RIGHT
};

/* ---------------- ROUTE TABLE ----------------
   Each OT has predefined turn decisions at junctions.
   Junction index increments after each junction.
------------------------------------------------ */

TurnCmd routeTable[5][3] = {
  /* AUTOCLAVE */ {GO_STRAIGHT, GO_STRAIGHT, GO_STRAIGHT},
  /* OT1 */       {TURN_LEFT,  GO_STRAIGHT, GO_STRAIGHT},
  /* OT2 */       {TURN_RIGHT, GO_STRAIGHT, GO_STRAIGHT},
  /* OT3 */       {TURN_RIGHT, TURN_RIGHT,  GO_STRAIGHT},
  /* OT4 */       {TURN_LEFT,  TURN_LEFT,   GO_STRAIGHT}
};

/* ---------------- GLOBAL VARIABLES ---------------- */

int destQueue[2];
int destIndex = 0;
int currentTarget = AUTOCLAVE;
int currentLocation = AUTOCLAVE;
int junctionCount = 0;

/* ========================================================= */

void setup() {

  pinMode(IR_LEFT, INPUT);
  pinMode(IR_CENTER, INPUT);
  pinMode(IR_RIGHT, INPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(BTN_ON, INPUT_PULLUP);
  pinMode(BTN_OT1, INPUT_PULLUP);
  pinMode(BTN_OT2, INPUT_PULLUP);
  pinMode(BTN_OT3, INPUT_PULLUP);
  pinMode(BTN_OT4, INPUT_PULLUP);

  pinMode(BUZZ_OBSTACLE, OUTPUT);
  pinMode(BUZZ_OT, OUTPUT);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  stopMotors();
}

/* ========================================================= */

void loop() {

  /* ---------- OBSTACLE SAFETY (BLOCKING) ---------- */
  while (true) {
    long d = getDistance();
    if (d > 0 && d < OBSTACLE_LIMIT) {
      stopMotors();
      digitalWrite(BUZZ_OBSTACLE, HIGH);
    } else {
      digitalWrite(BUZZ_OBSTACLE, LOW);
      break;
    }
  }

  /* ---------- STATE MACHINE ---------- */
  switch (state) {

    case IDLE:
      if (buttonPressed(BTN_ON)) {
        determineDestinations();
        destIndex = 0;
        junctionCount = 0;
        currentTarget = destQueue[0];
        state = MOVING;
      }
      break;

    case MOVING:
      followPath();
      break;

    case WAITING_AT_OT:
      stopMotors();
      digitalWrite(BUZZ_OT, HIGH);

      if (buttonPressed(BTN_ON)) {
        digitalWrite(BUZZ_OT, LOW);
        destIndex++;

        if (destIndex < 2) {
          currentTarget = destQueue[destIndex];
          junctionCount = 0;
          state = MOVING;
        } else {
          currentTarget = AUTOCLAVE;
          junctionCount = 0;
          state = RETURNING;
        }
      }
      break;

    case RETURNING:
      followPath();
      break;
  }
}

/* ========================================================= */
/* ---------------- PATH FOLLOWING (NO RANDOM TURNS) -------- */

void followPath() {

  if (junctionDetected()) {
    executeTurn();
  } else {
    lineCentering();
  }

  if (markerDetected()) {
    currentLocation = readMarkerID();
    if (currentLocation == currentTarget) {
      stopMotors();
      state = WAITING_AT_OT;
    }
    if (state == RETURNING && currentLocation == AUTOCLAVE) {
      stopMotors();
      state = IDLE;
    }
  }
}

/* ========================================================= */
/* ---------------- LINE CENTERING ONLY -------------------- */

void lineCentering() {
  if (digitalRead(IR_CENTER) == LOW) {
    moveForward();
  } else {
    stopMotors();
  }
}

/* ========================================================= */
/* ---------------- JUNCTION HANDLING ---------------------- */

bool junctionDetected() {
  return (digitalRead(IR_LEFT) == LOW &&
          digitalRead(IR_CENTER) == LOW &&
          digitalRead(IR_RIGHT) == LOW);
}

void executeTurn() {

  TurnCmd cmd = routeTable[currentTarget][junctionCount];

  if (cmd == TURN_LEFT) {
    leftTurn90();
  }
  else if (cmd == TURN_RIGHT) {
    rightTurn90();
  }
  else {
    moveForward();
  }

  junctionCount++;
}

/* ========================================================= */
/* ---------------- DESTINATION OPTIMISATION ---------------- */

int distanceBetween(int a, int b) {
  return abs(locations[a].x - locations[b].x) +
         abs(locations[a].y - locations[b].y);
}

void determineDestinations() {

  int selected[2];
  int count = 0;

  if (!digitalRead(BTN_OT1)) selected[count++] = OT1;
  if (!digitalRead(BTN_OT2) && count < 2) selected[count++] = OT2;
  if (!digitalRead(BTN_OT3) && count < 2) selected[count++] = OT3;
  if (!digitalRead(BTN_OT4) && count < 2) selected[count++] = OT4;

  if (count < 2) {
    selected[0] = OT1;
    selected[1] = OT2;
  }

  int d1 = distanceBetween(AUTOCLAVE, selected[0]);
  int d2 = distanceBetween(AUTOCLAVE, selected[1]);

  if (d1 <= d2) {
    destQueue[0] = selected[0];
    destQueue[1] = selected[1];
  } else {
    destQueue[0] = selected[1];
    destQueue[1] = selected[0];
  }
}

/* ========================================================= */
/* ---------------- MOTOR CONTROL --------------------------- */

void moveForward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, SPEED);
  analogWrite(ENB, SPEED);
}

void leftTurn90() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  delay(350);
}

void rightTurn90() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH);
  analogWrite(ENA, TURN_SPEED);
  analogWrite(ENB, TURN_SPEED);
  delay(350);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

/* ========================================================= */
/* ---------------- ULTRASONIC ------------------------------ */

long getDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long dur = pulseIn(ECHO_PIN, HIGH, 30000);
  if (dur == 0) return -1;
  return dur * 0.034 / 2;
}

/* ========================================================= */
/* ---------------- MARKER PLACEHOLDERS -------------------- */

bool markerDetected() {
  return false;   // replace with real OT marker logic
}

int readMarkerID() {
  return AUTOCLAVE; // replace with real marker decoding
}

/* ========================================================= */
/* ---------------- BUTTON DEBOUNCE ------------------------ */

bool buttonPressed(int pin) {
  static unsigned long lastPress = 0;
  if (!digitalRead(pin) && millis() - lastPress > 300) {
    lastPress = millis();
    return true;
  }
  return false;
}
