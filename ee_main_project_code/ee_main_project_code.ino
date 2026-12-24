/*
  Leaf-collector robot  |  Arduino Uno + L298N + servo  |  GO-AROUND version

  The HC-SR04 is mounted on the servo. It looks straight ahead while driving.

  WHEN SOMETHING IS CLOSER THAN STOP_CM
    1. Brake, back up a few cm to make room.
    2. LOOK AROUND: the servo sweeps right -> centre -> left and the sensor
       measures at five angles (printed in the Serial Monitor).
    3. Pick the side with more free space.
    4. GO AROUND it: turn 90 degrees toward that side, drive sideways for
       SIDESTEP_MS, turn 90 degrees back to the original direction, carry on.
    5. If the obstacle is still in the way afterwards (it was wide) the robot
       repeats the same sidestep in the SAME direction, up to MAX_SIDESTEPS
       times, so it does not zigzag. If both sides are closed in (or it is a
       huge obstacle like a wall) it turns around (U-turn) instead.

  Like a robot vacuum: drive, look, turn away from trouble, carry on.
  Set TURN_BACK_AFTER to 0 to skip step 4's turn back: the robot keeps its
  new direction after the sidestep (pure vacuum style).

  PINS (same wiring as before)
    L298N:   ENA D5 | IN1 D2 | IN2 D4 | IN3 D7 | IN4 D8 | ENB D6
    HC-SR04: TRIG A0 | ECHO A1          Servo signal: D10

  Library needed: NewPing (Library Manager). Servo is built in.
*/

#include <NewPing.h>
#include <Servo.h>

// ================== PINS ===================================================
#define TRIG_PIN   A0
#define ECHO_PIN   A1
#define SERVO_PIN  10

#define ENA 5             // PWM, left pair speed
#define IN1 2
#define IN2 4
#define IN3 7
#define IN4 8
#define ENB 6             // PWM, right pair speed

// ================== SERVO / LOOK-AROUND ====================================
#define SERVO_CENTER      115   // sensor looks straight ahead
#define SERVO_RIGHT_WIDE   50   // far right
#define SERVO_RIGHT_DIAG   82   // right, diagonal
#define SERVO_LEFT_DIAG   148   // left, diagonal
#define SERVO_LEFT_WIDE   170   // far left
#define SERVO_FLIP          0   // 1 = the servo's right and left are swapped on your robot
#define SERVO_SETTLE_MS   350   // wait for the servo to arrive before measuring
#define SCAN_TEST_ONLY      0   // 1 = wheels never move: just look around every 2 s and print

// ================== DRIVING / AVOIDING =====================================
#define MAX_DISTANCE      200   // cm, sensor range
#define STOP_CM            20   // react when something is closer than this
#define BOXED_CM           60   // a side with less free space than this counts as closed (walls read about 35-45)
#define BACKUP_MS         250   // short blind reverse before looking around (0 = none)

#define TURN_90_MS        500   // time for a 90 degree turn on the spot. TUNE THIS ON YOUR FLOOR
#define TURN_180_MS  (2UL * TURN_90_MS)

#define SIDESTEP_MS      1200   // how long to drive sideways. TUNE: about
                                //   (robot half-width + obstacle half-width + 5 cm) / robot speed
#define TURN_BACK_AFTER     1   // 1 = turn back to the original direction (goes AROUND)
#define EDGE_CM            45   // after turning back, the obstacle edge must be farther than this on its side
#define MAX_EXTRA_STEPS     3   // extra half-sidesteps allowed if the edge is still too close
#define MAX_SIDESTEPS       4   // give up and U-turn after this many sidesteps in a row
#define BIAS_WINDOW_MS  6000UL  // avoidances closer together than this count as the same obstacle

#define DRIVE_SPEED       190   // 0-255
#define START_SPEED        90   // BO motors barely turn below about 70-90
#define TURN_SPEED        190
#define LEFT_TRIM         100   // percent. Robot drifts LEFT?  raise LEFT_TRIM or lower RIGHT_TRIM
#define RIGHT_TRIM        100   // percent. Robot drifts RIGHT? do the opposite
#define BRAKE_MS          150   // how long the motors are braked when stopping
#define PING_GAP_MS        50   // minimum time between pings
#define START_DELAY_MS   2000   // wait after power-up so you can put the robot down

#define DEBUG_SERIAL        1   // print what the robot is thinking (Serial Monitor, 9600 baud)

// ================== DEBUG HELPERS ==========================================
#if DEBUG_SERIAL
  #define LOG(x)   Serial.print(x)
  #define LOGLN(x) Serial.println(x)
#else
  #define LOG(x)
  #define LOGLN(x)
#endif

// ================== GLOBALS ================================================
NewPing sonar(TRIG_PIN, ECHO_PIN, MAX_DISTANCE);
Servo myservo;

// look-around angles, in sweep order: right-wide, right-diag, centre, left-diag, left-wide
const int scanAngle[5] = { SERVO_RIGHT_WIDE, SERVO_RIGHT_DIAG, SERVO_CENTER,
                           SERVO_LEFT_DIAG,  SERVO_LEFT_WIDE };
int dist[5];                      // distances measured by the last look-around

boolean moving = false;           // true while driving straight ahead
boolean lastWentRight = true;
int sideSteps = 0;
unsigned long lastAvoidEnd = 0;

// ================== SETUP ==================================================
void setup() {
#if DEBUG_SERIAL
  Serial.begin(9600);
#endif

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  coastMotors();

  myservo.attach(SERVO_PIN);
  myservo.write(SERVO_CENTER);
  delay(1000);

  LOGLN(F("Start-up look-around (wheels stay still)"));
  lookAround();                  // also a quick check that the servo and sensor work

  LOGLN(F("Driving in 2 seconds..."));
  delay(START_DELAY_MS);
}

// ================== MAIN LOOP ==============================================
void loop() {
#if SCAN_TEST_ONLY
  lookAround();
  delay(2000);
#else
  if (obstacleAhead()) {
    avoidObstacle();
  } else {
    driveForward();
  }
#endif
}

// ================== AVOIDING ===============================================
void avoidObstacle() {
  stopMotors();
  LOGLN(F("Obstacle ahead: stopping and looking around"));
  reverse(BACKUP_MS);
  lookAround();

  int right = (dist[0] + dist[1]) / 2;     // average free space on each side
  int left  = (dist[3] + dist[4]) / 2;
  LOG(F("Free space  right = ")); LOG(right); LOG(F(" cm   left = ")); LOG(left); LOGLN(F(" cm"));

  boolean recent = (millis() - lastAvoidEnd) < BIAS_WINDOW_MS;
  if (!recent) sideSteps = 0;

  if (right < BOXED_CM && left < BOXED_CM) {
    LOGLN(F("Boxed in: U-turn"));
    uTurn(right >= left);
    sideSteps = 0;
  } else if (sideSteps >= MAX_SIDESTEPS) {
    LOGLN(F("Too big to go around: U-turn"));
    uTurn(right >= left);
    sideSteps = 0;
  } else {
    boolean goRight = (right >= left);
    if (recent) {                           // keep circling the same way unless that side is closed
      if (lastWentRight && right >= BOXED_CM) goRight = true;
      if (!lastWentRight && left >= BOXED_CM) goRight = false;
    }
    if (goRight) {
      LOGLN(F("Going around on the RIGHT"));
    } else {
      LOGLN(F("Going around on the LEFT"));
    }
    goAround(goRight);
    lastWentRight = goRight;
    sideSteps++;
  }
  lastAvoidEnd = millis();
}

void goAround(boolean toRight) {
  spin(toRight, TURN_90_MS);                // face the open side
  if (!driveChecked(SIDESTEP_MS)) {         // sidestep, watching for obstacles
    LOGLN(F("Blocked while side-stepping"));
    return;                                 // loop() will deal with it
  }
#if TURN_BACK_AFTER
  spin(!toRight, TURN_90_MS);               // face the original direction again

  // The obstacle is now on the OTHER side. Make sure its edge is clear of the
  // robot's body; if not, side-step a little more before driving past it.
  int extra = 0;
  while (extra < MAX_EXTRA_STEPS && edgeTooClose(toRight)) {
    LOGLN(F("Obstacle edge still close: side-stepping a bit more"));
    spin(toRight, TURN_90_MS);
    if (!driveChecked(SIDESTEP_MS / 2)) {
      LOGLN(F("Blocked while side-stepping"));
      return;
    }
    spin(!toRight, TURN_90_MS);
    extra++;
  }
#endif
}

// Look diagonally toward the side the obstacle is on (opposite to where we went).
boolean edgeTooClose(boolean wentRight) {
  int a = wentRight ? SERVO_LEFT_DIAG : SERVO_RIGHT_DIAG;
  myservo.write(servoAngle(a));
  delay(SERVO_SETTLE_MS);
  int d = readPingMedian();
  myservo.write(SERVO_CENTER);
  delay(SERVO_SETTLE_MS);
  LOG(F("Edge check: ")); LOG(d); LOGLN(F(" cm"));
  return d < EDGE_CM;
}

void uTurn(boolean toRight) {
  spin(toRight, TURN_180_MS);
}

// ================== LOOKING ================================================
void lookAround() {
  for (int i = 0; i < 5; i++) {
    myservo.write(servoAngle(scanAngle[i]));
    delay(SERVO_SETTLE_MS);
    dist[i] = readPingMedian();
  }
  myservo.write(SERVO_CENTER);              // sensor looks ahead again
  delay(SERVO_SETTLE_MS);

  LOG(F("Look around:  R-wide ")); LOG(dist[0]);
  LOG(F("  R-diag "));             LOG(dist[1]);
  LOG(F("  CENTRE "));             LOG(dist[2]);
  LOG(F("  L-diag "));             LOG(dist[3]);
  LOG(F("  L-wide "));             LOG(dist[4]);
  LOGLN(F("  (cm, 250 = nothing in range)"));
}

int servoAngle(int a) {
#if SERVO_FLIP
  a = 2 * SERVO_CENTER - a;
#endif
  return constrain(a, 0, 180);
}

int readPing() {
  delay(PING_GAP_MS);
  int cm = sonar.ping_cm();
  if (cm == 0) cm = MAX_DISTANCE + 50;      // 0 = no echo = nothing in range
  return cm;
}

int readPingMedian() {
  int a = readPing();
  int b = readPing();
  int c = readPing();
  int t;
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;                                 // middle value
}

boolean obstacleAhead() {
  int d = readPing();
  if (d > STOP_CM) return false;
  return readPing() <= STOP_CM;             // confirm, to ignore a single false echo
}

// ================== MOTION =================================================
void driveForward() {
  if (!moving) {
    moving = true;
    setLeft(1);                             // both pairs forward together
    setRight(1);
    for (int s = START_SPEED; s <= DRIVE_SPEED; s += 4) {   // gentle ramp up
      setSpeed(s);
      delay(5);
    }
  }
}

// Drive forward for ms milliseconds. Returns false if something blocks the way.
boolean driveChecked(unsigned long ms) {
  setLeft(1);
  setRight(1);
  int s = START_SPEED;
  setSpeed(s);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (s < DRIVE_SPEED) {
      s += 20;
      if (s > DRIVE_SPEED) s = DRIVE_SPEED;
      setSpeed(s);
    }
    if (readPing() <= STOP_CM && readPing() <= STOP_CM) {
      stopMotors();
      return false;
    }
  }
  stopMotors();
  return true;
}

void reverse(unsigned long ms) {
  if (ms == 0) return;
  setLeft(-1);
  setRight(-1);
  setSpeed(TURN_SPEED);
  delay(ms);
  stopMotors();
}

void spin(boolean toRight, unsigned long ms) {
  setLeft(toRight ? 1 : -1);                // right turn: left side forward, right side backward
  setRight(toRight ? -1 : 1);
  setSpeed(TURN_SPEED);
  delay(ms);
  stopMotors();
}

void stopMotors() {
  // short electric brake so the robot stops in place, then release
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, 255);
  analogWrite(ENB, 255);
  delay(BRAKE_MS);
  coastMotors();
}

void coastMotors() {
  setLeft(0);
  setRight(0);
  setSpeed(0);
  moving = false;
}

// ================== L298N HELPERS ==========================================
// dir: 1 = forward, -1 = backward, 0 = stopped (coast)
void setLeft(int dir) {
  digitalWrite(IN1, dir > 0 ? HIGH : LOW);
  digitalWrite(IN2, dir < 0 ? HIGH : LOW);
}

void setRight(int dir) {
  digitalWrite(IN3, dir > 0 ? HIGH : LOW);
  digitalWrite(IN4, dir < 0 ? HIGH : LOW);
}

void setSpeed(int s) {
  analogWrite(ENA, constrain(s * LEFT_TRIM / 100, 0, 255));
  analogWrite(ENB, constrain(s * RIGHT_TRIM / 100, 0, 255));
}