// =================== MOTOR PINS ===================
#define RIGHT_MOTOR_FWD 11
#define RIGHT_MOTOR_BWD 13
#define RIGHT_MOTOR_PWM 8

#define LEFT_MOTOR_FWD 12
#define LEFT_MOTOR_BWD 10
#define LEFT_MOTOR_PWM 9

// =================== ENCODERS ===================
#define LEFT_ENC 2
#define RIGHT_ENC 3

volatile long leftTicks = 0;
volatile long rightTicks = 0;

// =================== SENSORS ===================
#define LEFT_IR 19
#define RIGHT_IR 18

#define FRONT_TRIG 16
#define FRONT_ECHO 17

// =================== CONSTANTS ===================
#define TICKS_PER_REV 330

float WHEEL_DIAMETER_CM = 7.0;
float WHEEL_BASE_CM     = 21.0;

float DIST_PER_TICK;

// =================== SPEED ===================
int forwardSpeed = 150;
int slowSpeed    = 110;
int spinSpeed    = 90;

// =================== DISTANCES ===================
float detectDist = 40.0;
float verifyDist = 20.0;
float knockDist  = 10.0;

// =================== STATE ===================
enum State {
  INIT_MOVE_1,
  INIT_TURN,
  INIT_MOVE_2,
  SEARCH,
  APPROACH,
  VERIFY,
  KNOCK,
  RETURN_CENTER,
  REVERSE_ABORT
};

State currentState = INIT_MOVE_1;

// =================== SETUP ===================
void setup() {
  Serial.begin(115200);

  pinMode(LEFT_MOTOR_FWD, OUTPUT);
  pinMode(LEFT_MOTOR_BWD, OUTPUT);
  pinMode(LEFT_MOTOR_PWM, OUTPUT);
  pinMode(RIGHT_MOTOR_FWD, OUTPUT);
  pinMode(RIGHT_MOTOR_BWD, OUTPUT);
  pinMode(RIGHT_MOTOR_PWM, OUTPUT);

  pinMode(LEFT_IR, INPUT);
  pinMode(RIGHT_IR, INPUT);

  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);

  pinMode(LEFT_ENC, INPUT_PULLUP);
  pinMode(RIGHT_ENC, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENC), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC), rightISR, RISING);

  DIST_PER_TICK = (3.1416 * WHEEL_DIAMETER_CM) / TICKS_PER_REV;
}

// =================== LOOP ===================
void loop() {

  float dist = getDistance(FRONT_TRIG, FRONT_ECHO);
  bool onWhite = (digitalRead(LEFT_IR) == LOW && digitalRead(RIGHT_IR) == LOW);

  switch (currentState) {

    case INIT_MOVE_1:
      moveDistance(13.3, forwardSpeed);   // ~200ms equivalent
      currentState = INIT_TURN;
      break;

    case INIT_TURN:
      rotateAngle(90, spinSpeed);
      currentState = INIT_MOVE_2;
      break;

    case INIT_MOVE_2:
      moveDistance(26.6, forwardSpeed);   // ~400ms equivalent
      currentState = SEARCH;
      break;

    case SEARCH:
      spinRight(spinSpeed);

      if (dist > 0 && dist < detectDist) {
        stopMotors();
        currentState = APPROACH;
      }
      break;

    case APPROACH:

      if (dist <= 0) {
        currentState = SEARCH;
        break;
      }

      if (dist < verifyDist) {
        stopMotors();
        currentState = VERIFY;
        break;
      }

      moveForward(slowSpeed);
      break;

    case VERIFY:

      if (onWhite) {
        currentState = KNOCK;
      } else {
        currentState = REVERSE_ABORT;
      }
      break;

    case KNOCK:
      moveDistance(10, 180);   // final hit
      currentState = RETURN_CENTER;
      break;

    case RETURN_CENTER:
      moveDistance(-30, 150);  // go back to approx center
      currentState = SEARCH;
      break;

    case REVERSE_ABORT:
      moveDistance(-15, 150);  // retreat
      currentState = SEARCH;
      break;
  }

  delay(10);
}

// =================== ENCODER ISR ===================
void leftISR()  { leftTicks++; }
void rightISR() { rightTicks++; }

// =================== RESET ===================
void resetEncoders() {
  noInterrupts();
  leftTicks = 0;
  rightTicks = 0;
  interrupts();
}

// =================== ODOMETRY MOVE ===================
void moveDistance(float cm, int speedVal) {

  resetEncoders();

  long targetTicks = abs(cm / DIST_PER_TICK);

  if (cm > 0) moveForward(speedVal);
  else moveBackward(speedVal);

  while ((abs(leftTicks) + abs(rightTicks)) / 2 < targetTicks) {

    // straight correction
    if (leftTicks > rightTicks) {
      analogWrite(LEFT_MOTOR_PWM, speedVal - 10);
      analogWrite(RIGHT_MOTOR_PWM, speedVal);
    } else if (rightTicks > leftTicks) {
      analogWrite(LEFT_MOTOR_PWM, speedVal);
      analogWrite(RIGHT_MOTOR_PWM, speedVal - 10);
    }
  }

  stopMotors();
}

// =================== ROTATION ===================
void rotateAngle(float angleDeg, int speedVal) {

  resetEncoders();

  float arcLength = (3.1416 * WHEEL_BASE_CM * angleDeg) / 360.0;
  long targetTicks = arcLength / DIST_PER_TICK;

  spinRight(speedVal);

  while ((abs(leftTicks) + abs(rightTicks)) / 2 < targetTicks) {
  }

  stopMotors();
}

// =================== ULTRASONIC ===================
float getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return -1;

  return (duration * 0.0343) / 2.0;
}

// =================== MOTOR CONTROL ===================
void moveForward(int speedVal) {
  analogWrite(LEFT_MOTOR_PWM, speedVal);
  analogWrite(RIGHT_MOTOR_PWM, speedVal);

  digitalWrite(LEFT_MOTOR_FWD, HIGH);
  digitalWrite(LEFT_MOTOR_BWD, LOW);
  digitalWrite(RIGHT_MOTOR_FWD, HIGH);
  digitalWrite(RIGHT_MOTOR_BWD, LOW);
}

void moveBackward(int speedVal) {
  analogWrite(LEFT_MOTOR_PWM, speedVal);
  analogWrite(RIGHT_MOTOR_PWM, speedVal);

  digitalWrite(LEFT_MOTOR_FWD, LOW);
  digitalWrite(LEFT_MOTOR_BWD, HIGH);
  digitalWrite(RIGHT_MOTOR_FWD, LOW);
  digitalWrite(RIGHT_MOTOR_BWD, HIGH);
}

void spinRight(int speedVal) {
  analogWrite(LEFT_MOTOR_PWM, speedVal);
  analogWrite(RIGHT_MOTOR_PWM, speedVal);

  digitalWrite(LEFT_MOTOR_FWD, HIGH);
  digitalWrite(LEFT_MOTOR_BWD, LOW);
  digitalWrite(RIGHT_MOTOR_FWD, LOW);
  digitalWrite(RIGHT_MOTOR_BWD, HIGH);
}

void stopMotors() {
  analogWrite(LEFT_MOTOR_PWM, 0);
  analogWrite(RIGHT_MOTOR_PWM, 0);

  digitalWrite(LEFT_MOTOR_FWD, LOW);
  digitalWrite(LEFT_MOTOR_BWD, LOW);
  digitalWrite(RIGHT_MOTOR_FWD, LOW);
  digitalWrite(RIGHT_MOTOR_BWD, LOW);
}
