The main problem is not the PID gains. The route has two right-angle right turns, and at each one the horizontal/vertical line appears under the right-hand sensors as a pattern similar to:

```text
IR1  IR2  IR3  IR4  IR5
low  ?    high high high
```

Your code that detects this pattern is commented out. Instead, `whiteCount == 5` is treated as either a crossing or the END box. Consequently, the robot can drive straight through a corner, or stop prematurely on a broad white area.

The following version:

- Arms only after a centred line has been seen outside the START box.
- Detects the two right-hand corners.
- Pivots right until the new line is centred.
- Counts completed corners.
- Treats all-white as the END only after both corners.
- Drives a short distance into the END box before stopping.
- Removes the `maxRaw < 720` override, which could discard a valid line.
- Does not reverse the motors when stopping, which could move the centre back out of the box.

```cpp
#include <Arduino.h>

const uint8_t PWMA = 6;
const uint8_t AIN1 = A1;
const uint8_t AIN2 = A0;

const uint8_t PWMB = 5;
const uint8_t BIN1 = A2;
const uint8_t BIN2 = A3;

const uint8_t ADC_CS   = 10;
const uint8_t ADC_DOUT = 11;
const uint8_t ADC_ADDR = 12;
const uint8_t ADC_CLK  = 13;

/* ---------- Tuning ---------- */

const int BASE_SPEED       = 200;
const int MIN_CORNER_SPEED = 45;
const int START_SPEED      = 115;
const int SEARCH_SPEED     = 150;
const int CORNER_PWM       = 140;
const int END_DRIVE_SPEED  = 105;

const float KP = 0.095f;
const float KI = 0.00f;
const float KD = 0.014f;
const float INTEGRAL_MAX = 500.0f;

const int CAL_MIN = 169;
const int CAL_MAX = 950;
const int NOISE_FLOOR = 20;
const int WHITE_THRESH = 750;

const int BRANCH_THRESH = 550;
const int DARK_THRESH   = 350;

/* Minimum time spent pivoting before accepting the new line. */
const unsigned long CORNER_MIN_MS = 110;

/* Safety timeout for a corner pivot. */
const unsigned long CORNER_TIMEOUT_MS = 1400;

/* Sensor bar is ahead of the robot centre, so drive into the box. */
const unsigned long END_DRIVE_IN_MS = 220;

/* ---------- State ---------- */

enum RunMode {
  FOLLOW_LINE,
  TURN_RIGHT,
  ENTER_END
};

RunMode mode = FOLLOW_LINE;

float lastError = 0.0f;
float filtDeriv = 0.0f;
float integral = 0.0f;

bool hasLeftStart = false;
bool sawStartWhite = false;

uint8_t normalLineSamples = 0;
uint8_t branchSamples = 0;
uint8_t endWhiteSamples = 0;
uint8_t centredSamples = 0;

uint8_t completedRightCorners = 0;

unsigned long programStartMs = 0;
unsigned long cornerStartMs = 0;
unsigned long lostStartMs = 0;
unsigned long endStartMs = 0;
unsigned long lastLoopUs = 0;

/* ---------- Motors ---------- */

void setMotorLeft(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, speed);
  } else if (speed < 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, -speed);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, 0);
  }
}

void setMotorRight(int speed) {
  speed = constrain(speed, -255, 255);

  if (speed > 0) {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, speed);
  } else if (speed < 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, -speed);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, 0);
  }
}

void setMotors(int leftSpeed, int rightSpeed) {
  setMotorLeft(leftSpeed);
  setMotorRight(rightSpeed);
}

void stopForever() {
  /*
   * Do not reverse here. A reverse pulse can move the robot centre
   * back out of the END box.
   */
  setMotors(0, 0);

  while (true) {
    delay(100);
  }
}

/* ---------- TLC1543 ---------- */

void readLineSensor(uint16_t values[5]) {
  /*
   * Keep the same six-conversion pipeline used in Task 1B.
   * The result from a channel appears in the following conversion.
   */
  for (uint8_t step = 0; step < 6; step++) {
    uint8_t nextCh = (step < 5) ? step : 0;
    uint16_t result = 0;

    digitalWrite(ADC_CS, LOW);

    for (uint8_t bit = 0; bit < 10; bit++) {
      if (bit < 4) {
        digitalWrite(ADC_ADDR, (nextCh >> (3 - bit)) & 0x01);
      } else {
        digitalWrite(ADC_ADDR, LOW);
      }

      result = (result << 1) |
               (digitalRead(ADC_DOUT) ? 1 : 0);

      digitalWrite(ADC_CLK, HIGH);
      digitalWrite(ADC_CLK, LOW);
    }

    digitalWrite(ADC_CS, HIGH);
    delayMicroseconds(25);

    if (step > 0) {
      values[step - 1] = result;
    }
  }
}

/* ---------- Setup ---------- */

void setup() {
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(ADC_CS, OUTPUT);
  pinMode(ADC_ADDR, OUTPUT);
  pinMode(ADC_CLK, OUTPUT);
  pinMode(ADC_DOUT, INPUT);

  digitalWrite(ADC_CS, HIGH);
  digitalWrite(ADC_CLK, LOW);
  digitalWrite(ADC_ADDR, LOW);

  setMotors(0, 0);

  programStartMs = millis();
  lastLoopUs = micros();
}

/* ---------- Main loop ---------- */

void loop() {
  unsigned long nowUs = micros();

  float dt = (nowUs - lastLoopUs) * 1.0e-6f;
  lastLoopUs = nowUs;

  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.05f)  dt = 0.05f;

  uint16_t raw[5];
  readLineSensor(raw);

  long weightedSum = 0;
  long sum = 0;
  int whiteCount = 0;

  for (int i = 0; i < 5; i++) {
    int cal = map(
      constrain((int)raw[i], CAL_MIN, CAL_MAX),
      CAL_MIN,
      CAL_MAX,
      0,
      1000
    );

    if (cal < NOISE_FLOOR) {
      cal = 0;
    }

    if (raw[i] >= WHITE_THRESH) {
      whiteCount++;
    }

    weightedSum += (long)cal * (i * 1000L);
    sum += cal;
  }

  float error = lastError;

  if (sum > 0) {
    int position = (int)(weightedSum / sum);
    error = (float)(position - 2000);
  }

  bool allWhite = whiteCount == 5;

  /*
   * At a right-angle right turn, the road continues under the
   * centre and right sensors while the left side is over black.
   */
  bool rightBranch =
    raw[2] >= BRANCH_THRESH &&
    raw[3] >= BRANCH_THRESH &&
    raw[4] >= BRANCH_THRESH &&
    raw[0] < DARK_THRESH;

  bool centredLine =
    sum > 0 &&
    whiteCount >= 1 &&
    whiteCount <= 3 &&
    fabsf(error) < 300.0f;

  unsigned long nowMs = millis();

  /* ---------- Leave START safely ---------- */

  if (!hasLeftStart) {
    if (allWhite) {
      sawStartWhite = true;
    }

    /*
     * Normally the robot begins in a white box. If not, allow a
     * fallback so that it can still arm after a short time.
     */
    if (!sawStartWhite && nowMs - programStartMs > 400) {
      sawStartWhite = true;
    }

    if (sawStartWhite && centredLine && !rightBranch) {
      if (normalLineSamples < 10) {
        normalLineSamples++;
      }

      if (normalLineSamples >= 8) {
        hasLeftStart = true;
        lastError = error;
        filtDeriv = 0.0f;
        integral = 0.0f;
      }
    } else {
      normalLineSamples = 0;
    }

    /*
     * Do not react to box edges as though they were corners.
     * Simply leave the START box.
     */
    setMotors(START_SPEED, START_SPEED);

    lastError = error;
    delay(1);
    return;
  }

  /* ---------- Entering END ---------- */

  if (mode == ENTER_END) {
    setMotors(END_DRIVE_SPEED, END_DRIVE_SPEED);

    if (nowMs - endStartMs >= END_DRIVE_IN_MS) {
      stopForever();
    }

    delay(1);
    return;
  }

  /* ---------- Right-corner pivot ---------- */

  if (mode == TURN_RIGHT) {
    /*
     * Positive error means the line is to the right.
     * Pivot clockwise: left wheel forward, right wheel reverse.
     */
    setMotors(CORNER_PWM, -CORNER_PWM);

    bool newLineCentred =
      sum > 0 &&
      whiteCount <= 3 &&
      fabsf(error) < 250.0f &&
      raw[2] >= 500 &&
      raw[0] < DARK_THRESH &&
      raw[4] < DARK_THRESH;

    if (nowMs - cornerStartMs >= CORNER_MIN_MS) {
      if (newLineCentred) {
        if (centredSamples < 10) {
          centredSamples++;
        }
      } else {
        centredSamples = 0;
      }

      if (centredSamples >= 5) {
        if (completedRightCorners < 2) {
          completedRightCorners++;
        }

        mode = FOLLOW_LINE;
        branchSamples = 0;
        centredSamples = 0;
        lostStartMs = 0;

        lastError = error;
        filtDeriv = 0.0f;
        integral = 0.0f;
      }
    }

    if (nowMs - cornerStartMs >= CORNER_TIMEOUT_MS) {
      /*
       * Do not count a failed turn. Return to normal control so
       * the lost-line logic can attempt recovery.
       */
      mode = FOLLOW_LINE;
      branchSamples = 0;
      centredSamples = 0;
      lostStartMs = 0;
      lastError = 2000.0f;
    }

    delay(1);
    return;
  }

  /* ---------- Detect right corners ---------- */

  if (completedRightCorners < 2) {
    /*
     * A normal L-shaped corner normally produces rightBranch.
     * If the corner pad makes every sensor white, treat that as
     * a corner too; it cannot be END until both turns are done.
     */
    if (rightBranch || allWhite) {
      if (branchSamples < 10) {
        branchSamples++;
      }
    } else {
      branchSamples = 0;
    }

    if (branchSamples >= 2) {
      mode = TURN_RIGHT;
      cornerStartMs = nowMs;
      centredSamples = 0;
      branchSamples = 0;

      integral = 0.0f;
      filtDeriv = 0.0f;
      lastError = 2000.0f;

      setMotors(CORNER_PWM, -CORNER_PWM);
      delay(1);
      return;
    }
  }

  /* ---------- Detect END ---------- */

  if (completedRightCorners >= 2 && allWhite) {
    if (endWhiteSamples < 10) {
      endWhiteSamples++;
    }

    if (endWhiteSamples >= 3) {
      mode = ENTER_END;
      endStartMs = nowMs;
      setMotors(END_DRIVE_SPEED, END_DRIVE_SPEED);
      delay(1);
      return;
    }
  } else {
    endWhiteSamples = 0;
  }

  /* ---------- Normal line following ---------- */

  int leftSpeed;
  int rightSpeed;

  if (sum == 0) {
    integral = 0.0f;
    filtDeriv = 0.0f;

    if (lostStartMs == 0) {
      lostStartMs = nowMs;
    }

    unsigned long lostMs = nowMs - lostStartMs;

    if (lastError > 150.0f) {
      /* Line was on the right: rotate right. */
      leftSpeed = SEARCH_SPEED;
      rightSpeed = -SEARCH_SPEED;
    } else if (lastError < -150.0f) {
      /* Line was on the left: rotate left. */
      leftSpeed = -SEARCH_SPEED;
      rightSpeed = SEARCH_SPEED;
    } else if (lostMs < 120) {
      /*
       * Short straight continuation handles small gaps and
       * sensor dropout.
       */
      leftSpeed = START_SPEED;
      rightSpeed = START_SPEED;
    } else {
      /*
       * The only turns on this route are right turns, so a
       * prolonged centred loss is probably a missed corner.
       */
      leftSpeed = SEARCH_SPEED;
      rightSpeed = -SEARCH_SPEED;
    }
  } else {
    lostStartMs = 0;

    integral = constrain(
      integral + error * dt,
      -INTEGRAL_MAX,
      INTEGRAL_MAX
    );

    float rawDeriv = (error - lastError) / dt;
    filtDeriv = 0.70f * filtDeriv + 0.30f * rawDeriv;

    float correction =
      KP * error +
      KI * integral +
      KD * filtDeriv;

    float errRatio = fabsf(error) / 2000.0f;

    int dynamicBase =
      BASE_SPEED -
      (int)((BASE_SPEED - MIN_CORNER_SPEED) *
            errRatio * errRatio);

    leftSpeed  = dynamicBase + (int)correction;
    rightSpeed = dynamicBase - (int)correction;

    lastError = error;
  }

  setMotors(leftSpeed, rightSpeed);

  delay(1);
}
```

### Why this should address the failure

1. **Right corners are no longer treated as ordinary PID errors.**  
   A perpendicular line under a five-sensor bar is ambiguous to a weighted average. The explicit `rightBranch` test is needed.

2. **The END condition is route-aware.**  
   All-white is accepted as END only after two successful right pivots. This avoids stopping at the START box or a corner pad.

3. **The robot pivots until the outgoing line is centred.**  
   This is more reliable than setting `error = 2000` for one iteration.

4. **The stopping pulse no longer reverses.**  
   Reversing for 25 ms at the END can move the robot centre backward.

If the robot turns substantially less than 90°, increase `CORNER_MIN_MS` from `110` to `160`. If it repeatedly rotates past the outgoing line, reduce it to approximately `70–90`.
