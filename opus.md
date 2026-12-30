## What is actually wrong with each version

**Version 1** — the fatal line is this one:

```cpp
if(fabsf(lastError) < 150.0f){
  leftSpeed = CROSSING_SPEED;
  rightSpeed = CROSSING_SPEED;   // drives straight FOREVER
}
```

When the robot runs off the *end* of a line at a 90° corner, the last valid error is near 0 (it was tracking fine). So the robot drives straight into open space and never turns. It only turns when it happens to leave the line with a big error, i.e. by accident. On your arena the sensor geometry made it leave with a large error; on the hidden arena it leaves with a small one. That is exactly "stayed on the lines but did not get there in time."

It also stops on **any** 5-white reading after arming, and arms on `whiteCount 1..3` for 250 ms — which the start box's black triangle can satisfy immediately.

**Version 2** — correct strategy (count 2 right turns, then end box), but:
- `rightBranch` is a hard-coded raw pattern (`raw[2],raw[3],raw[4] >= 550`, `raw[0] < 350`). Different arena lighting/reflectivity → the pattern never matches → corner is never detected, robot drives past it.
- `KD = 0.065` with `KP = 0.095` is heavily over-damped → the slow run you saw.
- Same hard-coded `CAL_MIN/CAL_MAX/WHITE_THRESH` as v1 — this is the other half of the "works on my arena" problem.

Both versions assume raw ADC values are comparable across arenas. They are not.

## Key insight for this task

The road is fixed: up, right, right, down. The new road after each turn runs **parallel to the sensor array**, so at a corner the array sees white across 4–5 sensors. A wide-white reading is therefore a *reliable, geometry-based* corner detector — no magic raw thresholds, no right/left guessing. Combined with a per-sensor adaptive calibration, it becomes arena-independent.

## The code

```cpp
/*
 * eLSI-Sprint-2 | Task 2A: Line following with PID
 *
 * Route: START box -> up the left road -> 90 deg right -> along the top
 *        road -> 90 deg right -> down the right road -> END box.
 *
 * Strategy
 *   1. Adaptive per-sensor calibration (min/max tracking) so the same code
 *      works on any arena lighting / reflectivity.
 *   2. Start in START mode: drive straight out of the white START box until
 *      a single narrow line is locked on.  Nothing else is trusted there.
 *   3. FOLLOW: PID on the weighted line position, base speed reduced with error.
 *   4. Corner: at a 90 deg corner the new road lies ALONG the sensor array, so
 *      4+ sensors go white at once.  That is the corner trigger (route fixed,
 *      so every corner is a right turn).  Line-loss with a small error is the
 *      fallback trigger.  Pivot right until a narrow centred line is re-locked.
 *   5. After 2 completed corners, a wide-white reading is the END box:
 *      drive in until all 5 sensors are white, then a short push, then stop.
 */

#include <Arduino.h>

// ---------------- Pins ----------------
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

// ---------------- Tunables ----------------
#define DEBUG_SERIAL 0

const int BASE_SPEED        = 200;   // cruise PWM
const int MIN_CORNER_SPEED  = 50;    // base speed at full-scale error
const int START_SPEED       = 120;   // leaving the START box
const int PIVOT_SPEED       = 150;   // pivot at a corner
const int SEARCH_SPEED      = 140;   // pivot to recover a lost line
const int END_DRIVE_SPEED   = 120;   // driving into the END box

const float KP = 0.095f;
const float KI = 0.000f;
const float KD = 0.014f;             // v1 value: fast, stable

const int CORNERS_BEFORE_END = 2;    // the route has exactly two 90 deg turns

// Normalised (0..1000) sensor levels
const int NOISE_FLOOR  = 60;         // below this a sensor counts as black
const int WHITE_LEVEL  = 700;        // above this a sensor counts as white
const int LINE_LEVEL   = 350;        // enough signal to call it "on a line"

// Timing
const unsigned long CORNER_MIN_MS      = 110;   // pivot at least this long
const unsigned long CORNER_TIMEOUT_MS  = 2200;  // give up pivoting after this
const unsigned long CORNER_COOLDOWN_MS = 350;   // ignore wide-white right after a turn
const unsigned long LOST_STRAIGHT_MS   = 90;    // straight grace before pivoting
const unsigned long START_FALLBACK_MS  = 3000;  // arm anyway after this
const unsigned long END_PUSH_MS        = 180;   // final push once fully inside
const unsigned long END_TIMEOUT_MS     = 1500;  // safety

const uint8_t WIDE_SAMPLES    = 3;    // consecutive wide-white reads = corner
const uint8_t CENTRED_SAMPLES = 4;    // consecutive centred reads = line locked
const uint8_t END_SAMPLES     = 3;

// ---------------- State ----------------
enum RunMode { START_RUN, FOLLOW, PIVOT_RIGHT, PIVOT_LEFT, ENTER_END };
RunMode mode = START_RUN;

int calMin[5] = {169, 169, 169, 169, 169};
int calMax[5] = {950, 950, 950, 950, 950};

float lastError  = 0.0f;
float filtDeriv  = 0.0f;
float integral   = 0.0f;

bool     sawAllDark     = false;
uint8_t  lineLockCount  = 0;
uint8_t  wideSamples    = 0;
uint8_t  centredSamples = 0;
uint8_t  endSamples     = 0;
int      completedCorners = 0;

unsigned long programStartMs     = 0;
unsigned long pivotStartMs       = 0;
unsigned long lostStartMs        = 0;
unsigned long cooldownUntilMs    = 0;
unsigned long endStartMs         = 0;
unsigned long endInsideMs        = 0;
unsigned long lastLoopUs         = 0;
unsigned long lastPrintMs        = 0;

// ---------------- Motors ----------------
void setMotorLeft(int speed){
  speed = constrain(speed, -255, 255);
  if(speed > 0){ digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); analogWrite(PWMA, speed); }
  else if(speed < 0){ digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); analogWrite(PWMA, -speed); }
  else { digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); analogWrite(PWMA, 0); }
}

void setMotorRight(int speed){
  speed = constrain(speed, -255, 255);
  if(speed > 0){ digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); analogWrite(PWMB, speed); }
  else if(speed < 0){ digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); analogWrite(PWMB, -speed); }
  else { digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW); analogWrite(PWMB, 0); }
}

void setMotors(int l, int r){ setMotorLeft(l); setMotorRight(r); }

void stopForever(){
  setMotors(0, 0);
  while(true){ delay(100); }
}

// ---------------- TLC1543 ----------------
void readLineSensor(uint16_t values[5]){
  for(uint8_t step = 0; step < 6; step++){
    uint8_t nextCh = (step < 5) ? step : 0;
    uint16_t result = 0;

    digitalWrite(ADC_CS, LOW);
    for(uint8_t bit = 0; bit < 10; bit++){
      if(bit < 4) digitalWrite(ADC_ADDR, (nextCh >> (3 - bit)) & 0x01);
      else        digitalWrite(ADC_ADDR, LOW);

      result = (result << 1) | (digitalRead(ADC_DOUT) ? 1 : 0);

      digitalWrite(ADC_CLK, HIGH);
      digitalWrite(ADC_CLK, LOW);
    }
    digitalWrite(ADC_CS, HIGH);
    delayMicroseconds(25);

    if(step > 0) values[step - 1] = result;
  }
}

void setup(){
  pinMode(PWMA, OUTPUT); pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT); pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);

  pinMode(ADC_CS,   OUTPUT);
  pinMode(ADC_ADDR, OUTPUT);
  pinMode(ADC_CLK,  OUTPUT);
  pinMode(ADC_DOUT, INPUT);

  digitalWrite(ADC_CS,   HIGH);
  digitalWrite(ADC_CLK,  LOW);
  digitalWrite(ADC_ADDR, LOW);

  setMotors(0, 0);

#if DEBUG_SERIAL
  Serial.begin(115200);
#endif

  programStartMs = millis();
  lastLoopUs     = micros();
}

// ---------------- Main loop ----------------
void loop(){
  unsigned long nowUs = micros();
  float dt = (nowUs - lastLoopUs) * 1.0e-6f;
  lastLoopUs = nowUs;
  if(dt < 0.001f) dt = 0.001f;
  if(dt > 0.050f) dt = 0.050f;

  // ---- read + adaptive calibration ----
  uint16_t raw[5];
  readLineSensor(raw);

  int cal[5];
  int whiteCount = 0;
  long weightedSum = 0;
  long sum = 0;

  for(int i = 0; i < 5; i++){
    // Track the observed range.  The window only ever widens, so it is
    // stable, and it adapts to whatever black/white levels this arena has.
    if((int)raw[i] < calMin[i]) calMin[i] = (int)raw[i];
    if((int)raw[i] > calMax[i]) calMax[i] = (int)raw[i];

    int span = calMax[i] - calMin[i];
    if(span < 300) span = 300;               // never amplify pure noise

    int c = ((int)raw[i] - calMin[i]) * 1000 / span;
    c = constrain(c, 0, 1000);
    if(c < NOISE_FLOOR) c = 0;
    cal[i] = c;

    if(c >= WHITE_LEVEL) whiteCount++;
    weightedSum += (long)c * (i * 1000L);
    sum += c;
  }

  float error = lastError;
  bool haveLine = (sum > 0);
  if(haveLine){
    error = (float)((int)(weightedSum / sum) - 2000);
  }

  bool wide     = (whiteCount >= 4);                 // corner / junction / box
  bool allWhite = (whiteCount == 5);
  bool narrow   = (whiteCount >= 1 && whiteCount <= 3);
  bool centred  = haveLine && narrow && fabsf(error) < 300.0f;

  unsigned long nowMs = millis();

  // ================= START: leave the white START box =================
  if(mode == START_RUN){
    setMotors(START_SPEED, START_SPEED);

    if(whiteCount == 0) sawAllDark = true;   // we are outside the box

    // Arm only on a genuinely narrow, centred line.  Requiring an all-dark
    // sighting first stops the box's black triangle from arming us early.
    if(sawAllDark && centred){
      if(lineLockCount < 20) lineLockCount++;
    }else{
      lineLockCount = 0;
    }

    bool fallback = (nowMs - programStartMs > START_FALLBACK_MS);

    if(lineLockCount >= 8 || (fallback && haveLine)){
      mode = FOLLOW;
      lastError = error;
      filtDeriv = 0.0f;
      integral  = 0.0f;
      wideSamples = 0;
      lostStartMs = 0;
#if DEBUG_SERIAL
      Serial.println(F("armed"));
#endif
    }

    lastError = error;
    delay(1);
    return;
  }

  // ================= ENTER_END =================
  if(mode == ENTER_END){
    setMotors(END_DRIVE_SPEED, END_DRIVE_SPEED);

    if(allWhite){
      if(endSamples < 20) endSamples++;
      if(endSamples >= END_SAMPLES && endInsideMs == 0) endInsideMs = nowMs;
    }else{
      endSamples = 0;
    }

    if((endInsideMs != 0 && nowMs - endInsideMs >= END_PUSH_MS) ||
       (nowMs - endStartMs >= END_TIMEOUT_MS)){
#if DEBUG_SERIAL
      Serial.println(F("END"));
#endif
      stopForever();
    }

    delay(1);
    return;
  }

  // ================= PIVOT (corner or recovery) =================
  if(mode == PIVOT_RIGHT || mode == PIVOT_LEFT){
    if(mode == PIVOT_RIGHT) setMotors(PIVOT_SPEED, -PIVOT_SPEED);
    else                    setMotors(-SEARCH_SPEED, SEARCH_SPEED);

    unsigned long pivotMs = nowMs - pivotStartMs;

    if(pivotMs >= CORNER_MIN_MS){
      if(centred){
        if(centredSamples < 20) centredSamples++;
      }else{
        centredSamples = 0;
      }

      if(centredSamples >= CENTRED_SAMPLES){
        // Only a real corner pivot is counted; a short drift-correction
        // pivot (PIVOT_LEFT, or a very quick re-lock) is not.
        if(mode == PIVOT_RIGHT && pivotMs >= CORNER_MIN_MS + 60){
          if(completedCorners < 10) completedCorners++;
        }
        mode = FOLLOW;
        wideSamples = 0;
        centredSamples = 0;
        lostStartMs = 0;
        cooldownUntilMs = nowMs + CORNER_COOLDOWN_MS;
        lastError = error;
        filtDeriv = 0.0f;
        integral  = 0.0f;
        delay(1);
        return;
      }
    }

    if(pivotMs >= CORNER_TIMEOUT_MS){
      // Should not happen; fall back to following rather than freezing.
      mode = FOLLOW;
      wideSamples = 0;
      centredSamples = 0;
      lostStartMs = 0;
      cooldownUntilMs = nowMs + CORNER_COOLDOWN_MS;
      lastError = 2000.0f;
    }

    delay(1);
    return;
  }

  // ================= FOLLOW =================

  // --- corner / end detection: wide white across the array ---
  if(wide && nowMs >= cooldownUntilMs){
    if(wideSamples < 20) wideSamples++;
  }else{
    wideSamples = 0;
  }

  if(wideSamples >= WIDE_SAMPLES){
    wideSamples = 0;

    if(completedCorners >= CORNERS_BEFORE_END){
      mode = ENTER_END;
      endStartMs  = nowMs;
      endSamples  = 0;
      endInsideMs = 0;
      setMotors(END_DRIVE_SPEED, END_DRIVE_SPEED);
      delay(1);
      return;
    }else{
      mode = PIVOT_RIGHT;
      pivotStartMs   = nowMs;
      centredSamples = 0;
      integral  = 0.0f;
      filtDeriv = 0.0f;
      lastError = 2000.0f;
      setMotors(PIVOT_SPEED, -PIVOT_SPEED);
      delay(1);
      return;
    }
  }

  int leftSpeed  = 0;
  int rightSpeed = 0;

  if(!haveLine){
    // ---- line lost ----
    integral  = 0.0f;
    filtDeriv = 0.0f;
    if(lostStartMs == 0) lostStartMs = nowMs;
    unsigned long lostMs = nowMs - lostStartMs;

    if(lastError > 250.0f){
      // line was off to the right -> swing right
      mode = PIVOT_RIGHT;
      pivotStartMs = nowMs; centredSamples = 0;
      setMotors(SEARCH_SPEED, -SEARCH_SPEED);
      delay(1); return;
    }else if(lastError < -250.0f){
      mode = PIVOT_LEFT;
      pivotStartMs = nowMs; centredSamples = 0;
      setMotors(-SEARCH_SPEED, SEARCH_SPEED);
      delay(1); return;
    }else if(lostMs < LOST_STRAIGHT_MS){
      // small error: it may just be a gap, keep going briefly
      leftSpeed = rightSpeed = START_SPEED;
    }else{
      // small error and still lost -> this is the end of a road = a corner.
      // The route only ever turns right, so pivot right.  (This is the bug
      // that killed v1: it drove straight here forever.)
      mode = PIVOT_RIGHT;
      pivotStartMs = nowMs; centredSamples = 0;
      setMotors(PIVOT_SPEED, -PIVOT_SPEED);
      delay(1); return;
    }
  }else{
    // ---- PID ----
    lostStartMs = 0;

    integral = constrain(integral + error * dt, -500.0f, 500.0f);

    float rawDeriv = (error - lastError) / dt;
    filtDeriv = 0.70f * filtDeriv + 0.30f * rawDeriv;

    float correction = KP * error + KI * integral + KD * filtDeriv;

    float errRatio = fabsf(error) / 2000.0f;
    int dynamicBase = BASE_SPEED - (int)((BASE_SPEED - MIN_CORNER_SPEED) * errRatio * errRatio);

    leftSpeed  = dynamicBase + (int)correction;
    rightSpeed = dynamicBase - (int)correction;

    lastError = error;
  }

  setMotors(leftSpeed, rightSpeed);

#if DEBUG_SERIAL
  if(nowMs - lastPrintMs >= 200){
    lastPrintMs = nowMs;
    Serial.print(F("raw: "));
    for(int i = 0; i < 5; i++){ Serial.print(raw[i]); Serial.print(' '); }
    Serial.print(F("| cal: "));
    for(int i = 0; i < 5; i++){ Serial.print(cal[i]); Serial.print(' '); }
    Serial.print(F("| w=")); Serial.print(whiteCount);
    Serial.print(F(" err=")); Serial.print((int)error);
    Serial.print(F(" corners=")); Serial.print(completedCorners);
    Serial.print(F(" mode=")); Serial.println((int)mode);
  }
#endif

  delay(1);
}
```

## Why this should survive a different arena

1. **No fixed ADC thresholds anywhere.** `calMin[]`/`calMax[]` start from your arena's numbers but *widen* as soon as the hidden arena shows a darker black or a brighter white. White/black decisions are made on the 0–1000 normalised value, so lighting and reflectivity differences disappear. The `span < 300` floor prevents noise amplification if a sensor never sees both surfaces.

2. **The corner detector is geometric, not value-based.** At a 90° corner the new road lies along the sensor bar, so ≥4 sensors go white regardless of absolute readings. v2's `raw[2..4] >= 550` pattern depended on exact values and died on the hidden arena.

3. **Line loss is no longer a dead end.** Small-error loss → 90 ms straight (covers a genuine gap), then pivot right. Large-error loss → pivot toward the last known side. v1 drove straight forever.

4. **Corner counting is guarded.** A pivot only counts if it lasted long enough to be a real 90° turn, and there is a 350 ms cooldown after each turn so the same corner can't be counted twice and eat into `CORNERS_BEFORE_END`.

5. **End detection is route-aware.** Wide-white is only treated as the END box *after* two completed corners, and the robot drives until all 5 sensors are white plus a short push, so the centre is genuinely inside — not a fixed blind 220 ms that may be too short or too long on a different arena size.

6. **Start arming needs an all-dark sighting first**, so the black triangle inside the START box cannot arm the run early (v1 armed in 250 ms on any 1–3 white pattern).

## If you still need to tune

- Robot turns too wide / overshoots the corner → raise `PIVOT_SPEED` to 170 or lower `CORNER_MIN_MS` to 90.
- Robot oscillates on straights → `KD` 0.014 → 0.020.
- Time-out on the hidden arena → `BASE_SPEED` 200 → 215, `MIN_CORNER_SPEED` 50 → 60.
- If the hidden arena genuinely has a left turn (the brief says two rights, so it should not), change that pivot to `PIVOT_LEFT` and count it — the state machine already supports it.
