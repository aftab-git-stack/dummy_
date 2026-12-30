## Short answer: no, not as written

Two things in the current sketch are hard‑coded against your new route:

1. `CORNERS_BEFORE_END = 2` — your route now has **three** 90° turns (R, R, L). The END box would be detected on the **left turn**, so the robot would drive into that corner and stop.
2. Every corner pivot is `PIVOT_RIGHT`. The left turn would pivot right, spin ~270° or never re‑lock, and hit `CORNER_TIMEOUT_MS`.

Also `completedCorners` is only incremented in `mode == PIVOT_RIGHT`, so a left corner would never be counted even if it pivoted correctly.

Note that the wide‑white trigger itself is direction‑blind: at a 90° corner the new road lies *along* the array, so you get 4+ white sensors for both left and right. **You cannot tell the direction from the sensors** — it has to come from a fixed route sequence (which is fine, the route is fixed).

---

## Minimal patch

### 1. Add a turn sequence (near the other tunables)

```cpp
enum TurnDir { TURN_RIGHT, TURN_LEFT };

// Route: right, right, LEFT, then a gentle right curve into the END box
const TurnDir TURN_SEQUENCE[] = { TURN_RIGHT, TURN_RIGHT, TURN_LEFT };
const int CORNERS_BEFORE_END = 3;   // was 2
```

### 2. Track whether the current pivot is a real corner

Add to the state block:

```cpp
bool pivotIsCorner = false;
```

### 3. Wide‑white corner trigger — pick the direction from the sequence

Replace the `else` branch of the wide‑white handler:

```cpp
}else{
    TurnDir dir = TURN_SEQUENCE[completedCorners < CORNERS_BEFORE_END
                                ? completedCorners : CORNERS_BEFORE_END - 1];
    mode = (dir == TURN_RIGHT) ? PIVOT_RIGHT : PIVOT_LEFT;
    pivotIsCorner   = true;
    pivotStartMs    = nowMs;
    centredSamples  = 0;
    integral  = 0.0f;
    filtDeriv = 0.0f;
    lastError = (dir == TURN_RIGHT) ? 2000.0f : -2000.0f;
    setMotors(PIVOT_SPEED, -PIVOT_SPEED);   // direction fixed on next loop
    delay(1);
    return;
}
```

### 4. Pivot handler — symmetric speeds and count *both* directions

```cpp
if(mode == PIVOT_RIGHT || mode == PIVOT_LEFT){
    if(mode == PIVOT_RIGHT) setMotors( PIVOT_SPEED, -PIVOT_SPEED);
    else                    setMotors(-PIVOT_SPEED,  PIVOT_SPEED);   // was SEARCH_SPEED

    unsigned long pivotMs = nowMs - pivotStartMs;

    if(pivotMs >= CORNER_MIN_MS){
      if(centred){ if(centredSamples < 20) centredSamples++; }
      else        { centredSamples = 0; }

      if(centredSamples >= CENTRED_SAMPLES){
        // count a corner only for a deliberate corner pivot that
        // actually swung for a while (not a quick drift re-lock)
        if(pivotIsCorner && pivotMs >= CORNER_MIN_MS + 60){
          if(completedCorners < 10) completedCorners++;
        }
        pivotIsCorner = false;
        mode = FOLLOW;
        wideSamples = 0; centredSamples = 0; lostStartMs = 0;
        cooldownUntilMs = nowMs + CORNER_COOLDOWN_MS;
        lastError = error; filtDeriv = 0.0f; integral = 0.0f;
        delay(1); return;
      }
    }
    // ...timeout branch unchanged, but add: pivotIsCorner = false;
}
```

### 5. Line‑lost recovery — do **not** consume the sequence

```cpp
if(lastError > 250.0f){
    mode = PIVOT_RIGHT; pivotIsCorner = false;
    pivotStartMs = nowMs; centredSamples = 0;
    setMotors(SEARCH_SPEED, -SEARCH_SPEED); delay(1); return;
}else if(lastError < -250.0f){
    mode = PIVOT_LEFT;  pivotIsCorner = false;
    pivotStartMs = nowMs; centredSamples = 0;
    setMotors(-SEARCH_SPEED, SEARCH_SPEED); delay(1); return;
}
```

And for the "small error, still lost = end of road" case, use the sequence too but mark it as a corner:

```cpp
}else{
    TurnDir dir = TURN_SEQUENCE[completedCorners < CORNERS_BEFORE_END
                                ? completedCorners : CORNERS_BEFORE_END - 1];
    mode = (dir == TURN_RIGHT) ? PIVOT_RIGHT : PIVOT_LEFT;
    pivotIsCorner  = true;
    pivotStartMs   = nowMs; centredSamples = 0;
    setMotors(PIVOT_SPEED, -PIVOT_SPEED); delay(1); return;
}
```

---

## Things to watch on this route

- **The gentle right curve before the END box** is handled purely by the PID. At `BASE_SPEED = 200` it may lose the line and fall into the "lost → pivot" path. If that happens it will burn a corner from the sequence (with the patch above, only if it uses the lost/small‑error branch). If it misbehaves, drop `BASE_SPEED` to ~170 for the final straight, or gate the lost‑small‑error corner branch behind a longer `LOST_STRAIGHT_MS`.
- **False re‑lock after a pivot.** `CORNER_MIN_MS = 110` is short; on a left pivot the *old* line sweeps across the array and can look "centred" briefly. If it locks early, raise `CORNER_MIN_MS` to ~180 and `CENTRED_SAMPLES` to 5.
- **The 4th wide event must be the END box.** With `CORNERS_BEFORE_END = 3` that's correct — but it means a missed corner anywhere earlier shifts everything by one, and the robot will treat the gentle curve / left turn as the end. Turn on `DEBUG_SERIAL` and confirm `corners=` increments 1, 2, 3 in the right places on a slow run before trusting it at full speed.
