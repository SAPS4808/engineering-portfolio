/*
  ME 360 - Project 2: Motor speed control
  ---------------------------------------
  Drives the cart TRAVEL_FT forward and back to the start line along the
  fastest velocity profile that keeps the bar standing:

      speed
        ^      ______________
        |     /              \          accelerate at MAX_ACCEL,
        |    /                \         cruise at CRUISE_RPM,
        |   /                  \        decelerate at MAX_DECEL
        +--------------------------> time

  (If a leg is too short to reach CRUISE_RPM, its top speed is lowered so
  that the eased corners below still fit, instead of a sharp triangle.)
  The way back has its own limits, MAX_ACCEL_BACK and MAX_DECEL_BACK.
  The corners where the cart starts braking and where it settles into cruise
  are rounded off (MAX_JERK), so the bar isn't jolted into wobbling.

  A proportional (P) speed controller reads the motor encoder every DT_MS
  and corrects the PWM so the wheel follows that profile:

      PWM = feedforward(target rpm + MOTOR_TAU_S * target accel)
            + KP * (target rpm - measured rpm)

  The feedforward term is the PWM that the motor test says you need for the
  target speed. The MOTOR_TAU_S part asks for a little extra speed while
  speeding up and a little less while slowing down, because the motor lags
  behind what it is told. Without it the cart reaches the end still rolling
  and the sudden stop rocks the bar. The P term makes up whatever the load,
  battery or floor changes. Braking uses the encoder distance (v^2 = 2*a*d),
  so the cart stops on the target distance even if the speed was a little off.
  Each leg begins with a soft start (see softStart()) so the cart doesn't
  lurch when the motor breaks free. If the wheel stops short of the target,
  it soft-starts again from there instead of sitting and buzzing.

  Wiring (class kit: Arduino UNO + L298N + 12 V gear motor with encoder)
    Encoder A -> pin 2        Encoder B -> pin 3
    L298N IN1 -> pin 5        L298N IN2 -> pin 6
    Leave the L298N ENA jumper ON; speed is set by PWM on IN1 / IN2.

  Modes (set MODE below, then upload):
    1 = Encoder check. Motor stays off. Turn the wheel the MOTOR DRIVES
        exactly one turn by hand and read COUNTS_PER_REV off the Serial
        Monitor. If that wheel can't be turned by hand, use MODE 4 instead.
    2 = Motor test. WHEELS OFF THE GROUND. Steps the PWM from 0 to 255,
        prints the wheel speed at each step, then prints the values to copy
        into PWM_START, RPM_AT_255 and MOTOR_TAU_S. Takes about 40 s.
    3 = Run. Waits START_DELAY_MS (5 s), then goes out and back once.
        Press the Arduino's RESET button to run again.
    4 = Roll test. Cart on the floor: drives slowly forward for 3 s, you
        measure how far it went, and it tells you COUNTS_PER_REV.

  Serial Monitor: 115200 baud.
*/

// ============================== SETTINGS ==============================

const int MODE = 3;   // 1 = encoder check, 2 = motor test (wheels off the ground), 3 = run,
                      // 4 = roll test (on the floor, gives COUNTS_PER_REV)

// ---- Demo day: one-way distance in feet (5 to 10). Change and re-upload.
const float TRAVEL_FT = 10.0;

// ---- Your cart
const float WHEEL_DIA_IN = 3.42;   // wheel diameter WITH the O-ring on
const float MAX_ACCEL    = 0.75;    // ft/s^2 while speeding up on the way OUT. A 1" x 1" x 12"
                                   // bar tips at g*(0.5/6) = 2.68, but a bar that is already
                                   // rocking or leaning tips at much less, so keep a big margin.
const float MAX_DECEL    = 0.525;    // ft/s^2 while slowing down on the way OUT. Braking is harder
                                   // on the bar than speeding up (gear backlash clunks as the
                                   // motor goes from pushing to holding back), so it gets its
                                   // own, lower limit. Bar falls at the stop: lower it by 0.2.
const float MAX_ACCEL_BACK = 0.6;  // the same two limits for the way BACK. The bar can be less
const float MAX_DECEL_BACK = 0.375;  // steady going backward (deck or bar leaning back, motor or
                                   // belt rougher in reverse), so the return gets its own. Set
                                   // them equal to MAX_ACCEL / MAX_DECEL for the same both ways.
                                   // Each 0.1 lower costs roughly 0.1-0.4 s per leg.
const float MAX_JERK     = 2.0;    // ft/s^3: how fast the acceleration itself may change.
                                   // Braking eases in over ~0.4 s instead of switching on at
                                   // once, and the speed-up eases into cruise the same way.
                                   // A sudden change sets the bar wobbling even when the
                                   // acceleration is small. Costs under 0.01 s per leg.
const float CRUISE_RPM   = 150.0;  // top wheel speed in the profile. Keep it 10-15% under
                                   // RPM_AT_255 so the controller has room to push
                                   // (MODE 2: 174 rpm at full PWM, wheels in the air; the
                                   // floor takes a bit more).

// ---- Motor and encoder (fill in from MODE 1 and MODE 2)
const float COUNTS_PER_REV = 1099.0;// counts per wheel turn, from MODE 4: 15386 / 14 in moved
                                    // (this sketch counts every edge of both A and B: 4x what
                                    // a rising-edge-only count gives)
const int   ENCODER_DIR    = 1;     // set to -1 if MODE 2 prints negative RPM
const int   PWM_START      = 80;    // PWM that just keeps the wheel turning. MODE 2 printed 67
                                    // (wheels in the air), but on the floor the cart crawled at
                                    // only 1-2 rpm at PWM 82-88. Too low and the cart dies just
                                    // before the target, a jolt that tips the bar; too high and
                                    // it reaches the end too fast. Change it in steps of 5.
const float RPM_AT_255     = 174.0; // wheel speed at full PWM, as MODE 2 prints it
const float MOTOR_TAU_S    = 0.017; // lag compensation, seconds, as MODE 2 prints it (half
                                    // the motor's 63% rise time). Too big over-drives the
                                    // start of each leg; 0 turns it off.

// ---- Controller
const float KP              = 0.8;  // PWM added per rpm of speed error. 0.5-1.0 works;
                                    // much higher makes the PWM jumpy and rocks the bar.
const float KI_SLOW         = 10.0; // final-approach push: PWM added per second for each rpm
                                    // the wheel is slower than the target. In the last ~2 in
                                    // the feedforward asks for 85-105 PWM, where the floor
                                    // barely turns the wheel (worse going back), so the cart
                                    // stuck short and the stall restart lurched it free.
                                    // This builds the push up gently instead. 0 turns it off.
const float SLOW_RPM        = 30.0; // the push works only when the target is below this (~3 in out)
const float SLOW_PUSH_MAX   = 40.0; // most PWM it may add
const bool  USE_FEEDFORWARD = true; // false = pure P (needs a much bigger KP, runs slow)
const unsigned long DT_MS   = 5;    // control period: 200 times a second, so the PWM
                                    // rises smoothly instead of in steps that shake the bar
const int   SPEED_TICKS     = 16;   // speed is measured over this many periods (80 ms)
const int   SOFT_START_MS   = 4;    // soft start: raise the PWM by 1 every this many ms
const float STOP_TOL_FT     = 0.003;// done when within this of the target (about 1/32 in)
const float CREEP_FTPS      = 0.08; // slowest speed while closing in, so it can't stall short
const float LEG_CRUISE_FT   = 0.3;  // shortest cruise kept between speeding up and braking.
                                    // A leg too short for full cruise gets a lower top speed
                                    // instead, so both corners stay eased (see MAX_JERK).
const unsigned long TURN_PAUSE_MS  = 500;  // stop at the far end before coming back. Braking
                                           // and the start back both push the bar the same
                                           // way, so it needs time to stop rocking in between
                                           // (0.1 s was too short: it fell as the cart reversed)
const unsigned long START_DELAY_MS = 5000; // time after RESET to set the bar down and let it
                                           // stop wobbling (not part of the timed run)
const bool  PRINT_LOG       = true; // one CSV line every 20 ms (paste into Excel)

// ======================================================================

const int ENC_A = 2;
const int ENC_B = 3;
const int IN1   = 5;   // PWM here drives the cart forward
const int IN2   = 6;   // PWM here drives the cart backward
const int STALL_PWM = 120;   // PWM at which the wheel must clearly turn (stall watch)
const float CLOSE_ENOUGH_FT = 0.08;  // stalled this close (~1 in) to the target: done. Closer
                                     // than that would mean a restart, which jolts the bar
                                     // right as it stops; the rules don't need the last inch.

volatile long encCount = 0;
int stallRestarts = 0;       // times the wheel stopped short and had to be restarted

// Per-leg numbers for the summary at the end of a run (index = leg number).
float legTopFtps[3];         // top speed, ft/s
float legHardestUp[3];       // hardest speed-up, ft/s^2
float legHardestDown[3];     // hardest slow-down, ft/s^2 (negative)
float legDownAtIn[3];        // ...and how far before the target it happened, in
float legStopFtps[3];        // speed when the leg ended, ft/s
float legMaxPush[3];         // most final-approach push used, PWM

float wheelCircFt;     // distance the cart moves per wheel turn
float countsPerFt;
float vCruiseFtps;
float legAccel;        // MAX_ACCEL or MAX_ACCEL_BACK, for the leg being driven
float legDecel;        // MAX_DECEL or MAX_DECEL_BACK
float vLegFtps;        // top speed for the leg being driven (cruise, or lower if the leg is short)
float rampEaseS;      // time over which the speed-up eases into cruise
float brakeEaseFt;     // distance over which braking eases in
float brakeFullFt;     // distance from the target where full braking starts
float vBackFtps;       // planned top speed on the way back, for the printouts
unsigned long runStartMs;

// ---------------------------- Encoder ---------------------------------
// Both channels interrupt on every edge. Comparing A with B on each edge
// gives the direction, and 4 counts per encoder line.

void onEdgeA() {
  if (digitalRead(ENC_A) == digitalRead(ENC_B)) encCount++;
  else encCount--;
}

void onEdgeB() {
  if (digitalRead(ENC_A) != digitalRead(ENC_B)) encCount++;
  else encCount--;
}

long readCount() {
  noInterrupts();            // a long is 4 bytes; don't let an interrupt change it mid-copy
  long c = encCount;
  interrupts();
  return c * ENCODER_DIR;
}

void zeroCount() {
  noInterrupts();
  encCount = 0;
  interrupts();
}

// ----------------------------- Motor ----------------------------------

// pwm from -255 (full backward) to +255 (full forward)
void setMotor(int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) {
    analogWrite(IN2, 0);
    analogWrite(IN1, pwm);
  } else {
    analogWrite(IN1, 0);
    analogWrite(IN2, -pwm);
  }
}

// Both inputs high shorts the motor through the L298N: it stops fast and holds.
void brakeMotor() {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, HIGH);
}

// Both inputs low lets the motor spin freely.
void coastMotor() {
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
}

// The PWM the motor test says is needed to hold a given speed.
float feedforwardPwm(float rpm) {
  if (!USE_FEEDFORWARD || rpm <= 0) return 0;
  return PWM_START + rpm * (255.0 - PWM_START) / RPM_AT_255;
}

// --------------------------- Velocity profile -------------------------

// Works out the easing (see MAX_JERK) for a leg whose top speed is v.
void setEasing(float v) {
  vLegFtps = v;
  rampEaseS = min(legAccel / MAX_JERK, v / legAccel);
  brakeEaseFt = v * legDecel / MAX_JERK;
  brakeFullFt = (v * v - legDecel * brakeEaseFt) / (2.0 * legDecel);
  if (brakeFullFt < 0) brakeFullFt = 0;
}

// Distance the eased speed-up to v plus the eased braking from v take.
float upAndDownFt(float v) {
  setEasing(v);
  float e = rampEaseS;
  float upFt = v * v / (2.0 * legAccel) + v * e / 2.0 - legAccel * e * e / 24.0;
  float downFt = brakeFullFt + brakeEaseFt;
  return upFt + downFt;
}

// Picks the speed-up and braking limits for a leg (dir +1 = out, -1 = back)
// and its top speed, then works out the easing (see MAX_JERK). The speed-up
// eases off over legAccel/MAX_JERK seconds. Braking eases in over the
// distance the cart covers at top speed while the deceleration builds up at
// MAX_JERK; full braking takes over brakeFullFt from the target, which makes
// the eased part start exactly at top speed.
//
// If the leg is too short to reach cruise with these limits (the way back,
// with its gentler limits, is), the top speed is lowered until speed-up,
// LEG_CRUISE_FT of cruise and braking just fit. Without this, the speed-up
// ran straight into the braking curve and the target acceleration flipped
// from +legAccel to -legDecel in one tick, which jolted the bar at the same
// spot on every run.
void setLegLimits(int dir, float distFt) {
  legAccel = (dir > 0) ? MAX_ACCEL : MAX_ACCEL_BACK;
  legDecel = (dir > 0) ? MAX_DECEL : MAX_DECEL_BACK;
  float fitFt = distFt - LEG_CRUISE_FT;
  if (upAndDownFt(vCruiseFtps) <= fitFt) return;       // cruise fits: done
  float lo = 0, hi = vCruiseFtps;                      // otherwise: largest v that fits
  for (int i = 0; i < 30; i++) {
    float mid = (lo + hi) / 2.0;
    if (upAndDownFt(mid) <= fitFt) lo = mid; else hi = mid;
  }
  setEasing(lo);
}

// Speed t seconds into a leg while speeding up: legAccel, then easing off
// over rampEaseS so the cart settles into cruise without a jolt.
float rampSpeed(float t, float &accel) {
  float t1 = vLegFtps / legAccel - rampEaseS / 2.0;     // easing off starts here
  if (t <= t1) {
    accel = legAccel;
    return legAccel * t;
  }
  float s = t - t1;
  if (s >= rampEaseS) {
    accel = 0;
    return vLegFtps;                                    // cruise
  }
  accel = legAccel * (1.0 - s / rampEaseS);
  return legAccel * (t1 + s - s * s / (2.0 * rampEaseS));
}

// Speed from which the cart can still stop on the target, remainingFt away.
// Within brakeFullFt it brakes at legDecel (v^2 = 2*a*d). Further out the
// braking eases in over brakeEaseFt, from nothing at cruise speed to the
// full legDecel, so it doesn't start with a jolt.
float brakeSpeed(float d, float &accel) {
  if (d <= brakeFullFt) {
    accel = -legDecel;
    return sqrt(2.0 * legDecel * (d > 0 ? d : 0));
  }
  float x = d - brakeFullFt;
  if (x >= brakeEaseFt) {
    accel = 0;
    return sqrt(2.0 * legDecel * brakeFullFt + legDecel * brakeEaseFt);
  }
  accel = -legDecel * (1.0 - x / brakeEaseFt);
  return sqrt(2.0 * legDecel * (brakeFullFt + x - x * x / (2.0 * brakeEaseFt)));
}

// Target speed (ft/s) t seconds into a leg with remainingFt still to go:
// the lower of the speed-up/cruise speed and the braking speed. The target
// acceleration of whichever wins goes into accel (ft/s^2).
float targetSpeed(float t, float remainingFt, float &accel) {
  float v = rampSpeed(t, accel);                        // speed up, cruise

  float aStop;
  float vStop = brakeSpeed(remainingFt, aStop);         // slow down
  if (vStop < CREEP_FTPS) { vStop = CREEP_FTPS; aStop = 0; }  // last bit: creep in
  if (vStop < v) { v = vStop; accel = aStop; }
  return v;
}

// Runs one leg of the profile in 2 ms steps, with no controller lag, for the
// ideal leg time. Also gives how long the speed-up lasts and where braking
// begins (distance before the target).
float simulateLeg(float &upS, float &upFt, float &brakeFt) {
  const float dt = 0.002;
  float t = 0, pos = 0, a;
  upS = upFt = brakeFt = -1;
  while (TRAVEL_FT - pos > STOP_TOL_FT && t < 60) {
    float v = targetSpeed(t, TRAVEL_FT - pos, a);
    if (upS < 0 && a <= 0) { upS = t; upFt = pos; }
    if (brakeFt < 0 && a < 0) brakeFt = TRAVEL_FT - pos;
    pos += v * dt;
    t += dt;
  }
  return t;
}

// ------------------------------- One leg ------------------------------

void logLine(int leg, float rpmRef, float rpmMeas, int pwm, long count) {
  Serial.print((millis() - runStartMs) / 1000.0, 2); Serial.print(',');
  Serial.print(leg);                                 Serial.print(',');
  Serial.print(rpmRef, 1);                           Serial.print(',');
  Serial.print(rpmMeas, 1);                          Serial.print(',');
  Serial.print(pwm);                                 Serial.print(',');
  Serial.println(count / countsPerFt, 3);
}

// Drives from wherever the cart is to targetFt (measured from the start
// line) and brakes there. Returns false if it had to give up.
bool driveTo(float targetFt, int leg, float timeoutS) {
  long targetCount = (long)(targetFt * countsPerFt + 0.5);
  long count = readCount();
  int dir = (targetCount >= count) ? 1 : -1;            // +1 out, -1 back
  float startDistFt = dir * (targetCount - count) / countsPerFt;
  setLegLimits(dir, startDistFt);                       // this way's accel, braking, top speed
  float rpmCreep = CREEP_FTPS * 60.0 / wheelCircFt;

  // Ramp up from half of PWM_START, well below what moves the cart, so it
  // always breaks free gently even when the motor is warm or the battery
  // fresh and it takes less push than usual.
  if (!softStart(dir, leg, PWM_START / 2)) return false;
  count = readCount();

  long lastCount = count;
  int stillTicks = 0;                // ticks in a row with no encoder count
  int lastCmd = 0;                   // PWM sent on the previous tick
  int pushTicks = 0;                 // stall watch: ticks of hard push so far
  long pushStartCount = count;
  int tick = 0;
  int sampleTicks = 0;               // summary: speed sampled every SPEED_TICKS ticks
  float slowPush = 0;                // final-approach push, PWM (see KI_SLOW)
  float vSampleFtps = 0;
  unsigned long legStartUs = micros();
  unsigned long nextTickUs = legStartUs;

  // Speed is measured over the last SPEED_TICKS ticks, not just one: a single
  // encoder count more or less then barely changes the reading, so the P term
  // doesn't make the PWM (and the bar) jitter.
  long pastCount[SPEED_TICKS];
  unsigned long pastUs[SPEED_TICKS];
  for (int i = 0; i < SPEED_TICKS; i++) {
    pastCount[i] = count;
    pastUs[i] = legStartUs;
  }
  int oldest = 0;

  while (true) {
    nextTickUs += DT_MS * 1000UL;
    while ((long)(micros() - nextTickUs) < 0) { }      // wait for the next tick

    unsigned long nowUs = micros();
    count = readCount();
    long moved = count - lastCount;                    // counts since the last tick
    lastCount = count;

    float windowS = (nowUs - pastUs[oldest]) * 1e-6;
    float rpmMeas = dir * (count - pastCount[oldest]) / COUNTS_PER_REV * 60.0 / windowS;
    pastCount[oldest] = count;
    pastUs[oldest] = nowUs;
    oldest = (oldest + 1) % SPEED_TICKS;

    float t = (nowUs - legStartUs) * 1e-6;
    float remainingFt = dir * (targetCount - count) / countsPerFt;

    // For the summary: top speed, and how hard the cart sped up or slowed
    // down over each 80 ms (one full speed window, so samples don't overlap).
    float vFtps = rpmMeas * wheelCircFt / 60.0;
    if (vFtps > legTopFtps[leg]) legTopFtps[leg] = vFtps;
    if (++sampleTicks >= SPEED_TICKS) {
      float a = (vFtps - vSampleFtps) / (SPEED_TICKS * DT_MS * 0.001);
      if (a > legHardestUp[leg]) legHardestUp[leg] = a;
      if (a < legHardestDown[leg]) {
        legHardestDown[leg] = a;
        legDownAtIn[leg] = remainingFt * 12.0;
      }
      vSampleFtps = vFtps;
      sampleTicks = 0;
    }
    legStopFtps[leg] = vFtps;                          // the last one is the stop speed

    if (remainingFt <= STOP_TOL_FT) {                  // arrived
      reportLeg(leg, count, t, F("reached the target"));
      break;
    }

    // The wheel has stopped (no encoder count for 0.15 s) before the target.
    if (moved == 0) {
      if (++stillTicks >= (int)(150 / DT_MS)) {
        if (remainingFt < CLOSE_ENOUGH_FT) {           // within ~1 in: done
          reportLeg(leg, count, t, F("stopped just short (close enough)"));
          break;
        }
        // Further out: the floor needs more push than this PWM gives (PWM_START
        // too low for the floor). Ease the PWM up again from where it is until
        // the wheel turns, then carry on with the profile.
        Serial.print(F("Leg ")); Serial.print(leg); Serial.print(F(" stalled "));
        Serial.print(remainingFt * 12.0, 2); Serial.println(F(" in short of the target, restarting"));
        stallRestarts++;
        if (!softStart(dir, leg, max(lastCmd, PWM_START))) return false;
        stillTicks = 0;
        pushTicks = 0;
        lastCount = readCount();
        nextTickUs = micros();
        for (int i = 0; i < SPEED_TICKS; i++) {        // measure speed afresh from here
          pastCount[i] = lastCount;
          pastUs[i] = nextTickUs;
        }
        continue;
      }
    } else {
      stillTicks = 0;
    }

    if (remainingFt > startDistFt + 0.25) {            // moving the wrong way
      brakeMotor();
      reportLeg(leg, count, t, F("STOPPED: cart moved away from the target"));
      Serial.println(F("Flip ENCODER_DIR (or swap the encoder A/B wires)."));
      return false;
    }
    if (t > timeoutS) {
      brakeMotor();
      reportLeg(leg, count, t, F("STOPPED: took too long"));
      Serial.println(F("Check the encoder wiring and COUNTS_PER_REV."));
      return false;
    }

    float accelRef;
    float rpmRef = targetSpeed(t, remainingFt, accelRef) * 60.0 / wheelCircFt;
    float rpmLead = rpmRef + MOTOR_TAU_S * accelRef * 60.0 / wheelCircFt;
    if (rpmLead < rpmCreep) rpmLead = rpmCreep;   // never so low that it stalls short
    // Final approach: if the wheel is slower than the target, push a little
    // harder each tick (integral action, push only, capped), so the cart keeps
    // rolling into the target instead of sticking short of it.
    if (rpmRef < SLOW_RPM && accelRef <= 0) {         // braking end only, not the start
      slowPush += KI_SLOW * (rpmRef - rpmMeas) * DT_MS * 0.001;
      slowPush = constrain(slowPush, 0.0, SLOW_PUSH_MAX);
      if (slowPush > legMaxPush[leg]) legMaxPush[leg] = slowPush;
    }
    float pwm = feedforwardPwm(rpmLead) + KP * (rpmRef - rpmMeas) + slowPush;  // P + push
    int cmd = (int)constrain(pwm, -255.0, 255.0);
    setMotor(dir * cmd);
    lastCmd = cmd;

    if (PRINT_LOG && (tick++ % max(1UL, 20 / DT_MS)) == 0) {   // every 20 ms
      logLine(leg, rpmRef, rpmMeas, dir * cmd, count);
    }

    // Stall watch: half a second of hard push should turn the wheel a lot.
    // If it barely turned, something is holding the cart or the encoder
    // isn't counting. Stop instead of buzzing a stalled motor.
    if (cmd >= STALL_PWM) {
      if (pushTicks == 0) pushStartCount = count;
      if (++pushTicks >= (int)(500 / DT_MS)) {         // 0.5 s
        if (abs(count - pushStartCount) < COUNTS_PER_REV / 10) {
          brakeMotor();
          reportLeg(leg, count, t, F("STOPPED: motor pushing hard but the wheel isn't turning"));
          Serial.println(F("Something is holding the cart back (a USB or power cable pulled"));
          Serial.println(F("tight, a wall, wheels slipping), or the encoder isn't counting:"));
          Serial.println(F("check encoder A -> pin 2, B -> pin 3, encoder 5V and GND (MODE 1)."));
          return false;
        }
        pushTicks = 0;
      }
    } else {
      pushTicks = 0;
    }
  }

  brakeMotor();
  return true;
}

// Soft start. A gear motor needs more PWM to start turning than to keep
// turning. If the PWM just jumps up (or builds up while the cart is stuck),
// the cart lurches the moment it breaks free and knocks the bar over. So the
// PWM rises by 1 every SOFT_START_MS while the encoder is watched
// continuously, and the instant the wheel moves the PWM drops back to what
// keeps it creeping. The speed profile starts from there.
bool softStart(int dir, int leg, int fromPwm) {
  long startCount = readCount();
  int pwm = constrain(fromPwm, 0, 255);
  setMotor(dir * pwm);
  unsigned long t0 = millis();
  unsigned long lastStepMs = t0;
  unsigned long fullSinceMs = 0;

  while (abs(readCount() - startCount) < 2) {          // wheel hasn't moved yet
    if (millis() - lastStepMs >= (unsigned long)SOFT_START_MS) {
      lastStepMs += SOFT_START_MS;
      if (pwm < 255) {
        pwm++;
        setMotor(dir * pwm);
        if (pwm == 255) fullSinceMs = millis();
      } else if (millis() - fullSinceMs > 500) {
        brakeMotor();
        Serial.print(F("Leg ")); Serial.print(leg);
        Serial.println(F(" STOPPED: full PWM and the wheel never started turning."));
        Serial.println(F("Check the motor wiring, the 12 V supply and the encoder (MODE 1)."));
        return false;
      }
    }
  }

  float rpmCreep = CREEP_FTPS * 60.0 / wheelCircFt;
  if (USE_FEEDFORWARD) setMotor(dir * (int)feedforwardPwm(rpmCreep));   // just enough to creep

  Serial.print(F("Leg ")); Serial.print(leg); Serial.print(F(" started moving at PWM "));
  Serial.print(pwm); Serial.print(F(" after ")); Serial.print((millis() - t0) / 1000.0, 2);
  Serial.println(F(" s of soft start"));
  return true;
}

// One line saying how and where a leg ended.
void reportLeg(int leg, long count, float t, const __FlashStringHelper *how) {
  Serial.print(F("Leg ")); Serial.print(leg); Serial.print(F(" ")); Serial.print(how);
  Serial.print(F(" at ")); Serial.print(count / countsPerFt, 2);
  Serial.print(F(" ft from the start line, ")); Serial.print(t, 2); Serial.println(F(" s into the leg"));
}

// ------------------------------- Modes --------------------------------

void printPlan(float outS, float backS, float upS, float upFt, float brakeFt) {
  float vPeak = sqrt(2.0 * TRAVEL_FT / (1.0 / MAX_ACCEL + 1.0 / MAX_DECEL));

  Serial.println(F("------------ Run plan ------------"));
  Serial.print(F("One-way distance:  ")); Serial.print(TRAVEL_FT, 2); Serial.println(F(" ft"));
  Serial.print(F("Wheel:             ")); Serial.print(WHEEL_DIA_IN, 2); Serial.print(F(" in dia, "));
  Serial.print(wheelCircFt * 12.0, 2); Serial.println(F(" in per turn"));
  Serial.print(F("Encoder:           ")); Serial.print(countsPerFt, 0); Serial.println(F(" counts per ft"));
  Serial.print(F("Max acceleration:  out ")); Serial.print(MAX_ACCEL, 2); Serial.print(F(" / "));
  Serial.print(MAX_DECEL, 2); Serial.print(F(", back ")); Serial.print(MAX_ACCEL_BACK, 2);
  Serial.print(F(" / ")); Serial.print(MAX_DECEL_BACK, 2);
  Serial.println(F(" ft/s^2 (speeding up / slowing down)"));
  Serial.print(F("Cruise speed:      ")); Serial.print(vCruiseFtps, 2); Serial.print(F(" ft/s at "));
  Serial.print(CRUISE_RPM, 0); Serial.println(F(" rpm"));
  Serial.print(F("Top speed:         out ")); Serial.print(vLegFtps, 2);
  Serial.print(F(", back ")); Serial.print(vBackFtps, 2);
  Serial.println(F(" ft/s (lower than cruise if the leg is too short to reach it)"));

  Serial.print(F("Max jerk:          ")); Serial.print(MAX_JERK, 2);
  Serial.print(F(" ft/s^3 (braking eases in over ")); Serial.print(brakeEaseFt, 2);
  Serial.println(F(" ft going out)"));
  Serial.print(F("Profile going out: speeds up for ")); Serial.print(upS, 2);
  Serial.print(F(" s / ")); Serial.print(upFt, 2);
  Serial.print(F(" ft, starts braking ")); Serial.print(brakeFt, 2);
  Serial.println(F(" ft before the target"));

  Serial.print(F("Ideal time:        ")); Serial.print(outS, 2); Serial.print(F(" s out, "));
  Serial.print(backS, 2); Serial.print(F(" s back, "));
  Serial.print(outS + backS + TURN_PAUSE_MS / 1000.0, 2); Serial.println(F(" s out and back"));

  // Wheel size at which this trip just becomes a triangle: any bigger and the
  // acceleration limit, not the motor speed, sets the time.
  float bestDiaIn = vPeak / (CRUISE_RPM / 60.0) / PI * 12.0;
  Serial.print(F("Wheel for the acceleration-limited time at this distance: "));
  Serial.print(bestDiaIn, 2); Serial.println(F(" in"));

  if (CRUISE_RPM > 0.9 * RPM_AT_255) {
    Serial.println(F("WARNING: CRUISE_RPM is close to RPM_AT_255; little room to correct."));
  }
  Serial.println(F("----------------------------------"));
}

void runCycle() {
  float upS, upFt, brakeFt;
  setLegLimits(-1, TRAVEL_FT);
  float backS = simulateLeg(upS, upFt, brakeFt);        // ideal time back
  vBackFtps = vLegFtps;
  setLegLimits(1, TRAVEL_FT);
  float outS = simulateLeg(upS, upFt, brakeFt);         // ideal time out (profile printed)
  printPlan(outS, backS, upS, upFt, brakeFt);

  if (PWM_START == 35 && RPM_AT_255 == 240.0) {
    Serial.println(F("WARNING: PWM_START and RPM_AT_255 are still the placeholder values,"));
    Serial.println(F("so the speed control may be rough. Run MODE 2 (wheels off the ground)"));
    Serial.println(F("and copy in your own numbers."));
  }

  Serial.print(F("Starting in ")); Serial.print(START_DELAY_MS / 1000.0, 1);
  Serial.println(F(" s. Place the bar now."));
  delay(START_DELAY_MS);

  zeroCount();                                  // start line = 0
  if (PRINT_LOG) Serial.println(F("t_s,leg,ref_rpm,meas_rpm,pwm,pos_ft"));

  float timeoutS = 2.0 * max(outS, backS) + 3.0;
  runStartMs = millis();

  bool ok = driveTo(TRAVEL_FT, 1, timeoutS);    // out
  if (ok) {
    delay(TURN_PAUSE_MS);
    ok = driveTo(0.0, 2, timeoutS);             // back to the start line
  }
  float cycleS = (millis() - runStartMs) / 1000.0;

  delay(300);                                   // let it settle, then report
  Serial.println(F("----------------------------------"));
  if (ok) Serial.println(F("Done."));
  else    Serial.println(F("Run stopped early: see the STOPPED line above."));
  Serial.print(F("Cycle time:        ")); Serial.print(cycleS, 2); Serial.println(F(" s"));
  Serial.print(F("Ideal cycle time:  ")); Serial.print(outS + backS + TURN_PAUSE_MS / 1000.0, 2);
  Serial.println(F(" s"));
  Serial.print(F("Final position:    ")); Serial.print(readCount() / countsPerFt * 12.0, 2);
  Serial.println(F(" in from the start line (+ = short of it, - = past it)"));
  Serial.print(F("Stall restarts:    ")); Serial.println(stallRestarts);
  Serial.print(F("Planned:           out ")); Serial.print(MAX_ACCEL, 2); Serial.print(F(" / "));
  Serial.print(MAX_DECEL, 2); Serial.print(F(", back ")); Serial.print(MAX_ACCEL_BACK, 2);
  Serial.print(F(" / ")); Serial.print(MAX_DECEL_BACK, 2);
  Serial.print(F(" ft/s^2 (speeding up / slowing down), top speed out "));
  setLegLimits(1, TRAVEL_FT);
  Serial.print(vLegFtps, 2); Serial.print(F(", back ")); Serial.print(vBackFtps, 2);
  Serial.println(F(" ft/s"));
  for (int leg = 1; leg <= 2; leg++) {
    Serial.print(F("Leg ")); Serial.print(leg);
    Serial.print(F(" measured:    top speed ")); Serial.print(legTopFtps[leg], 2);
    Serial.print(F(" ft/s, hardest speed-up ")); Serial.print(legHardestUp[leg], 2);
    Serial.print(F(" ft/s^2, hardest slow-down ")); Serial.print(-legHardestDown[leg], 2);
    Serial.print(F(" ft/s^2 at ")); Serial.print(legDownAtIn[leg], 1);
    Serial.print(F(" in before the target, speed at the stop ")); Serial.print(legStopFtps[leg], 2);
    Serial.print(F(" ft/s, final-approach push up to ")); Serial.print(legMaxPush[leg], 0);
    Serial.println(F(" PWM"));
  }
  if (stallRestarts > 0) {
    Serial.println(F("The wheel stopped before the target and had to be pushed again: the"));
    Serial.println(F("floor needs more PWM than PWM_START gives. Raise PWM_START by about 10."));
  }
  Serial.println(F("Press RESET to run again."));
}

void motorTest() {
  Serial.println(F("Motor test: keep the wheels OFF the ground. Starting in 3 s."));
  delay(3000);

  const int STEPS = 18;                         // PWM 0, 15, 30 ... 255
  float rpmAt[STEPS];
  float topRpm = 0;
  Serial.println(F("PWM,RPM"));
  for (int i = 0; i < STEPS; i++) {
    setMotor(i * 15);
    delay(700);                                 // let the speed settle
    long c0 = readCount();
    delay(1000);
    long c1 = readCount();
    rpmAt[i] = (c1 - c0) * 60.0 / COUNTS_PER_REV;
    if (rpmAt[i] > topRpm) topRpm = rpmAt[i];
    Serial.print(i * 15); Serial.print(','); Serial.println(rpmAt[i], 1);
  }
  brakeMotor();

  if (topRpm <= 0) {
    Serial.println(F("No forward speed measured. If the wheel turned, set ENCODER_DIR = -1"));
    Serial.println(F("and run again; if it didn't, check the L298N wiring and 12 V supply."));
    return;
  }

  // Straight line rpm = m * pwm + b through the points where the wheel turned.
  float sx = 0, sy = 0, sxx = 0, sxy = 0;
  int n = 0;
  for (int i = 0; i < STEPS; i++) {
    if (rpmAt[i] < 0.1 * topRpm) continue;      // skip the dead zone
    float x = i * 15;
    sx += x;  sy += rpmAt[i];  sxx += x * x;  sxy += x * rpmAt[i];
    n++;
  }
  if (n < 2) {
    Serial.println(F("The wheel only turned near full PWM; check the 12 V supply and wiring."));
    return;
  }
  float m = (n * sxy - sx * sy) / (n * sxx - sx * sx);
  float b = (sy - m * sx) / n;
  int pwmStart = (int)(-b / m + 0.5);           // where the line hits 0 rpm
  if (pwmStart < 0) pwmStart = 0;

  Serial.print(F("Top speed: ")); Serial.print(topRpm, 0);
  Serial.println(F(" rpm (the motor's true maximum, for the wheel-size calculation)"));
  Serial.println(F("---- Copy into the settings ----"));
  Serial.print(F("PWM_START   = ")); Serial.println(pwmStart);
  Serial.print(F("RPM_AT_255  = ")); Serial.println(m * 255 + b, 0);
  measureTau();
  Serial.println(F("Done."));
}

// MODE 4: roll test. For when the encoder's wheel can't be turned by hand
// (belt drive, stiff gearbox, loose idler wheels). Drives the cart slowly
// forward on the floor for 3 s; you measure how far it really went, and the
// counts per inch give COUNTS_PER_REV. This includes any belt or pulley
// ratio between the motor and the wheel.
void rollTest() {
  Serial.println(F("Roll test: cart ON THE FLOOR, no bar, about 6 ft clear in front, USB"));
  Serial.println(F("cable slack. Mark where one wheel touches the floor. Starting in 5 s."));
  delay(5000);
  zeroCount();

  // Ease the PWM up until the encoder counts, all the way to 255 if needed,
  // the same way a run starts (a loaded cart can need a lot to break free).
  Serial.println(F("Ramping up the PWM..."));
  int pwm = constrain(PWM_START, 0, 255);
  unsigned long fullSinceMs = 0;
  setMotor(pwm);
  while (abs(readCount()) < 2) {
    delay(SOFT_START_MS);
    if (pwm < 255) {
      setMotor(++pwm);
      if (pwm == 255) fullSinceMs = millis();
    } else if (millis() - fullSinceMs > 500) {
      brakeMotor();
      Serial.println(F("Full PWM (255) for 0.5 s and the encoder never counted."));
      Serial.println(F("- Cart didn't move, motor only hummed: the motor can't turn. Check the 12 V"));
      Serial.println(F("  supply (charged? switched on?), the motor wires on the L298N, and that"));
      Serial.println(F("  nothing jams the belt or gears. Lift the cart and try again: if it spins"));
      Serial.println(F("  in the air, the cart is too hard to push on the floor."));
      Serial.println(F("- Cart or belt moved: the encoder isn't counting. Check encoder 5V, GND,"));
      Serial.println(F("  A -> pin 2, B -> pin 3 (in MODE 1, A and B should change as it turns)."));
      return;
    }
  }
  int breakPwm = pwm;
  Serial.print(F("Started moving at PWM ")); Serial.println(breakPwm);

  // Keep it rolling for 3 s at half the PWM it took to start (once moving it
  // needs much less), pushing a little harder whenever it stops.
  pwm = max(breakPwm / 2, (int)PWM_START);
  setMotor(pwm);
  unsigned long t0 = millis();
  long lastC = readCount();
  while (millis() - t0 < 3000) {
    delay(50);
    long now = readCount();
    if (abs(now - lastC) < 2 && pwm < 255) {    // stopped: push harder
      pwm = min(255, pwm + 5);
      setMotor(pwm);
    }
    lastC = now;
  }
  brakeMotor();
  delay(500);
  long c = readCount();

  Serial.print(F("Encoder counts: ")); Serial.println(c);
  if (c < 0) {
    Serial.println(F("Negative: set ENCODER_DIR = -1 and use the number without the minus sign."));
    c = -c;
  }
  float circIn = PI * WHEEL_DIA_IN;
  Serial.println(F("Measure how far the cart moved, in inches, mark to mark. Then"));
  Serial.print(F("COUNTS_PER_REV = ")); Serial.print(c * circIn, 0);
  Serial.println(F(" / (inches moved)"));
  Serial.print(F("  e.g. moved 24.0 in  ->  COUNTS_PER_REV = ")); Serial.println(c * circIn / 24.0, 0);
  Serial.println(F("(uses WHEEL_DIA_IN, so set that to the wheel the motor drives)"));
}

// Speed step from rest to PWM 200. The time the wheel takes to reach 63% of
// the speed it settles at is the motor's time constant; MOTOR_TAU_S is half
// of it, which leaves room for error (too much lag compensation rocks the bar).
void measureTau() {
  const int N = 100;                          // 100 samples, 5 ms apart
  long c[N];
  brakeMotor();
  delay(1500);                                // make sure the wheel has stopped

  unsigned long t0 = micros();
  setMotor(200);
  for (int i = 0; i < N; i++) {
    while ((long)(micros() - t0) < i * 5000L) { }
    c[i] = readCount();
  }
  long a = readCount();
  delay(300);
  long b = readCount();
  brakeMotor();

  float finalPerMs = (b - a) / 300.0;         // settled speed, counts per ms
  if (finalPerMs <= 0) {
    Serial.println(F("Speed came out negative or zero: set ENCODER_DIR = -1 and run again."));
    return;
  }
  for (int i = 2; i < N; i++) {
    float perMs = (c[i] - c[i - 2]) / 10.0;   // speed around sample i-1
    if (perMs >= 0.632 * finalPerMs) {
      float riseS = (i - 1) * 0.005;
      Serial.print(F("MOTOR_TAU_S = ")); Serial.println(riseS / 2.0, 3);
      Serial.print(F("  (half of the ")); Serial.print(riseS, 3);
      Serial.println(F(" s it took to reach 63% speed)"));
      return;
    }
  }
  Serial.println(F("MOTOR_TAU_S: slower than 0.5 s, check the wiring."));
}

// ---------------------------------------------------------------------

void setup() {
  Serial.begin(115200);

  // Say which mode was uploaded, so a forgotten MODE change shows right away.
  Serial.println();
  Serial.print(F("===== MODE ")); Serial.print(MODE);
  if (MODE == 1)      Serial.println(F(": encoder check ====="));
  else if (MODE == 2) Serial.println(F(": motor test, wheels OFF the ground ====="));
  else if (MODE == 4) Serial.println(F(": roll test, cart on the floor ====="));
  else                Serial.println(F(": run ====="));

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  coastMotor();

  attachInterrupt(digitalPinToInterrupt(ENC_A), onEdgeA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), onEdgeB, CHANGE);

  wheelCircFt = PI * WHEEL_DIA_IN / 12.0;
  countsPerFt = COUNTS_PER_REV / wheelCircFt;
  vCruiseFtps = CRUISE_RPM / 60.0 * wheelCircFt;

  setLegLimits(1, TRAVEL_FT);                   // driveTo() sets them again for each leg

  if (MODE == 1) {
    Serial.println(F("Encoder check: turn a wheel exactly one turn by hand."));
    Serial.println(F("COUNTS_PER_REV = the count you end on (ignore the sign; MODE 2 sorts out direction)."));
    Serial.println(F("A and B should flip between 0 and 1 as you turn the wheel slowly."));
    Serial.println(F("If they never change, the encoder has no power or isn't connected:"));
    Serial.println(F("plug in the 12 V supply too, then check encoder 5V, GND, A -> pin 2, B -> pin 3."));
  } else if (MODE == 2) {
    motorTest();
  } else if (MODE == 4) {
    rollTest();
  } else {
    runCycle();
  }
}

void loop() {
  if (MODE == 1) {
    long c = readCount();
    Serial.print(F("counts: "));       Serial.print(c);
    Serial.print(F("   wheel turns: ")); Serial.print(c / COUNTS_PER_REV, 3);
    Serial.print(F("   A=")); Serial.print(digitalRead(ENC_A));
    Serial.print(F(" B="));    Serial.println(digitalRead(ENC_B));
    delay(250);
  }
  // MODE 2 and 3 do everything once in setup(); press RESET to repeat.
}