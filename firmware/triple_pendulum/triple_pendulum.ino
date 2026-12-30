/* TIP-04 mini (rev 7) prototype firmware (desk-clamped 600 mm rail): swing-up + balance for a triple inverted pendulum on a cart.
   ESP32-S3 DevKitC-1 N16R8, Arduino-ESP32 3.x. Needs Wire and the four local headers.
   Control law, estimator and tables live in controller_core.h / trajectory_data.h. trajectory_data.h is written by
   control/regenerate.py, which also re-checks the tables in the browser simulator's physics.
   Serial 230400, newline-terminated commands:
     CAL_DOWN      chain hanging still, drive disabled: zero all three encoders
     HOME          find the left switch, set x, move to centre -> MODE_READY
     SWING [n]     swing up and balance; on a failed attempt brake, settle, retry (n attempts, default 3)
     UNLOCK <word> unlock SEQ/NEXT for this session (code word in hardware_config.h); LOCK locks again
     SEQ           while balancing upright: run the video pose sequence UUU -> DUU -> DUD with timed holds
     NEXT          while balancing or holding a pose: move to the next pose and hold there (manual stepping)
     LOG           drive disabled; cart mechanically clamped at centre, stream t,x,q1,q2,q3 at 250 Hz for control/measure.py (STOP to end)
     BUMP          MODE_READY at centre, chain hanging still: short open-loop move, logs B,t,x,a,q1,q2,q3 for control/fit_lag.py
     STOP  RESET  STATUS
   Motion is inhibited until the model is MEASURED, HARDWARE_COMMISSIONED is set and the
   desk clamps have passed their check (MOUNT_PULL_TEST_PASSED). */
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "hardware_config.h"
#include "controller_core.h"

enum Mode {MODE_DISABLED, MODE_HOMING, MODE_READY, MODE_RUNNING, MODE_LOGGING, MODE_BUMPING, MODE_FAULT};
Mode mode = MODE_DISABLED;
const char* modeName(){switch(mode){case MODE_DISABLED:return "DISABLED";case MODE_HOMING:return "HOMING";case MODE_READY:return "READY";case MODE_RUNNING:return "RUNNING";case MODE_LOGGING:return "LOGGING";case MODE_BUMPING:return "BUMPING";default:return "FAULT";}}
const char* faultText = "none";
const char* startupFault = nullptr;
tip::Controller ctl;
int attemptsLeft = 0, attemptNo = 0;
bool seqArmed = false, seqActive = false;   // pose sequence: unlocked by code word / currently running

// ---------- step generator (from rev 2, unchanged apart from pins) ----------
portMUX_TYPE stepMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t stepPosition = 0;
volatile uint32_t phaseIncrement = 0, heartbeatAge = 0;
volatile int directionSign = 1;
volatile bool motorEnabled = false, homingActive = false;
volatile uint8_t interruptFault = 0;
volatile bool stopLatched = false, seenDrivePower = false;
volatile bool stepTimerTicked = false;
uint64_t phase = 0; bool pulseHigh = false; int lastDirection = 0;
hw_timer_t* stepTimer = nullptr;

bool calibrated = false, referenced = false, haveRaw = false;
bool sensorConfigured[3] = {false,false,false};
float offset[3] = {0,0,0}, raw[3] = {0,0,0}, lastRaw[3] = {0,0,0}, unwrapped[3] = {0,0,0};
float theta[3] = {0,0,0};           // continuous absolute angles (pi = hanging)
float commandedVelocity = 0, commandedAcceleration = 0, pendingAcceleration = 0;
float pulseVelocity = 0, leadOffsetM = 0;   // lag compensation: step position = model position + leadOffsetM
uint32_t bumpStartUs = 0;
int homeStage = 0; int32_t homeStart = 0, backoffStart = 0;
uint32_t homeStarted = 0, lastSampleUs = 0, lastSubUs = 0, lastTelemetryMs = 0, logStartMs = 0;
char commandBuffer[48]; uint8_t commandLength = 0;

float clampf(float x, float a, float b){return fmaxf(a, fminf(b, x));}
int32_t steps(){portENTER_CRITICAL(&stepMux);int32_t p = stepPosition;portEXIT_CRITICAL(&stepMux);return p;}
float cartX(){return steps() / STEPS_PER_M;}
float modelX(){return cartX() - leadOffsetM;}      // position the controller's model assumes (no drive lag)
inline bool powerPresent(){return digitalRead(ENABLE_SENSE_PIN) == LOW;}
inline bool stopActive(){return digitalRead(STOP_PIN) == HIGH;}
inline bool alarmActive(){return digitalRead(ALARM_PIN) == (ALARM_ACTIVE_HIGH ? HIGH : LOW);}

void ARDUINO_ISR_ATTR onStepTick(){
  portENTER_CRITICAL_ISR(&stepMux);
  stepTimerTicked = true;
  if(powerPresent()) seenDrivePower = true;
  if(seenDrivePower && (stopActive() || !powerPresent())){
    stopLatched = true; interruptFault = 1; motorEnabled = false; phaseIncrement = 0;
    digitalWrite(ENABLE_PIN, DRIVE_DISABLED_LEVEL);
  }
  if(motorEnabled) heartbeatAge = heartbeatAge + 1;
  if(pulseHigh){digitalWrite(STEP_PIN, LOW); pulseHigh = false; if(motorEnabled) phase += phaseIncrement;}
  else if(motorEnabled){
    const bool left = digitalRead(LEFT_PIN), right = digitalRead(RIGHT_PIN);
    if(heartbeatAge > WATCHDOG_TICKS || !powerPresent() || alarmActive() || right || (left && !homingActive)){
      interruptFault = 1; motorEnabled = false; phaseIncrement = 0; digitalWrite(ENABLE_PIN, DRIVE_DISABLED_LEVEL);
    } else if(left && homingActive && directionSign < 0){phaseIncrement = 0; phase = 0;}
    else if(lastDirection != directionSign){
      digitalWrite(DIR_PIN, (directionSign > 0) == DIR_POSITIVE_HIGH ? HIGH : LOW); lastDirection = directionSign; phase = 0;
    } else {
      phase += phaseIncrement;
      if(phase >= 4294967296ULL){phase -= 4294967296ULL; digitalWrite(STEP_PIN, HIGH); pulseHigh = true; stepPosition = stepPosition + directionSign;}
    }
  } else {phase = 0; heartbeatAge = 0;}
  portEXIT_CRITICAL_ISR(&stepMux);
}
void disableDrive(){
  portENTER_CRITICAL(&stepMux); motorEnabled = false; phaseIncrement = 0; homingActive = false; portEXIT_CRITICAL(&stepMux);
  digitalWrite(ENABLE_PIN, DRIVE_DISABLED_LEVEL); commandedVelocity = commandedAcceleration = pendingAcceleration = 0; pulseVelocity = 0; leadOffsetM = 0;
}
void fault(const char* why){seqArmed = false; seqActive = false; disableDrive(); mode = MODE_FAULT; referenced = false; faultText = startupFault ? startupFault : why; ctl.reset();}
void failStartup(const char* why){
  startupFault = why;
  fault(why);
}
void setVelocity(float v, float lead = 0.0f){     // v = model velocity; the drive is sent v + lead (lag compensation)
  if(!isfinite(v) || !isfinite(lead)){fault("pulse_rate"); return;}
  v = clampf(v, -MAX_V, MAX_V); commandedVelocity = v;
  const float vp = clampf(v + lead, -MAX_V, MAX_V); pulseVelocity = vp;
  const double fraction = fabs(vp) * STEPS_PER_M / TICK_HZ;
  if(fraction > 0.400001){fault("pulse_rate"); return;}
  portENTER_CRITICAL(&stepMux); phaseIncrement = (uint32_t)(fraction * 4294967296.0); directionSign = vp >= 0 ? 1 : -1; portEXIT_CRITICAL(&stepMux);
}
bool enableDrive(){
  if(BENCH_J1_ONLY){faultText = "bench_mode_motor_permanently_inhibited"; return false;}
  if(!TIP_PARAMETERS_MEASURED || !HARDWARE_COMMISSIONED){faultText = "motion_inhibited_until_measured_and_commissioned"; return false;}
  if(!MOUNT_PULL_TEST_PASSED){faultText = "motion_inhibited_until_clamp_check_passed"; return false;}
  if(stopLatched || stopActive() || !powerPresent() || alarmActive() || digitalRead(RIGHT_PIN)){
    fault("reset_or_hardware_check_required"); return false;
  }
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(ENABLE_PIN, DRIVE_RUN_LEVEL);
  const uint32_t began = millis();
  while(millis() - began < ENABLE_SETTLE_MS){
    if(stopLatched || stopActive() || !powerPresent() || alarmActive() || digitalRead(RIGHT_PIN)){
      fault("enable_sequence_interrupted"); return false;
    }
    delay(1); // monitored settling; step timer cannot generate motion yet
  }
  portENTER_CRITICAL(&stepMux);
  if(interruptFault || stopLatched){portEXIT_CRITICAL(&stepMux); fault("stop_latched"); return false;}
  heartbeatAge = 0; phaseIncrement = 0; phase = 0; pulseHigh = false; lastDirection = 0;
  motorEnabled = true;
  portEXIT_CRITICAL(&stepMux);
  lastSampleUs = lastSubUs = micros(); // the deliberate settling interval is not a missed control deadline
  return true;
}

// ---------- sensors ----------
bool readRegisters(uint8_t reg, uint8_t* b, uint8_t n){
  Wire.beginTransmission(0x36); Wire.write(reg); if(Wire.endTransmission(false)) return false;
  if(Wire.requestFrom((uint8_t)0x36, n) != (size_t)n) return false;
  for(uint8_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
bool readSensors(){
  if(BENCH_J1_ONLY){raw[1] = raw[2] = 0;}
  for(int i = 0; i < (BENCH_J1_ONLY ? 1 : 3); i++){
    const int channel = BENCH_J1_ONLY ? BENCH_SENSOR_CHANNEL : i;
    Wire.beginTransmission(0x70); Wire.write(1 << channel); if(Wire.endTransmission()) return false;
    if(!sensorConfigured[channel]){
      // Volatile CONF only: normal power, no hysteresis, 2x slow filter, fast filter disabled.
      // Never write the OTP burn register.
      Wire.beginTransmission(0x36); Wire.write(0x07); Wire.write(0x03); Wire.write(0x00);
      if(Wire.endTransmission()) return false;
      uint8_t conf[2]; if(!readRegisters(0x07,conf,2) || conf[0]!=0x03 || conf[1]!=0x00) return false;
      sensorConfigured[channel]=true;
    }
    uint8_t b[3]; if(!readRegisters(0x0B,b,3)) return false; // STATUS + RAW_ANGLE in one burst
    if(!(b[0] & 0x20) || (b[0] & 0x18)) return false;
    raw[i] = (((b[1] & 0x0F) << 8) | b[2]) * (TWO_PI / 4096.0f);
  }
  return true;
}
void updateAngles(){           // continuous angles; joint 1 relative to cart, 2 and 3 relative to parent link
  for(int i = 0; i < 3; i++){
    if(!haveRaw) lastRaw[i] = raw[i];
    unwrapped[i] += SENSOR_SIGN[i] * tip::wrapf(raw[i] - lastRaw[i]); lastRaw[i] = raw[i];
  }
  haveRaw = true;
  theta[0] = (float)M_PI + unwrapped[0]; theta[1] = theta[0] + unwrapped[1]; theta[2] = theta[1] + unwrapped[2];
}
void calibrateDown(){
  if(mode != MODE_DISABLED){faultText = "CAL_DOWN_requires_DISABLED"; return;}
  for(int i=0;i<3;i++) sensorConfigured[i]=false;
  float ss[3] = {0,0,0}, cc[3] = {0,0,0};
  for(int k = 0; k < 250; k++){
    if(stopLatched || (seenDrivePower && stopActive())){fault("stop_latched"); return;}
    if(!readSensors()){fault("calibration_sensor"); return;}
    for(int i = 0; i < 3; i++){ss[i] += sinf(raw[i]); cc[i] += cosf(raw[i]);} delay(4);
  }
  for(int i = 0; i < 3; i++){
    if(hypotf(ss[i], cc[i]) / 250 < 0.9999f){fault("moved_during_calibration"); return;}
    offset[i] = atan2f(ss[i], cc[i]); unwrapped[i] = 0; lastRaw[i] = offset[i];
  }
  haveRaw = true; calibrated = true; faultText = "none";
  lastSampleUs = lastSubUs = micros();
  Serial.printf("# down_offsets_rad %.8f %.8f %.8f\n", offset[0], offset[1], offset[2]);
}

// ---------- homing (rev 2 logic) ----------
void startHome(){
  if(mode != MODE_DISABLED || !calibrated){faultText = "HOME_requires_DISABLED_and_CAL_DOWN"; return;}
  portENTER_CRITICAL(&stepMux); homingActive = true; portEXIT_CRITICAL(&stepMux);
  if(!enableDrive()){portENTER_CRITICAL(&stepMux); homingActive = false; portEXIT_CRITICAL(&stepMux); return;}
  homeStage = digitalRead(LEFT_PIN) ? 1 : 0; backoffStart = homeStart = steps(); homeStarted = millis(); mode = MODE_HOMING; referenced = false;
}
void homeTick(float dt){
  if(millis() - homeStarted > HOME_TIMEOUT_MS || fabsf((steps() - homeStart) / STEPS_PER_M) > HOME_MAX_DISTANCE_M){fault("home_timeout_or_distance"); return;}
  float target = 0;
  if(homeStage == 0){target = -HOME_SPEED; if(digitalRead(LEFT_PIN)){homeStage = 1; backoffStart = steps();}}
  else if(homeStage == 1){target = HOME_SLOW; if(!digitalRead(LEFT_PIN) && (steps() - backoffStart) / STEPS_PER_M > 0.003f) homeStage = 2;}
  else if(homeStage == 2){target = -HOME_SLOW; if(digitalRead(LEFT_PIN)){
    setVelocity(0); portENTER_CRITICAL(&stepMux); stepPosition = (int32_t)lroundf(LEFT_REFERENCE_M * STEPS_PER_M); portEXIT_CRITICAL(&stepMux);
    homeStart = steps(); homeStage = 3;}}
  else {target = HOME_SPEED; if(cartX() >= 0){setVelocity(0); referenced = true; mode = MODE_READY; portENTER_CRITICAL(&stepMux); homingActive = false; portEXIT_CRITICAL(&stepMux); return;}}
  const float dv = clampf(target - commandedVelocity, -0.2f * dt, 0.2f * dt); setVelocity(commandedVelocity + dv);
}

// ---------- swing-up / balance / retry ----------
bool hangingStill(){
  // rates from the estimator; angles from the encoders
  for(int i = 0; i < 3; i++){
    if(fabsf(tip::wrapf(theta[i] - (float)M_PI)) > START_HANG_ANGLE) return false;
    if(fabsf(ctl.xh[3 + 2 * i]) > START_STILL_RATE) return false;
  }
  return true;
}
void startAttempt(){
  leadOffsetM = 0; ctl.start_swing(modelX()); attemptNo++; attemptsLeft--; mode = MODE_RUNNING; pendingAcceleration = 0;
  Serial.printf("# attempt %d start\n", attemptNo);
}
void startSwing(int n){
  if(mode != MODE_READY || !referenced || !calibrated){faultText = "SWING_requires_READY"; return;}
  if(fabsf(cartX()) > 0.02f){faultText = "SWING_requires_centre"; return;}
  if(!hangingStill()){faultText = "SWING_requires_chain_hanging_still"; return;}
  attemptsLeft = n < 1 ? 1 : (n > 10 ? 10 : n); attemptNo = 0; faultText = "none"; startAttempt();
}
// ---------- pose sequence (sequence_data.h) ----------
void startSequence(bool autoAdvance){
  if(BENCH_J1_ONLY){faultText = "SEQ_not_in_bench_build"; return;}
  if(!SEQ_TABLES_MATCH){faultText = "SEQ_tables_stale_run_build_sequence"; return;}
  if(!SEQ_PARAMETERS_MEASURED){faultText = "SEQ_requires_measured_tables"; return;}
  if(!seqArmed){faultText = "SEQ_locked_type_UNLOCK_and_code_word"; return;}
  if(mode != MODE_RUNNING){faultText = "SEQ_requires_running_balance"; return;}
  const bool ok = autoAdvance ? ctl.start_sequence(true) : ctl.next_pose();
  if(!ok){faultText = autoAdvance ? "SEQ_requires_upright_balance" : "NEXT_requires_balance_or_held_pose"; return;}
  attemptsLeft = 0;   // an abort during the sequence brakes and settles; it never restarts a swing-up on its own
  seqActive = true;
  faultText = "none"; Serial.printf("# sequence %s\n", autoAdvance ? "start" : "next");
}
void runTick(){
  // one-sample latency, exactly as designed: apply the command computed last tick
  commandedAcceleration = pendingAcceleration;
  ctl.estimate(theta, modelX(), commandedVelocity);
  const float a = ctl.command();
  if(!isfinite(a)){fault("nonfinite_control"); return;}
  pendingAcceleration = a;
  static tip::Mode lastCtl = tip::IDLE;
  if(ctl.mode == tip::HOLD && lastCtl != tip::HOLD) Serial.printf("# pose %s\n", ctl.pose_name());
  lastCtl = ctl.mode;
  if(seqActive && ctl.reason != tip::R_NONE){
    seqArmed = false; seqActive = false; Serial.println("# sequence failed: locked again. Check the sensor wires before UNLOCK.");
  }
  if(ctl.mode == tip::IDLE){                       // settled after an abort (or never started)
    commandedAcceleration = pendingAcceleration = 0; setVelocity(0); leadOffsetM = 0;
    const char* why = ctl.reason == tip::R_TRACK ? "tracking" : ctl.reason == tip::R_FELL ? "fell" : ctl.reason == tip::R_TRAVEL ? "travel" : ctl.reason == tip::R_FOLD_TRACK ? "sequence_tracking" : ctl.reason == tip::R_HOLD_FELL ? "fell_while_holding" : "none";
    Serial.printf("# attempt %d ended: %s\n", attemptNo, why);
    if(attemptsLeft > 0 && fabsf(cartX()) < 0.02f) startAttempt(); else {mode = MODE_READY; faultText = attemptsLeft > 0 ? "retry_needs_centre" : "attempts_exhausted";}
  }
}
float bumpAccel(float t){     // a, -a, -a, a (returns to the start point with zero velocity)
  const int seg = (int)(t / BUMP_T_S);
  return seg == 0 || seg == 3 ? BUMP_ACCEL : (seg == 1 || seg == 2 ? -BUMP_ACCEL : 0.0f);
}
void subTick(float dt){        // 1 kHz velocity integration of the acceleration command
  if(mode == MODE_RUNNING){
    setVelocity(commandedVelocity + commandedAcceleration * dt, LAG_COMP_S * commandedAcceleration);
    leadOffsetM += (pulseVelocity - commandedVelocity) * dt;
  } else if(mode == MODE_BUMPING){
    const float t = (micros() - bumpStartUs) * 1e-6f;
    commandedAcceleration = bumpAccel(t);
    if(t < 4 * BUMP_T_S) setVelocity(commandedVelocity + commandedAcceleration * dt); else setVelocity(0);
  }
  else if(mode == MODE_READY || mode == MODE_LOGGING) setVelocity(0);
}
void startBump(){
  if(mode != MODE_READY || !referenced){faultText = "BUMP_requires_READY"; return;}
  if(fabsf(cartX()) > 0.02f){faultText = "BUMP_requires_centre"; return;}
  if(!hangingStill()){faultText = "BUMP_requires_chain_hanging_still"; return;}
  Serial.println("B,t,x,a,q1,q2,q3"); bumpStartUs = micros(); commandedVelocity = 0; mode = MODE_BUMPING; faultText = "none";
}
void controlTick(){
  if(interruptFault){fault("hardware_stop_limit_alarm_or_watchdog"); return;}
  if(!readSensors()){fault("sensor_or_magnet_status"); return;}
  updateAngles();
  portENTER_CRITICAL(&stepMux); heartbeatAge = 0; portEXIT_CRITICAL(&stepMux);
  if(calibrated) for(int i = 0; i < 3; i++) if(fabsf(unwrapped[i]) > CABLE_LIMIT_RAD){fault("cable_turn_limit"); return;}
  if(mode == MODE_HOMING){homeTick(P_DT); return;}
  if(mode == MODE_RUNNING){
    if(digitalRead(LEFT_PIN) || digitalRead(RIGHT_PIN)){fault("travel_limit"); return;}
    runTick(); return;
  }
  if(mode == MODE_BUMPING){
    if(digitalRead(LEFT_PIN) || digitalRead(RIGHT_PIN) || fabsf(cartX()) > 0.05f){fault("bump_travel"); return;}
    const float t = (micros() - bumpStartUs) * 1e-6f;
    char b[112]; int n = snprintf(b, sizeof(b), "B,%.4f,%.6f,%.3f,%.6f,%.6f,%.6f\n", t, cartX(), commandedAcceleration, unwrapped[0] + (float)M_PI, unwrapped[1], unwrapped[2]);
    if(n > 0 && Serial.availableForWrite() >= n) Serial.write((uint8_t*)b, n); else {fault("log_overrun"); return;}
    if(t > 4 * BUMP_T_S + BUMP_HOLD_S){setVelocity(0); commandedAcceleration = 0; mode = MODE_READY; Serial.println("# bump done");}
    return;
  }
  if(mode == MODE_LOGGING){
    char b[96]; int n = snprintf(b, sizeof(b), "%.4f,%.6f,%.6f,%.6f,%.6f\n", (millis() - logStartMs) / 1000.0f, cartX(), unwrapped[0] + (float)M_PI, unwrapped[1], unwrapped[2]);
    if(n > 0 && Serial.availableForWrite() >= n) Serial.write((uint8_t*)b, n); else {fault("log_overrun"); }
    return;
  }
  if(mode == MODE_READY){ ctl.estimate(theta, cartX(), 0); }   // keep rate estimates fresh for the start check
}
void handleCommand(char* cmd){
  if(startupFault && strcmp(cmd, "INPUTS") && strcmp(cmd, "STATUS")){fault(startupFault); return;}
  if(!strcmp(cmd, "STOP")){fault("operator_stop"); return;}
  if(!strcmp(cmd, "RESET")){
    disableDrive();
    if(stopActive() && seenDrivePower){fault("release_stop_then_reset"); return;}
    mode = MODE_DISABLED; referenced = false; calibrated = false; haveRaw = false; faultText = "none"; ctl.reset(); seqArmed = false; seqActive = false;
    for(int i=0;i<3;i++) unwrapped[i]=0;
    portENTER_CRITICAL(&stepMux); interruptFault = 0; stopLatched = false; seenDrivePower = !BENCH_J1_ONLY && powerPresent(); portEXIT_CRITICAL(&stepMux); return;
  }
  if(!strcmp(cmd, "CAL_DOWN")){calibrateDown(); return;}
  if(!strcmp(cmd, "HOME")){startHome(); return;}
  if(!strncmp(cmd, "SWING", 5)){int n = 3; if(cmd[5] == ' ') n = atoi(cmd + 6); startSwing(n); return;}
  if(!strcmp(cmd, "LOG")){
    if(mode != MODE_DISABLED || !calibrated){faultText = "LOG_requires_DISABLED_and_CAL_DOWN_clamp_cart"; return;}
    disableDrive();
    Serial.println("t,x,q1,q2,q3"); logStartMs = millis(); mode = MODE_LOGGING; return;
  }
  if(!strcmp(cmd, "BUMP")){startBump(); return;}
  if(!strncmp(cmd, "UNLOCK", 6)){
    const char* w = (cmd[6] == ' ') ? cmd + 7 : "";
    if(!BENCH_J1_ONLY && w[0] && !strcasecmp(w, SEQUENCE_CODE_WORD)){seqArmed = true; faultText = "none"; Serial.println("# sequence unlocked until LOCK, STOP, RESET, a fault or a failed attempt");}
    else {seqArmed = false; faultText = "UNLOCK_wrong_code_word";}
    return;
  }
  if(!strcmp(cmd, "LOCK")){seqArmed = false; Serial.println("# sequence locked"); return;}
  if(!strcmp(cmd, "SEQ")){startSequence(true); return;}
  if(!strcmp(cmd, "NEXT")){startSequence(false); return;}
  if(!strcmp(cmd, "STATUS")){lastTelemetryMs = 0; return;}
  if(!strcmp(cmd, "INPUTS")){Serial.printf("# left=%d right=%d power_present=%d alarm_pin=%d alarm_active=%d stop=%d latched=%d bench=%d\n",digitalRead(LEFT_PIN),digitalRead(RIGHT_PIN),powerPresent(),digitalRead(ALARM_PIN),alarmActive(),stopActive(),stopLatched,BENCH_J1_ONLY);return;}
  Serial.println("# Commands: CAL_DOWN HOME SWING [n] UNLOCK <word> LOCK SEQ NEXT BUMP LOG STOP RESET STATUS INPUTS");
}
void telemetry(){
  if(mode == MODE_LOGGING || mode == MODE_BUMPING || millis() - lastTelemetryMs < 50) return;
  lastTelemetryMs = millis();
  static const char* cm[] = {"IDLE", "SWING", "BALANCE", "BRAKE", "SETTLE", "FOLD", "HOLD"};
  char b[360]; int n = snprintf(b, sizeof(b), "{\"t\":%.3f,\"mode\":\"%s\",\"ctl\":\"%s\",\"attempt\":%d,\"x\":%.5f,\"v\":%.5f,\"theta\":[%.5f,%.5f,%.5f],\"a\":%.3f,\"fault\":\"%s\",\"calibrated\":%s,\"referenced\":%s}\n",
    millis() / 1000.0, modeName(), cm[ctl.mode], attemptNo, cartX(), commandedVelocity, theta[0], theta[1], theta[2], commandedAcceleration, faultText, calibrated ? "true" : "false", referenced ? "true" : "false");
  if(n > 0 && n < (int)sizeof(b) && Serial.availableForWrite() >= n) Serial.write((uint8_t*)b, n);
}
void setup(){
  pinMode(ENABLE_PIN, OUTPUT); digitalWrite(ENABLE_PIN, DRIVE_DISABLED_LEVEL);
  pinMode(STEP_PIN, OUTPUT); digitalWrite(STEP_PIN, LOW); pinMode(DIR_PIN, OUTPUT);
  pinMode(LEFT_PIN, INPUT_PULLUP); pinMode(RIGHT_PIN, INPUT_PULLUP); pinMode(ENABLE_SENSE_PIN, INPUT_PULLUP); pinMode(ALARM_PIN, INPUT_PULLUP); pinMode(STOP_PIN, INPUT_PULLUP);
  Serial.setTxBufferSize(4096); Serial.begin(230400);
  if(!Wire.begin(SDA_PIN, SCL_PIN, 400000)){failStartup("i2c_init"); return;}
  Wire.setTimeOut(2);
  if(MAX_V * STEPS_PER_M > TICK_HZ * 0.4f){failStartup("configured_step_rate_too_high"); return;}
  if(C_SPEED_LIMIT > MAX_V){failStartup("controller_speed_above_hardware_ceiling"); return;}
  if(LAG_COMP_S < 0 || LAG_COMP_S > 0.012f){failStartup("lag_comp_out_of_range"); return;}
  // The sensor-only bench build never starts the motion interrupt.
  if(!BENCH_J1_ONLY){
    stepTimer = timerBegin(1000000);
    if(!stepTimer){failStartup("timer_init"); return;}
    timerAttachInterrupt(stepTimer, &onStepTick);
    timerAlarm(stepTimer, TIMER_TICK_US, true, 0);
    // Arduino's interrupt and alarm setup calls do not return a status.
    delay(5);
    portENTER_CRITICAL(&stepMux);
    const bool timerReady = stepTimerTicked;
    portEXIT_CRITICAL(&stepMux);
    if(!timerReady){failStartup("timer_no_interrupt"); return;}
  }
  lastSampleUs = lastSubUs = micros();
  Serial.printf("# TIP-04 mini rev 7 prototype (desk clamps). Model %s. %s Clamp check %s.\n", TIP_PARAMETERS_MEASURED ? "measured" : "NOT measured (CAD estimate)", HARDWARE_COMMISSIONED ? "Commissioned." : "Motion inhibited until commissioned.", MOUNT_PULL_TEST_PASSED ? "passed" : "NOT passed - motion inhibited");
}
void loop(){
  while(Serial.available()){
    char c = Serial.read();
    if(c == '\n' || c == '\r'){if(commandLength){commandBuffer[commandLength] = 0; handleCommand(commandBuffer); commandLength = 0;}}
    else if(commandLength < sizeof(commandBuffer) - 1) commandBuffer[commandLength++] = c;
    else {commandLength = 0; fault("command_too_long");}
  }
  if(startupFault){telemetry(); return;}
  const uint32_t now = micros();
  if(now - lastSubUs >= 1000){const float dt = (now - lastSubUs) * 1e-6f; lastSubUs = now; subTick(dt);}
  const uint32_t period = (uint32_t)lroundf(P_DT * 1e6f), elapsed = now - lastSampleUs;
  if(elapsed >= period){
    lastSampleUs += period;
    if((mode == MODE_RUNNING || mode == MODE_HOMING || mode == MODE_LOGGING || mode == MODE_BUMPING) && elapsed > period + period / 2) fault("control_deadline");
    else controlTick();
  }
  telemetry();
}
