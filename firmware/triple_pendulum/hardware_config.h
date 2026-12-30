// TIP-04 mini (rev 7) hardware configuration (ESP32-S3 N16R8, Arduino-ESP32 3.x).
// 180/145/110 mm triple pendulum on a 600 mm 2020 rail held by two printed desk clamps.
// Drive: JMC iHSV42-40-07-24, 24 V, GT2 20T. Follow the ESP32-S3 build book.
#pragma once
#if defined(ARDUINO_ARCH_ESP32) && !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select ESP32S3 Dev Module for this wiring edition"
#endif
// Motion stays inhibited until ALL THREE are true. MODEL_MEASURED comes from the generated
// trajectory_data.h (TIP_PARAMETERS_MEASURED); set HARDWARE_COMMISSIONED only after
// completing every commissioning step (see firmware/README.md) with the belt removed and then fitted.
#ifndef HARDWARE_COMMISSIONED
#define HARDWARE_COMMISSIONED 0
#endif
#ifndef BENCH_J1_ONLY
#define BENCH_J1_ONLY 1
#endif
#ifndef BENCH_SENSOR_CHANNEL
#define BENCH_SENSOR_CHANNEL 0
#endif
static_assert(BENCH_SENSOR_CHANNEL >= 0 && BENCH_SENSOR_CHANNEL < 3, "Bench mux channel must be 0..2");
// Set to 1 ONLY after the desk-clamp check in firmware/README.md passes (both thumbscrews
// tight, 20 N push at each rail end moves nothing, rail level) and is recorded. Drive stays disabled until then.
// Pose sequence (SEQ / NEXT commands). Included in every normal build, but locked each session until you type
// UNLOCK <code word> in the Serial Monitor (not case-sensitive). It locks again on LOCK, STOP, RESET, any fault,
// power-off, and after any failed sequence attempt (check the sensor wires before unlocking again).
// Change the code word to your own; letters and digits only, no spaces.
#ifndef SEQUENCE_CODE_WORD
#define SEQUENCE_CODE_WORD "DROPTEST"
#endif
#ifndef MOUNT_PULL_TEST_PASSED
#define MOUNT_PULL_TEST_PASSED 0
#endif

// Revision 7: 24 V common-anode transistor interface, not the old AHCT125 circuit.
// GPIO6 HIGH requests RUN; LOW/floating/unpowered positively defaults to DISABLE.
const int STEP_PIN = 4, DIR_PIN = 5, ENABLE_PIN = 6;
const int DRIVE_DISABLED_LEVEL = LOW, DRIVE_RUN_LEVEL = HIGH;
const int LEFT_PIN = 7, RIGHT_PIN = 15; // NC to GND, external 10k to 3V3
const int STOP_PIN = 16; // U3 optocoupler from second NC contact, external 10k to 3V3; HIGH = stop/absent
const int ENABLE_SENSE_PIN = 17; // optocoupler collector: LOW = drive power present
const int ALARM_PIN = 18; // optocoupler collector: LOW = drive healthy, HIGH = fault/open wire
const bool ALARM_ACTIVE_HIGH = true; // fixed fail-safe convention; configure drive, do not invert this
const uint32_t ENABLE_SETTLE_MS = 250; // >=200 ms required ENA-to-DIR, all motion stopped
const int SDA_PIN = 8, SCL_PIN = 9;                     // TCA9548A (0x70) -> three AS5600 (0x36)
const bool DIR_POSITIVE_HIGH = true;
const float SENSOR_SIGN[3] = {1, 1, 1};                   // set during commissioning so + = toward +x

// Drive (servo variant): JMC iHSV42-40-07-24 integrated servo, electronic gear P03-09 = 400 pulses/rev,
// GT2 20T pulley (40 mm per rev). The stepper version (CL42T, 800 pulses/rev) is kept in
// a separate, unpublished configuration.
const float STEPS_PER_M = 400.0f / 0.040f;                // 10 000 steps/m (0.1 mm per pulse)
const float TICK_HZ = 50000.0f; const uint32_t TIMER_TICK_US = 20;   // 20 us step ISR
const uint32_t WATCHDOG_TICKS = 1000;                     // 20 ms without a completed control cycle -> stop
const float MAX_V = 1.80f;                                // hard ceiling (controller guard is 1.5; 18 kHz < 20 kHz ISR limit)
// Drive velocity-lag compensation (review addition). The step rate is sent as v + LAG_COMP_S * a so a drive whose
// velocity lags the pulse stream by ~LAG_COMP_S still moves the cart as the controller assumes. In the browser
// simulator tolerance depends on combined plant, sensor delay and driver lag; see current test results.
// Measure the real drive and regenerate with matching --lead and --drive-lag.
const float LAG_COMP_S = 0.003f;

// Travel: 600 mm rail, switches at +/-0.205 m (verify physical stops remain beyond switches; do not assume a stopping distance), soft limit from trajectory_data.h (C_SOFT_TRAVEL)
const float LEFT_REFERENCE_M = -0.205f;
const float HOME_SPEED = 0.08f, HOME_SLOW = 0.01f, HOME_MAX_DISTANCE_M = 0.65f; const uint32_t HOME_TIMEOUT_MS = 20000;
const float CABLE_LIMIT_RAD = 5.5f;                       // no slip rings: matches plant cable_turns_rad (was 6.0)

// Pre-swing checks
const float START_STILL_RATE = 0.03f;                     // rad/s, chain must be hanging still
const float START_HANG_ANGLE = 0.03f;                     // rad from straight down

// BUMP drive-lag identification (READY at centre): a -> -a -> -a -> a, each BUMP_T_S long, returns to the start
// point (peak excursion a*T^2 = 19 mm, peak speed 0.24 m/s), then logs 1.5 s of the swinging chain.
const float BUMP_ACCEL = 3.0f, BUMP_T_S = 0.08f, BUMP_HOLD_S = 1.5f;
