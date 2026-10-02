#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* Cooperative scheduler: existing TIM6 configuration is 500 Hz (2 ms). */
#define CONTROL_PERIOD_MS                       2U
#define CONTROL_PERIOD_S                        0.002f
#define DEBUG_STATUS_PERIOD_MS                  500U
#define UNO_TELEMETRY_PERIOD_MS                 50U
#define IMU_DATA_TIMEOUT_MS                     100U
#define SD_LOG_CAPTURE_PERIOD_MS                 20U
#define SD_LOG_BUFFER_RECORDS                    512U
#define MOTOR_COMMAND_TIMEOUT_MS                500U

/* Final control release: chassis-only guarded PD, explicit web OFF -> ON.
 * Boot and web OFF keep every motor disabled. The last v8.4 tuning is frozen
 * below; encoder data and seat IMU are not motor feedback prerequisites.
 * Standalone battery-start cycling is an opt-in bench build, never the default. */
#define APP_CONTROL_RELEASE                     "2026-10-02-final-pd-v8.4"
#ifndef MOTOR_STANDALONE_CYCLE_MODE
#define MOTOR_STANDALONE_CYCLE_MODE              0
#endif
#define MOTOR_STANDALONE_DUTY                    0.40f
#define MOTOR_STANDALONE_PULSE_MS                200U
#define MOTOR_STANDALONE_BOOT_DELAY_MS           5000U
#define MOTOR_STANDALONE_GAP_MS                  5000U
#define MOTOR_STANDALONE_HEARTBEAT_MS            30U

#if MOTOR_STANDALONE_CYCLE_MODE != 0
#define COMMISSIONING_MODE                      0
#else
/* Final control profile: explicit web OFF -> ON selects chassis PD. */
#define COMMISSIONING_MODE                      1
#endif
#define COMMISSIONING_CAPTURE_PERIOD_MS         10U
#define COMMISSIONING_TRACE_PERIOD_MS           50U
#define COMMISSIONING_RECORD_COUNT              256U
#define COMMISSIONING_QUIET_MS                  1000U
#define COMMISSIONING_MAX_QUIET_TRAVEL_COUNTS    20U
#define COMMISSIONING_SETTLE_MS                 1000U
#define COMMISSIONING_MAX_PULSE_MS              250U
#define COMMISSIONING_MAX_DUTY                  0.30f
#define COMMISSIONING_MAX_PULSE_TRAVEL_COUNTS   250U
#define COMMISSIONING_STALL_CHECK_MS            100U
#define COMMISSIONING_MIN_MOVEMENT_COUNTS       2U
#define COMMISSIONING_MAX_LOOP_GAP_MS           20U
#define COMMISSIONING_REQUIRE_SEAT_IMU          1

/* Generic manual/legacy control stays locked; web chassis PD has its own owner. */
#if MOTOR_STANDALONE_CYCLE_MODE != 0
#define IMU_PD_SHADOW_MODE                      0
#else
#define IMU_PD_SHADOW_MODE                      1
#endif

/* Response identification: four singles and the two diagonal pairs, max two.
 * Each explicit command has a bounded pulse; the host logs a finite test plan.
 * FL observations on the assembled mechanism: 10% / 50 ms and 30% / 100 ms
 * showed no visible motion; 30% / 250 ms produced only slight motion. This
 * justifies a staged 40% response-test cap, not a final mechanical safe limit.
 * There is NO verified end-stop cutoff. These time/duty caps are not position
 * limits. Encoder noise remains logged; only DELTA_EXCEEDED is report-only
 * during this named finite test. All ordinary motor APIs stay shadow-locked.
 */
#ifndef MOTOR_RESPONSE_TEST_MODE
#define MOTOR_RESPONSE_TEST_MODE                0
#endif
#define MOTOR_RESPONSE_MAX_DUTY                 0.40f
#define MOTOR_RESPONSE_MAX_PULSE_MS             250U
#define MOTOR_RESPONSE_PERMIT_MS                5000U
#define MOTOR_RESPONSE_PRE_MS                   250U
#define MOTOR_RESPONSE_POST_MS                  750U
/* v5: explicit, finite chassis roll/pitch feedback trials, NOT continuous ACTIVE.
 * The no-load 36-pulse response map is provisional. No encoder/end-stop safety
 * is inferred from it. A session cannot exceed two pulses or 200 ms requested ON.
 */
#ifndef BODY_PD_TEST_MODE
#define BODY_PD_TEST_MODE                       0
#endif
#define BODY_PD_MAX_RUN_MS                       1000U
#define BODY_PD_MAX_PULSES                       2U
#define BODY_PD_MAX_ON_MS                        200U
#define BODY_PD_MIN_PULSE_MS                     20U
#define BODY_PD_MAX_PULSE_MS                     100U
#define BODY_PD_COAST_MS                         300U
#define BODY_PD_FRESH_MS                         30U
#define BODY_PD_HEARTBEAT_MS                     30U
#define BODY_PD_MAX_TILT_DEG                     3.0f
#define BODY_PD_MAX_RATE_DPS                     20.0f
#define BODY_PD_TARGET_MAX_DEG                   1.0f
#define BODY_PD_DEADBAND_DEG                     0.15f
#define BODY_PD_RATE_DEADBAND_DPS                0.50f
#define BODY_PD_MAX_DEMAND_DPS                   4.0f
#define BODY_PD_RATE_TAU_S                       0.050f
/* Separate units from legacy ACTIVE_* gains: KP [1/s], KD dimensionless. */
#define BODY_PD_DEFAULT_KP                      4.0f
#define BODY_PD_DEFAULT_KD                      0.20f
#define BODY_PD_MAX_KP                          10.0f
#define BODY_PD_MAX_KD                          1.0f
/* Final release retains the last v8.4 chassis PD values. These are NOT
 * measured current, position, end-stop or occupied-use safety guarantees.
 * No continuous 40% floor: each demand is an IRQ-deadlined pulse, with an
 * obligatory OFF interval and rolling budgets that survive OFF/ON commands. */
#ifndef BODY_WEB_PD_MODE
#if MOTOR_STANDALONE_CYCLE_MODE != 0
#define BODY_WEB_PD_MODE                        0
#else
#define BODY_WEB_PD_MODE                        1
#endif
#endif
#define BODY_WEB_DEFAULT_KP                     3.0f
#define BODY_WEB_DEFAULT_KD                     0.15f
#define BODY_WEB_TUNING_REVISION                4U
#define BODY_WEB_RATE_TAU_S                     0.080f
#define BODY_WEB_MAX_DEMAND_DPS                 8.0f
#define BODY_WEB_MAX_TILT_DEG                   8.0f
#define BODY_WEB_MAX_RATE_DPS                   60.0f
/* User-approved smaller tilt thresholds apply to BOTH roll and pitch.
 * The shared stop deadband also enters the P term; changing only admission
 * would not produce a demand below the old 0.75-degree quiet range. */
#define BODY_WEB_START_DEG                      0.40f
#define BODY_WEB_STOP_DEG                       0.15f
#define BODY_WEB_START_RATE_DPS                 8.0f
#define BODY_WEB_STOP_RATE_DPS                  2.0f
#define BODY_WEB_START_HOLD_MS                  250U
#define BODY_WEB_RATE_HOLD_MS                   50U
#define BODY_WEB_PAIR_SWITCH_RATIO             1.50f
/* Direction/cancellation threshold, not PWM magnitude. Preserve small,
 * admitted zero-rate roll/pitch demands without bypassing quiet/hold gates. */
#define BODY_WEB_DIRECTION_DEADBAND             0.005f
#define BODY_WEB_PULSE_DUTY                     0.40f
#define BODY_WEB_MAX_DUTY                       0.40f
/* User requested a longer isolated dose, not rapid repeated drive. Longer
 * requests do NOT measure or guarantee motor angle/torque. Quiet, OFF,
 * direction changes and faults still coast immediately, even before 150 ms.
 * Two maximum doses reserve 360 ms, followed individually by >=1.5 s OFF. */
#define BODY_WEB_MIN_PULSE_MS                   150U
#define BODY_WEB_MAX_PULSE_MS                   180U
#define BODY_WEB_COAST_MS                       1500U
#define BODY_WEB_BUDGET_WINDOW_MS               10000U
#define BODY_WEB_MAX_STARTS_IN_WINDOW           2U
#define BODY_WEB_MAX_ON_IN_WINDOW_MS            360U
#define BODY_WEB_ERROR_GROWTH_DEG               0.50f
#define BODY_WEB_ERROR_GROWTH_HOLD_MS            250U
#define BODY_WEB_MIN_ERROR_IMPROVEMENT_DEG      0.20f
#define BODY_WEB_NO_RESPONSE_PULSES             2U
#define BODY_WEB_MAX_EPISODE_PULSES             3U
#define BODY_WEB_QUIET_RESET_MS                 500U
#define BODY_WEB_AUTO_CALIBRATE                 1
/* OPTIONAL legacy OFF-cycle bench build; disabled in the final release.
 * If explicitly selected, OFF is MOVING, not an all-motor stop. STM32 addition:
 * existing Arduino/web protocol unchanged. Require a modern explicit OFF;
 * first observe a boot/default (override=0) frame, then explicit OFF. A held
 * pre-reset OFF cannot rearm after a STM32-only watchdog reset. One motor,
 * +200 ms then -200 ms,
 * FL -> FR -> RL -> RR, >=5 s OFF before reversing and >=5 s OFF after
 * each motor's completed CW pulse before the next motor (also RR -> FL).
 * Positive duty was observed CCW in the original four-single test. Equal
 * durations do NOT guarantee equal travel. No verified end-stop protection.
 * A UART age >500 ms pauses with PWM OFF, not a permanent sequence abort.
 * Resume only after >=1 s fresh explicit OFF and the full 5 s output-off gap;
 * an interrupted direction receives only its remaining requested duration.
 * diag stop latches this cycle off until MCU restart. Web loss cannot be
 * distinguished from OFF by the unchanged Arduino; UART/IMU loss CAN stop it. */
#ifndef MOTOR_OFF_CYCLE_MODE
#define MOTOR_OFF_CYCLE_MODE                    0
#endif
#define MOTOR_OFF_CYCLE_DUTY                    0.40f
#define MOTOR_OFF_CYCLE_PULSE_MS                200U
#define MOTOR_OFF_CYCLE_COAST_MS                5000U
#define MOTOR_OFF_CYCLE_MOTOR_GAP_MS            5000U
#define MOTOR_OFF_CYCLE_RECOVERY_MS             1000U
#define APP_IWDG_ENABLED                        1
/* /32, reload=249: nominal 250 ms at 32 kHz LSI, not an exact wall-clock cap. */
#define APP_IWDG_RELOAD                         249U
#ifndef BODY_AUTO_START
#define BODY_AUTO_START                         0
#endif
#if BODY_AUTO_START != 0
#error "v8 protection requires explicit fresh OFF then ON after every boot"
#endif
/* Mean signed pose change / requested duty-second, NOT identified plant speed. */
#define BODY_PD_FLRR_ROLL_RESPONSE               13.770f
#define BODY_PD_FLRR_PITCH_RESPONSE              12.010f
#define BODY_PD_FRRL_ROLL_RESPONSE               3.052f
#define BODY_PD_FRRL_PITCH_RESPONSE              (-1.958f)
#define IMU_SHADOW_CALIBRATION_MS               5000U
#define IMU_SHADOW_MIN_CHASSIS_SAMPLES           200U
#define IMU_SHADOW_MIN_SEAT_PACKETS              10U
#define IMU_SHADOW_GRAVITY_MPS2                  9.80665f
#define IMU_SHADOW_CAL_ACCEL_TOLERANCE           0.20f
#define IMU_SHADOW_CAL_MAX_GYRO_RADS             0.175f
#define IMU_SHADOW_CAL_ACCEL_STD_MPS2            0.15f
#define IMU_SHADOW_CAL_GYRO_STD_RADS             0.020f
#define IMU_SHADOW_ATTITUDE_GAIN_PER_S           1.50f
#define IMU_SHADOW_ACCEL_GATE_FRACTION           0.10f
#define IMU_SHADOW_ACCEL_GATE_COS                0.8660254f
#define IMU_SHADOW_RATE_WARNING_MS               50U
#define IMU_SHADOW_MAX_RX_SKEW_MS                50U
#define IMU_SHADOW_TRACE_PERIOD_MS              100U

/* Temporary RL-only bench oscillation; mutually exclusive with sequence mode. */
#define RL_BENCH_TEST_MODE                      0
#define RL_BENCH_DUTY                           0.50f
#define RL_BENCH_START_DELAY_MS                 10000U
#define RL_BENCH_MOVE_MS                        250U
#define RL_BENCH_ZERO_PWM_MS                    50U
#define RL_BENCH_PAUSE_MS                       750U

/*
 * One-shot four-motor connection test. A valid chassis-IMU sample starts the
 * delay, then FL, FR, RL, RR, FL+RR and FR+RL are driven exactly once.
 */
#define MOTOR_SEQUENCE_TEST_MODE                0
#define MOTOR_SEQUENCE_DUTY                     0.30f
#define MOTOR_SEQUENCE_BOOT_DELAY_MS            5000U
#define MOTOR_SEQUENCE_RUN_MS                   250U
#define MOTOR_SEQUENCE_STOP_GAP_MS              1000U
/* A fixed motor must not accumulate more than this during the 5 s preflight. */
#define MOTOR_SEQUENCE_MAX_OFF_DRIFT_COUNTS      100LL

#if ((RL_BENCH_TEST_MODE != 0) + (MOTOR_SEQUENCE_TEST_MODE != 0) + \
     (COMMISSIONING_MODE != 0) + (MOTOR_STANDALONE_CYCLE_MODE != 0)) > 1
#error "Select only one motor bench-test mode"
#endif

#if (MOTOR_STANDALONE_CYCLE_MODE != 0) && ((BODY_WEB_PD_MODE != 0) || \
    (BODY_PD_TEST_MODE != 0) || (MOTOR_RESPONSE_TEST_MODE != 0) || (MOTOR_OFF_CYCLE_MODE != 0))
#error "Standalone motor cycle cannot share control/commissioning owners"
#endif

#if (IMU_PD_SHADOW_MODE != 0) && ((COMMISSIONING_MODE == 0) || \
    (RL_BENCH_TEST_MODE != 0) || (MOTOR_SEQUENCE_TEST_MODE != 0))
#error "IMU shadow requires commissioning without automatic motor bench modes"
#endif

#if (MOTOR_RESPONSE_TEST_MODE != 0) && \
    ((COMMISSIONING_MODE == 0) || (IMU_PD_SHADOW_MODE == 0))
#error "Bounded response test requires commissioning with ordinary outputs locked"
#endif

#if (BODY_PD_TEST_MODE != 0) && (MOTOR_RESPONSE_TEST_MODE == 0)
#error "Body feedback trials require the exclusive bounded response driver"
#endif
#if (BODY_WEB_PD_MODE != 0) && ((COMMISSIONING_MODE == 0) || (IMU_PD_SHADOW_MODE == 0))
#error "Web chassis PD requires the estimator/runtime scheduler and exclusive owner"
#endif

/* Web-commanded active suspension. Commands and both IMUs must stay fresh. */
#define ACTIVE_COMMAND_TIMEOUT_MS               500U
#define ACTIVE_CONTROL_PERIOD_MS                 10U
#define ACTIVE_IMU_TIMEOUT_MS                   500U
#define ACTIVE_ARM_SETTLE_MS                    1000U
#define ACTIVE_MAX_DUTY                         0.30f
/* Initial untuned values; keep commissioning mode enabled until validated. */
#define ACTIVE_HEAVE_KP                         0.012f
#define ACTIVE_HEAVE_KD                         0.0015f
#define ACTIVE_ROLL_KP                          1.50f
#define ACTIVE_ROLL_KD                          0.12f
#define ACTIVE_PITCH_KP                         1.50f
#define ACTIVE_PITCH_KD                         0.12f
#define ACTIVE_DERIVATIVE_TAU_S                 0.040f
#define ACTIVE_FILTER_TAU_S                     0.060f
#define ACTIVE_OUTPUT_DEADBAND                  0.030f
#define ACTIVE_COAST_ENTER_DUTY                 0.020f
#define ACTIVE_DRIVE_ENABLE_DUTY                0.050f
#define ACTIVE_OUTPUT_SLEW_PER_S                0.50f
#define ACTIVE_PAIR_SLICE_MS                    20U

/* No-load bell-crank demo, calibrated from 30 deg at 50% for 250 ms. */
#define ACTIVE_DEMO_ANGLE_LIMIT_ENABLED         1
#define ACTIVE_DEMO_FRONT_ONLY                  1
#define ACTIVE_DEMO_SPEED_DPS_AT_FULL_DUTY      240.0f
#define ACTIVE_DEMO_MAX_ABS_ANGLE_DEG           30.0f

#if MOTOR_STANDALONE_CYCLE_MODE != 0
#define MOTOR_MAX_DUTY_DEFAULT                  MOTOR_STANDALONE_DUTY
#define MOTOR_TEST_MAX_DUTY                     MOTOR_STANDALONE_DUTY
#elif (COMMISSIONING_MODE != 0) && (BODY_WEB_PD_MODE != 0)
#define MOTOR_MAX_DUTY_DEFAULT                  BODY_WEB_MAX_DUTY
#define MOTOR_TEST_MAX_DUTY                     BODY_WEB_MAX_DUTY
#elif (COMMISSIONING_MODE != 0) && (MOTOR_RESPONSE_TEST_MODE != 0)
#define MOTOR_MAX_DUTY_DEFAULT                  MOTOR_RESPONSE_MAX_DUTY
#define MOTOR_TEST_MAX_DUTY                     MOTOR_RESPONSE_MAX_DUTY
#elif (COMMISSIONING_MODE != 0)
#define MOTOR_MAX_DUTY_DEFAULT                  COMMISSIONING_MAX_DUTY
#define MOTOR_TEST_MAX_DUTY                     COMMISSIONING_MAX_DUTY
#elif (RL_BENCH_TEST_MODE != 0)
#define MOTOR_MAX_DUTY_DEFAULT                  RL_BENCH_DUTY
#define MOTOR_TEST_MAX_DUTY                     RL_BENCH_DUTY
#elif (MOTOR_SEQUENCE_TEST_MODE != 0)
#define MOTOR_MAX_DUTY_DEFAULT                  MOTOR_SEQUENCE_DUTY
#define MOTOR_TEST_MAX_DUTY                     MOTOR_SEQUENCE_DUTY
#else
#define MOTOR_MAX_DUTY_DEFAULT                  0.30f
#define MOTOR_TEST_MAX_DUTY                     0.30f
#endif
#if MOTOR_STANDALONE_CYCLE_MODE != 0
#define MOTOR_MAX_SIMULTANEOUS_DRIVE            1U
#else
#define MOTOR_MAX_SIMULTANEOUS_DRIVE            2U
#endif
#define MOTOR_ENABLE_SETTLE_MS                  1U
#define MOTOR_REVERSAL_GUARD_TICKS              1U

/* i67 confirmed. 15 vs 17 PPR remains unverified; collect raw counts first. */
#define MOTOR_GEAR_RATIO                        67.0f
#define MOTOR_ENCODER_PPR                       15.0f
#define MOTOR_ENCODER_PPR_CONFIRMED             0
#define MOTOR_ENCODER_X4_MULTIPLIER             4.0f
#define MOTOR_OUTPUT_COUNTS_PER_REV \
  (MOTOR_ENCODER_PPR * MOTOR_ENCODER_X4_MULTIPLIER * MOTOR_GEAR_RATIO)

/* Gross plausibility limit; 100000 cps is about 1490 output rpm at 4020 cpr. */
#define ENCODER_MAX_PLAUSIBLE_CPS                100000.0f
/* Optional tighter per-update limit after bench characterization. */
#define ENCODER_MAX_DELTA_PER_CONTROL_TICK      0U

/* Per-motor values: FL, FR, RL, RR. Confirm signs and limits on the bench. */
#define MOTOR_FL_PWM_SIGN                       1
#define MOTOR_FR_PWM_SIGN                       1
#define MOTOR_RL_PWM_SIGN                       1
#define MOTOR_RR_PWM_SIGN                       1

#define MOTOR_FL_ENCODER_SIGN                   1
#define MOTOR_FR_ENCODER_SIGN                   1
#define MOTOR_RL_ENCODER_SIGN                   1
#define MOTOR_RR_ENCODER_SIGN                   1

/* Unknown mechanical limits remain disabled until measured. */
#define MOTOR_FL_POSITION_MIN_COUNT             0LL
#define MOTOR_FL_POSITION_MAX_COUNT             0LL
#define MOTOR_FR_POSITION_MIN_COUNT             0LL
#define MOTOR_FR_POSITION_MAX_COUNT             0LL
#define MOTOR_RL_POSITION_MIN_COUNT             0LL
#define MOTOR_RL_POSITION_MAX_COUNT             0LL
#define MOTOR_RR_POSITION_MIN_COUNT             0LL
#define MOTOR_RR_POSITION_MAX_COUNT             0LL
#define MOTOR_FL_LIMITS_ENABLED                  0
#define MOTOR_FR_LIMITS_ENABLED                  0
#define MOTOR_RL_LIMITS_ENABLED                  0
#define MOTOR_RR_LIMITS_ENABLED                  0

/* Position gains are zero until the real mechanism is characterized. */
#define MOTOR_FL_PID_KP                          0.0f
#define MOTOR_FL_PID_KI                          0.0f
#define MOTOR_FL_PID_KD                          0.0f
#define MOTOR_FR_PID_KP                          0.0f
#define MOTOR_FR_PID_KI                          0.0f
#define MOTOR_FR_PID_KD                          0.0f
#define MOTOR_RL_PID_KP                          0.0f
#define MOTOR_RL_PID_KI                          0.0f
#define MOTOR_RL_PID_KD                          0.0f
#define MOTOR_RR_PID_KP                          0.0f
#define MOTOR_RR_PID_KI                          0.0f
#define MOTOR_RR_PID_KD                          0.0f
#define MOTOR_PID_INTEGRATOR_LIMIT               0.10f

/* GY-521 MPU6050: software I2C, +/-4 g, +/-500 dps, 100 Hz sampling. */
#define MPU6050_POWER_UP_DELAY_MS                 100U
#define MPU6050_RESET_DELAY_MS                    100U
#define MPU6050_SENSOR_START_DELAY_MS             35U
#define MPU6050_SAMPLE_PERIOD_MS                  10U
#define MPU6050_MONITOR_PERIOD_MS                 100U
#define MPU6050_RETRY_PERIOD_MS                   1000U

/*
 * Active-control frame: +X forward, +Y right, +Z down.
 * Confirmed chassis MPU frame: raw +X right, +Y rear, +Z down. Its stationary
 * specific-force reading is therefore approximately raw [0, 0, -9.81] m/s^2.
 */
#define CHASSIS_IMU_ACCEL_MAP_X                  1U
#define CHASSIS_IMU_ACCEL_MAP_Y                  0U
#define CHASSIS_IMU_ACCEL_MAP_Z                  2U
#define CHASSIS_IMU_ACCEL_SIGN_X                -1
#define CHASSIS_IMU_ACCEL_SIGN_Y                 1
#define CHASSIS_IMU_ACCEL_SIGN_Z                 1
#define CHASSIS_IMU_GYRO_MAP_X                   1U
#define CHASSIS_IMU_GYRO_MAP_Y                   0U
#define CHASSIS_IMU_GYRO_MAP_Z                   2U
#define CHASSIS_IMU_GYRO_SIGN_X                 -1
#define CHASSIS_IMU_GYRO_SIGN_Y                  1
#define CHASSIS_IMU_GYRO_SIGN_Z                  1

/*
 * Confirmed installed seat MPU frame: raw +X left, +Y rear, +Z up.
 * To the same active-control frame (+X forward, +Y right, +Z down), both
 * acceleration and angular rate map as [-raw Y, -raw X, -raw Z].
 * Frame confirmation does not bypass sensor validity/freshness checks.
 * Commissioning and UART telemetry retain the original installed axes.
 */
#define ACTIVE_SEAT_IMU_FRAME_CONFIRMED           1
#define SEAT_IMU_ACCEL_MAP_X                      1U
#define SEAT_IMU_ACCEL_MAP_Y                      0U
#define SEAT_IMU_ACCEL_MAP_Z                      2U
#define SEAT_IMU_ACCEL_SIGN_X                    -1
#define SEAT_IMU_ACCEL_SIGN_Y                    -1
#define SEAT_IMU_ACCEL_SIGN_Z                    -1
#define SEAT_IMU_GYRO_MAP_X                       1U
#define SEAT_IMU_GYRO_MAP_Y                       0U
#define SEAT_IMU_GYRO_MAP_Z                       2U
#define SEAT_IMU_GYRO_SIGN_X                     -1
#define SEAT_IMU_GYRO_SIGN_Y                     -1
#define SEAT_IMU_GYRO_SIGN_Z                     -1

#if (CHASSIS_IMU_ACCEL_MAP_X > 2U) || (CHASSIS_IMU_ACCEL_MAP_Y > 2U) || \
    (CHASSIS_IMU_ACCEL_MAP_Z > 2U) || (CHASSIS_IMU_GYRO_MAP_X > 2U) || \
    (CHASSIS_IMU_GYRO_MAP_Y > 2U) || (CHASSIS_IMU_GYRO_MAP_Z > 2U) || \
    (SEAT_IMU_ACCEL_MAP_X > 2U) || (SEAT_IMU_ACCEL_MAP_Y > 2U) || \
    (SEAT_IMU_ACCEL_MAP_Z > 2U) || (SEAT_IMU_GYRO_MAP_X > 2U) || \
    (SEAT_IMU_GYRO_MAP_Y > 2U) || (SEAT_IMU_GYRO_MAP_Z > 2U)
#error "IMU axis-map index must be 0, 1 or 2"
#endif

#if (COMMISSIONING_MODE == 0) && (MOTOR_SEQUENCE_TEST_MODE == 0) && \
    (RL_BENCH_TEST_MODE == 0) && \
    (ACTIVE_SEAT_IMU_FRAME_CONFIRMED == 0)
#error "Confirm and configure the installed seat IMU frame before active control"
#endif

/* Legacy onboard LSM6DSO driver mapping; retained for source compatibility. */
#define IMU_ACCEL_MAP_X                          0U
#define IMU_ACCEL_MAP_Y                          1U
#define IMU_ACCEL_MAP_Z                          2U
#define IMU_ACCEL_SIGN_X                         1
#define IMU_ACCEL_SIGN_Y                         1
#define IMU_ACCEL_SIGN_Z                         1
#define IMU_GYRO_MAP_X                           0U
#define IMU_GYRO_MAP_Y                           1U
#define IMU_GYRO_MAP_Z                           2U
#define IMU_GYRO_SIGN_X                          1
#define IMU_GYRO_SIGN_Y                          1
#define IMU_GYRO_SIGN_Z                          1

/* Experimental damping gains default to zero: no automatic motion. */
#define IMU_DAMPING_HEAVE_GAIN                   0.0f
#define IMU_DAMPING_ROLL_GAIN                    0.0f
#define IMU_DAMPING_PITCH_GAIN                   0.0f

/* Safety policy. */
#define APP_ARMING_REQUIRED                      1
#define APP_ZERO_CONFIRMATION_REQUIRED           1
#define APP_IMU_REQUIRED_FOR_ARMING              1
#define APP_UNO_REQUIRED_FOR_ARMING              0

#define DEBUG_LOG_TX_BUFFER_SIZE                 4096U
#define DEBUG_CLI_RX_BUFFER_SIZE                 128U
#define DEBUG_CLI_LINE_SIZE                      96U

#endif /* APP_CONFIG_H */
