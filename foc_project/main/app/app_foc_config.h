#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "sdkconfig.h"
#include "hal_mcpwm_motor.h"

// ==================== Active Boot Run Mode Selection ====================
#define BOOT_MODE_M1_CURRENT_TEST       1   // Milestone 1: Dual M0/M1 dq current loop step self-test
#define BOOT_MODE_M2_OBSERVER_BENCH     2   // Milestone 2: Ortega flux observer + PLL benchmark
#define BOOT_MODE_M3_SENSORLESS_IQ      3   // Milestone 3: Scheme A direct sensorless start + Iq spin
#define BOOT_MODE_M4_DUAL_LOOP_TEST     4   // Milestone 4: Dual closed-loop speed+current self-test
#define BOOT_MODE_SERIAL_INTERACTIVE    5   // Milestones 5-6: Safe standby + serial bidirectional speed control

#define APP_ACTIVE_BOOT_MODE            BOOT_MODE_SERIAL_INTERACTIVE

// ==================== Measured 2208 Motor Physical Parameters ====================
#define MOTOR_CURRENT_SENSE_SIGN        1.0f        // Verified against schematic & M0/M1 tests
#define MOTOR_RS_OHM                    8.300f      // Phase resistance (Ohm)
#define MOTOR_LS_HENRY                  0.001310f   // Phase inductance (H = 1.310 mH)
#define MOTOR_FLUX_WB                   0.006780f   // Permanent magnet flux linkage (Wb = 6.780 mWb)
#define INV_DEADTIME_VDT_VOLT           0.040f      // Equivalent inverter deadtime voltage drop (V)
#define MOTOR_POLE_PAIRS                7           // Verified 7 pole pairs (1 mech rev = 7 elec cycles)

// ==================== Control Loop Timing & Math Constants ====================
#define FOC_CONTROL_FREQ_HZ             (PWM_CARRIER_FREQ_HZ / MOTOR_CHANNEL_COUNT) // 8000 Hz per motor
#define FOC_CONTROL_TS_SEC              (1.0f / (float)FOC_CONTROL_FREQ_HZ)         // 125.0 us per motor
#define SPEED_LOOP_DECIMATION           8U                                          // 8000 / 8 = 1000 Hz
#define SPEED_LOOP_TS_SEC               ((float)SPEED_LOOP_DECIMATION * FOC_CONTROL_TS_SEC)
#define CPU_FREQ_MHZ_F                  ((float)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ)

#define SIN_LUT_SIZE                    256
#define MATH_PI_F                       3.14159265358979323846f
#define MATH_HALF_PI_F                  (0.5f * MATH_PI_F)
#define MATH_TWO_PI_F                   (2.0f * MATH_PI_F)
#define MATH_RAD_TO_DEG_F               (180.0f / MATH_PI_F)
#define MATH_SQRT3_F                    1.7320508075688772935f
#define MATH_INV_SQRT3_F                (1.0f / MATH_SQRT3_F)
#define RPM_TO_WE_RAD_S                 (MATH_TWO_PI_F * (float)MOTOR_POLE_PAIRS / 60.0f)
#define WE_RAD_S_TO_RPM                 (60.0f / (MATH_TWO_PI_F * (float)MOTOR_POLE_PAIRS))

// ==================== Inverter & Safety Boundaries ====================
#define PWM_DUTY_MIN_LIMIT              0.02f       // Inline INA240 allows wide 2%-98% linear modulation (+8% voltage)
#define PWM_DUTY_MAX_LIMIT              0.98f
#define VBUS_MODULATION_MAX_RATIO       0.605f      // Mild SVPWM overmodulation (~7.50 V peak) with post-clamp observer feedback
#define VBUS_MIN_SAFE_VOLT              9.0f        // Minimum allowable DC bus voltage (V)
#define VBUS_MAX_SAFE_VOLT              15.0f       // Maximum allowable DC bus voltage (V)
#define CURRENT_OCP_LIMIT_AMP           1.50f       // 3-tick software & ISR overcurrent cutoff (A)
#define CURRENT_OCP_TRIP_TICKS          3           // Consecutive overcurrent samples before latch
#define ZERO_CAL_SAMPLE_COUNT           512         // Per-channel static zero-drift calibration points
#define ZERO_CAL_TARGET_MV              1650.0f     // Nominal ME432AXG bias voltage (mV)
#define ZERO_CAL_MAX_ERR_MV             200.0f      // Allowable bias deviation warning threshold (mV)

// ==================== Current Loop PI & Deadtime Compensation ====================
#define CURRENT_LOOP_BW_HZ              250.0f      // Critically damped bandwidth (>70 deg PM @ 8 kHz)
#define CURRENT_LOOP_BW_RAD_S           (MATH_TWO_PI_F * CURRENT_LOOP_BW_HZ)
#define CURRENT_PI_KP                   (CURRENT_LOOP_BW_RAD_S * MOTOR_LS_HENRY)    // ~2.06 V/A
#define CURRENT_PI_KI                   (CURRENT_LOOP_BW_RAD_S * MOTOR_RS_OHM)      // ~13038 V/(A*s)
#define CURRENT_ID_MAX_AMP              0.60f       // Safe d-axis current clamp (A)
#define CURRENT_IQ_MAX_AMP              0.95f       // High-torque q-axis clamp for strong load rejection (OCP=1.50 A)
#define VDT_COMP_SMOOTH_AMP             0.04f       // Tighter zero-crossing band reduces low-speed 6th-harmonic ripple
#define CURRENT_ADC_LPF_ALPHA           0.75f       // Very light LPF (~1.8 kHz) trims ADC spikes without hurting phase margin

// ==================== Ortega Nonlinear Flux Observer & PLL Parameters ====================
#define OBSERVER_GAMMA_GAIN             3.5e6f      // Balanced radial rate 2*gamma*psi^2 ~ 322 rad/s (rock-solid 180-1000 RPM)
#define OBSERVER_FLUX_SQ_TARGET         (MOTOR_FLUX_WB * MOTOR_FLUX_WB)
#define OBSERVER_ERR_CLAMP_FACTOR       4.0f        // Clamp flux-squared error to +/-4*psi^2
#define OBSERVER_MAX_WE_RAD_S           1500.0f     // Maximum PLL electrical speed clamp (rad/s)
#define PLL_BANDWIDTH_HZ                25.0f       // Critically damped PLL (quiet handover & low-speed ripple)
#define PLL_OMEGA_RAD_S                 (MATH_TWO_PI_F * PLL_BANDWIDTH_HZ)
#define PLL_KP_GAIN                     (1.41421356f * PLL_OMEGA_RAD_S)             // ~222 rad/s
#define PLL_KI_GAIN                     (PLL_OMEGA_RAD_S * PLL_OMEGA_RAD_S)         // ~24674 rad/s^2
#define PLL_SPEED_LPF_ALPHA             0.012f      // Balanced ~15 Hz LPF keeps IF->SL_SPD handover rock-solid

// ==================== Scheme A I/F Low-Speed Startup & Bumpless Ortega Handover ====================
#define ALIGN_TARGET_ID_AMP             0.35f       // Crisp d-axis pre-alignment current (A)
#define ALIGN_DURATION_MS               150U        // Crisp pre-alignment duration from standstill (ms)
#define ALIGN_REVERSAL_MS               100U        // Shortened zero-crossing align for very low target speeds (<250 RPM)
#define ALIGN_START_TICKS               (ALIGN_DURATION_MS * (FOC_CONTROL_FREQ_HZ / 1000U))
#define ALIGN_REVERSAL_TICKS            (ALIGN_REVERSAL_MS * (FOC_CONTROL_FREQ_HZ / 1000U))
#define ALIGN_RS_CAL_TICKS              240U        // Measure warm Rs = Vd/Id over final 30 ms of ALIGN (8 kHz)
#define RS_EST_MIN_OHM                  (0.90f * MOTOR_RS_OHM)  // Safe lower bound for calibrated/adapted Rs
#define RS_EST_MAX_OHM                  (1.35f * MOTOR_RS_OHM)  // Safe upper bound (+35% allows ~85 C copper rise)
#define RS_ONLINE_ADAPT_GAIN            12.0f       // Ultra-slow thermal Rs drift tracking gain (Ohm / (Wb*s))
#define RS_ONLINE_ADAPT_MIN_RPM         250.0f      // Minimum speed for clean online Rs adaptation
#define RS_ONLINE_ADAPT_MIN_IQ_AMP      0.15f       // Minimum active torque current for observable Rs error
#define VBUS_LIVE_POLL_PERIOD_MS        200U        // Refresh Vbus at 5 Hz on Core 0 (low RTC bus load, tracks sag)
#define VBUS_LIVE_EMA_ALPHA             0.25f       // Smooth EMA filter on live Vbus updates

#define IF_HOLD_CURRENT_AMP             0.28f       // Clean low-speed I/F current (18x friction, crisp observer SNR)
#define IF_STARTUP_CURRENT_AMP          0.28f       // Matches hold current: avoids Rs*I drowning back-EMF during handover
#define IF_RAMP_RPM_PER_SEC             700.0f      // Gentle I/F ramp avoids exciting 2208 magnetic-spring resonance
#define IF_DAMP_KP_AMP_PER_RPM          0.0f        // Disabled: shadow observer noise at 60-120 RPM caused twitchy torque kicks
#define IF_DAMP_MAX_IQ_AMP              0.0f        // Kept at 0 so I/F current vector rotates as a pure smooth sinusoid
#define IF_ENTER_RPM                    210.0f      // Slowing below this smoothly blends SL_SPD -> I/F (hysteresis low edge)
#define IF_EXIT_RPM                     300.0f      // Above this (E_bemf = 1.49 V) with locked observer, blend I/F -> SL_SPD
#define IF_MAX_HANDOVER_RPM             320.0f      // Hard cap on open-loop I/F vector speed (never buzz at 730/1000 RPM!)
#define IF_STALL_MIN_VECTOR_RPM         200.0f      // Minimum I/F vector speed to arm out-of-step vibration monitor
#define IF_STALL_MAX_REAL_RPM           65.0f       // Below this real speed while I/F >= 200 RPM means rotor lost step
#define IF_STALL_RESYNC_MS              450U        // Drop vector back to +/-40 RPM to re-catch after 450 ms of slip
#define IF_STALL_FAULT_MS               900U        // Latch dual-motor stall fault if vibration persists
#define IF_STALL_RESYNC_TICKS           (IF_STALL_RESYNC_MS * (FOC_CONTROL_FREQ_HZ / 1000U))
#define IF_STALL_FAULT_TICKS            (IF_STALL_FAULT_MS * (FOC_CONTROL_FREQ_HZ / 1000U))
#define IF_BLEND_MS                     150U        // S-curve cosine cross-fade duration for zero-jerk handover (ms)
#define IF_BLEND_TICKS                  (IF_BLEND_MS * (FOC_CONTROL_FREQ_HZ / 1000U))
#define IF_BLEND_STEP_ALPHA             (1.0f / (float)IF_BLEND_TICKS)
#define IF_LOCK_MIN_FLUX_RATIO          0.65f       // Require solid observer flux magnitude (>=65% psi_f) before handover
#define IF_LOCK_MAX_ANGLE_ERR_RAD       0.52f       // Require tight <=30 deg angle lock (prevents premature noisy switch)
#define IF_LOCK_MAX_SPEED_ERR_RPM       55.0f       // Guarantees real rotor speed >= 245 RPM before leaving I/F
#define IF_LOCK_QUALIFY_TICKS           320U        // Consecutive locked ticks (40 ms @ 8 kHz) before starting blend
#define IF_HANDOVER_IQ_CLAMP_AMP        0.35f       // Safe clamp on bumpless load-torque preload (A)

#define FAST_REV_DIRECT_MIN_RPM         250.0f      // Fly straight through zero speed without ALIGN pause when |target| >= this
#define FAST_REV_ZERO_CROSS_RPM         150.0f      // Trigger strong opposite braking boost based on REAL Est_Rpm crossing
#define FAST_REV_GRACE_MS               350U        // Brief stall-detector grace window during dynamic zero-crossing reversal
#define FAST_REV_CROSS_TORQUE_AMP       0.18f       // Strong opposite-direction torque boost to blast cleanly across 0 RPM (A)
#define STARTUP_IQ_KICK_AMP             0.028f      // Gentle ~1.8x friction preload for direct handover (A)
#define DEFAULT_START_SPEED_RPM         300.0f      // Default speed when issuing bare 'start' command (RPM)
#define SAFE_BARE_START_MIN_RPM         250.0f      // Minimum speed used by bare 'start' to stay in high-efficiency Ortega mode
#define SPEED_MIN_TARGET_RPM            30.0f       // Minimum commanded non-zero speed (30-180 RPM handled smoothly by I/F)
#define SPEED_MAX_TARGET_RPM            1000.0f     // Maximum commanded speed magnitude (RPM)
#define SPEED_ZERO_CROSS_RPM            120.0f      // Threshold for clean dynamic direction reversal (RPM)
#define SPEED_RAMP_RPM_PER_SEC          2800.0f     // Snappy reversal & acceleration ramp rate (RPM/s)
#define SPEED_PI_BETA_SETPOINT          0.65f       // 2-DOF setpoint weight: crisp load rejection with low step overshoot
#define SPEED_PI_KP                     0.00038f    // Higher P stiffness paired with 2-DOF beta=0.65 (no decel ringing)
#define SPEED_PI_KI                     0.00220f    // Stronger I gain for faster load-step recovery
#define TELEMETRY_PRINT_PERIOD_MS       500U        // Periodic telemetry log interval when enabled (ms)
#define FSM_ACTIVE_POLL_DELAY_MS        10U         // Core 0 serial & fault polling slice (ms)

// ==================== Stall & Loss-of-Sync Protection ====================
#define STALL_STARTUP_GRACE_MS          700U        // Startup grace time before stall detection arms
#define STALL_IQ_SAT_THRESH_AMP         0.82f       // High torque saturation threshold scaled for 0.95 A limit & 6.96 V ceiling (A)
#define STALL_MIN_RPM_THRESH            45.0f       // Minimum expected speed when saturated (RPM)
#define STALL_REVERSE_PRODUCT_LIMIT     (-3000.0f)  // Product (Est_Rpm * Ramp_Rpm) indicating wrong-way slip
#define STALL_DETECT_TIMEOUT_MS         800U        // Continuous stall duration before dual-motor fault
#define LOSS_OF_SYNC_RPM_THRESH         85.0f       // Below this in >=260 RPM SL_SPD indicates load dragged into deadzone
#define LOSS_OF_SYNC_IQ_MIN_AMP         0.25f       // Minimum active torque current confirming load dip (not free coast)
#define LOSS_OF_SYNC_RESCUE_MS          160U        // Trigger smooth I/F catch-back quickly before DC observer lockup
#define LOSS_OF_SYNC_MAX_RETRIES        2U          // Max automatic catch-back retries before hard FAULT_LATCHED
#define LOSS_OF_SYNC_RECOVER_OK_MS      1500U       // Healthy SL_SPD duration that clears retry counter

// ==================== Milestone 4 Dual-Loop Speed Self-Test Constants ====================
#define M4_TEST_FWD_RPM                 400.0f      // Milestone 4 forward closed-loop speed target (RPM)
#define M4_TEST_REV_RPM                 (-400.0f)   // Milestone 4 reverse closed-loop speed target (RPM)
#define M4_TEST_SETTLE_MS               2000U       // Settle time for ramp + reversal convergence (ms)
#define M4_TEST_SAMPLE_MS               1200U       // Steady-state ripple measurement window (ms)
#define M4_TEST_MAX_RPM_ERR             15.0f       // Acceptance bound on mean speed error & ripple (RPM)

// ==================== Milestone 1 Current-Loop Self-Test Constants ====================
#define M1_TEST_STEP1_ID_AMP            0.20f       // Current loop step 1 Id target (A)
#define M1_TEST_STEP2_ID_AMP            0.50f       // Current loop step 2 Id target (A)
#define M1_TEST_STEP3_ID_AMP            0.20f       // Current loop step 3 simultaneous Id target (A)
#define M1_TEST_STEP3_IQ_AMP            0.30f       // Current loop step 3 simultaneous Iq target (A)
#define M1_TEST_SETTLE_MS               200U        // Settle delay before averaging steady state (ms)
#define M1_TEST_AVG_MS                  200U        // Steady-state averaging duration (ms)
#define M1_TEST_MAX_ERR_AMP             0.03f       // Acceptance bound on steady-state current error (A)
// ==================== Milestone 2 Observer Benchmark Constants ====================
#define M2_BENCH_VD_VOLT                4.0f        // Damped Vd excitation for smooth observer benchmark (V)
#define M2_BENCH_FWD_RPM                350.0f      // Forward benchmark speed (RPM)
#define M2_BENCH_REV_RPM                (-450.0f)   // Reverse benchmark speed (RPM)
#define M2_BENCH_RAMP_MS                1000U       // Smooth ramp duration (ms)
#define M2_BENCH_SETTLE_MS              1000U       // Mechanical damping settle duration (ms)
#define M2_BENCH_AVG_MS                 600U        // Benchmark sampling window (ms)
#define M2_BENCH_MAX_SPEED_ERR_PCT      5.0f        // Acceptance bound on speed error (%)
#define M2_BENCH_MAX_LOOP_US            55.0f       // Acceptance bound on Core 1 peak loop time (us)

// ==================== Milestone 3 Direct Sensorless Torque Self-Test Constants ====================
#define M3_TEST_FWD_IQ_AMP              0.22f       // Forward direct sensorless torque current (A)
#define M3_TEST_REV_IQ_AMP              (-0.22f)    // Reverse direct sensorless torque current (A)
#define M3_TEST_SPIN_RUN_MS             1800U       // Sensorless self-spin observation duration (ms)
#define M3_TEST_COAST_STOP_MS           700U        // Coast-down interval between forward & reverse (ms)
#define M3_TEST_MIN_LOCK_RPM            180.0f      // Minimum achieved self-spin speed to pass (RPM)

#define SERIAL_CMD_MAX_LEN              96U         // Max command line buffer size

// ==================== Finite State Machine Enumerations ====================

// Real-time control mode per motor executed inside Core 1 (8 kHz)
typedef enum {
    Motor_Mode_Disabled = 0,            // PWM forced LOW, integrators reset
    Motor_Mode_Current_Fixed_Angle,     // Closed-loop dq current PI at commanded fixed electrical angle
    Motor_Mode_Voltage_Open_Spin,       // Damped open-loop Vd spin (Milestone 2 observer benchmark only)
    Motor_Mode_Align_Init_Observer,     // Scheme A: 0.25 s gentle Id align + flux observer initialization
    Motor_Mode_Sensorless_Torque,       // Direct Ortega flux observer + dq current loop (no speed loop)
    Motor_Mode_Sensorless_Speed,        // Full dual-loop: Speed PI + dq current loop + Ortega flux observer
} Motor_Control_Mode_t;

// Hybrid low-speed I/F <-> bumpless S-curve blend <-> Ortega observer sub-state
typedef enum {
    Hybrid_Substate_If_Run = 0,         // Open-loop constant-current I/F rotation (observer tracks in shadow)
    Hybrid_Substate_Blend_To_Obs,       // 120 ms S-curve cosine cross-fade I/F -> Ortega closed-loop
    Hybrid_Substate_Observer_Closed,    // Full Ortega nonlinear flux observer + speed PI + current PI
    Hybrid_Substate_Blend_To_If,        // 120 ms S-curve cosine cross-fade Ortega -> I/F low-speed hold
} Hybrid_Speed_Substate_t;

// Core 1 real-time supervisor finite state machine
typedef enum {
    Core1_State_Wait_Init_Mcpwm = 0,    // Wait for Core 0 request to reserve M0/M1 MCPWM pins
    Core1_State_Wait_Start_Timers,      // Wait for Core 0 to finish Vbus & 4-ch zero calibration
    Core1_State_Running,                // Active 16 kHz interleaved FOC execution
    Core1_State_Stopped,                // Timers stopped cleanly in standby
    Core1_State_Fault_Latched,          // Hardware/software fault latched; both motors forced LOW
} Core1_Realtime_State_t;

// Global fault code enumeration (any fault stops BOTH M0 & M1 and pulls M_EN=0)
typedef enum {
    Fault_Code_None = 0,                // No active fault
    Fault_Code_Vbus_Out_Of_Range,       // DC bus voltage outside 9-15 V safe window
    Fault_Code_Isr_Emergency_Ocp,       // IRAM ISR integer fast OCP (>1.5 A x 3 ticks)
    Fault_Code_Task_Software_Ocp,       // Core 1 FPU exact OCP (>1.5 A x 3 ticks)
    Fault_Code_Motor_Stall,             // Rotor stall / loss-of-sync detected
} System_Fault_Code_t;

// Core 0 top-level application finite state machine
typedef enum {
    System_State_Boot_Init = 0,         // Initialize UART, GPIO, dual MCPWM (force LOW), 4-ch ADC
    System_State_Check_Vbus,            // Verify Vbus in 9-15 V window
    System_State_Calibrate_Zero,        // Enable M_EN + 20 ms + calibrate all 4 INA240 channels
    System_State_Start_Core1_Timers,    // Start 16 kHz interleaved dual MCPWM timers on Core 1
    System_State_Milestone1_Test,       // Milestone 1 automated dual-motor current-loop verification
    System_State_Milestone2_Bench,      // Milestone 2 Ortega flux observer + PLL benchmark
    System_State_Milestone3_Direct_Iq,  // Milestone 3 Scheme A direct sensorless start + torque spin
    System_State_Milestone4_Dual_Loop,  // Milestone 4 dual-loop speed+current PI self-test
    System_State_Standby_Idle,          // Safe standby (M_EN=0, PWM forced LOW, waiting for serial cmds)
    System_State_Running_Active,        // Active serial-controlled dual-motor sensorless operation
    System_State_Safe_Shutdown,         // Controlled shutdown of both motors & M_EN=0
    System_State_Fault_Latched,         // Fault state: both motors OFF, M_EN=0, serial error reported
} System_Fsm_State_t;

// ==================== Shared Telemetry & Cross-Core Control Structures ====================

// Per-motor real-time command written by Core 0 FSM and consumed by Core 1
typedef struct {
    volatile Motor_Control_Mode_t Requested_Mode;   // Commanded real-time control mode
    volatile bool Output_Enable_Request;            // True to release PWM force-low for this motor
    volatile float Target_Id_Amp;                   // Commanded d-axis current reference (A)
    volatile float Target_Iq_Amp;                   // Commanded q-axis current reference (A)
    volatile float Target_Speed_Rpm;                // Commanded mechanical speed reference (RPM)
    volatile float Fixed_Angle_Rad;                 // Commanded electrical angle for fixed-angle mode (rad)
    volatile float Open_Spin_We_Rad_S;              // Commanded electrical speed for M2 benchmark (rad/s)
} Motor_Command_t;

// Per-motor real-time telemetry snapshot read by Core 0
typedef struct {
    Motor_Control_Mode_t Active_Mode;   // Active control mode currently running on Core 1
    float Ia_Amp;                       // Latest Phase A current (A)
    float Ib_Amp;                       // Latest Phase B current (A)
    float Id_Amp;                       // Latest d-axis measured current (A)
    float Iq_Amp;                       // Latest q-axis measured current (A)
    float Id_Ref_Amp;                   // Active d-axis current reference (A)
    float Iq_Ref_Amp;                   // Active q-axis current reference (A)
    float Vd_Volt;                      // Latest d-axis applied voltage (V)
    float Vq_Volt;                      // Latest q-axis applied voltage (V)
    float Elec_Angle_Rad;               // Active electrical angle used in Park/Inv-Park (rad)
    float Obs_Angle_Rad;                // Ortega observer estimated electrical angle (rad)
    float Obs_Angle_Diff_Deg;           // Signed (Elec_Angle - Obs_Angle) in degrees
    float Obs_Speed_Rpm;                // PLL estimated mechanical speed (RPM)
    float Obs_Flux_Mag_Wb;              // Estimated rotor flux linkage magnitude (Wb)
    float Speed_Ramp_Rpm;               // Ramped target speed (RPM)
    bool Align_In_Progress;             // True while Scheme A pre-alignment is active
    Hybrid_Speed_Substate_t Hybrid_State; // Active sub-state inside Sensorless_Speed mode
    float Peak_Id_Amp;                  // Window peak measured Id (A)
    float Peak_Iq_Amp;                  // Window peak measured Iq (A)
    uint32_t Motor_Tick_Count;          // Number of 8 kHz ticks executed in telemetry window
} Motor_Telemetry_t;

// Global timing & fault telemetry snapshot across both motors
typedef struct {
    uint32_t Global_Tick_Count;         // Total 16 kHz interleaved ticks in window
    uint32_t Overrun_Count;             // Missed 16 kHz ticks in window
    float Isr_Avg_Us;                   // Average TEZ ISR execution time (us)
    float Isr_Max_Us;                   // Peak TEZ ISR execution time (us)
    float Loop_Avg_Us;                  // Average end-to-end (ISR entry to compare write) time (us)
    float Loop_Max_Us;                  // Peak end-to-end execution time (us)
    System_Fault_Code_t Fault_Code;     // Active global fault code
    int8_t Fault_Motor_Id;              // Motor channel that triggered fault (-1 if global)
    float Fault_Ia_Amp;                 // Phase A current at fault instant (A)
    float Fault_Ib_Amp;                 // Phase B current at fault instant (A)
    float Fault_Ic_Amp;                 // Phase C current at fault instant (A)
    Motor_Telemetry_t Motors[MOTOR_CHANNEL_COUNT]; // Per-motor live snapshots
} System_Telemetry_t;

// Global cross-core shared control & calibration state
typedef struct {
    // Hardware calibration (populated by Core 0 before starting timers)
    float Adc_Slope_Mv_Per_Lsb;                     // ADC1 linearized slope (mV/LSB)
    float Adc_Offset_Mv;                            // ADC1 linearized offset (mV)
    float Zero_Raw_A[MOTOR_CHANNEL_COUNT];          // Calibrated static zero raw for Phase A per motor
    float Zero_Raw_B[MOTOR_CHANNEL_COUNT];          // Calibrated static zero raw for Phase B per motor
    float Vbus_Volt;                                // Measured DC bus voltage (V)

    // Cross-core lifecycle handshake flags
    volatile bool Request_Core1_Init_Mcpwm;         // Core 0 -> Core 1: initialize Group 0/1 force-LOW
    volatile bool Core1_Mcpwm_Ready;                // Core 1 -> Core 0: dual MCPWM ready
    volatile bool Request_Core1_Start_Timers;       // Core 0 -> Core 1: start 16 kHz timers
    volatile bool Core1_Timers_Running;             // Core 1 -> Core 0: timers running
    volatile bool Request_Core1_Stop_Timers;        // Core 0 -> Core 1: stop timers cleanly
    volatile bool Request_Core1_Clear_Fault;        // Core 0 -> Core 1: reset fault latch

    // Per-motor command mailboxes
    Motor_Command_t Motor_Cmd[MOTOR_CHANNEL_COUNT]; // Commands for M0 and M1

    // Global fault latch (set by Core 1 on OCP/stall; stops BOTH motors)
    volatile bool Fault_Active;                     // True if any fault is latched
    volatile System_Fault_Code_t Fault_Code;        // Latched fault reason
    volatile int8_t Fault_Motor_Id;                 // Faulting motor index (0/1, or -1)
    volatile float Fault_Ia_Amp;                    // Fault instant Phase A current
    volatile float Fault_Ib_Amp;                    // Fault instant Phase B current
    volatile float Fault_Ic_Amp;                    // Fault instant Phase C current
} App_Dual_Foc_Shared_t;
