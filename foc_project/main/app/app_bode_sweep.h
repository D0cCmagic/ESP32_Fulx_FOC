#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "app_foc_config.h"

// ==================== Bode Sine-Sweep Configuration Constants ====================
#define BODE_CUR_POINT_COUNT            18U         // Log-spaced current loop sweep points (10 Hz - 1000 Hz)
#define BODE_SPD_POINT_COUNT            14U         // Log-spaced speed loop sweep points (0.5 Hz - 34 Hz)

#define BODE_CUR_BIAS_ID_AMP            0.25f       // Locking DC d-axis bias current (A)
#define BODE_CUR_SINE_ID_AMP            0.10f       // Small-signal d-axis sine excitation amplitude (A)
#define BODE_CUR_MIN_SETTLE_MS          60U         // Minimum settle window before DFT accumulation (ms)
#define BODE_CUR_SETTLE_CYCLES          4U          // Minimum integer cycles discarded during settle
#define BODE_CUR_MIN_MEASURE_MS         120U        // Minimum DFT measurement window (ms)
#define BODE_CUR_MEASURE_CYCLES         8U          // Minimum integer cycles integrated for DFT
#define BODE_CUR_PREALIGN_MS            250U        // Initial DC rotor locking delay before sweep starts (ms)

#define BODE_SPD_BIAS_RPM               500.0f      // Mid-band sensorless speed operating point (RPM)
#define BODE_SPD_SINE_RPM               80.0f       // Small-signal speed sine excitation amplitude (RPM)
#define BODE_SPD_MIN_SETTLE_MS          200U        // Minimum speed-loop settle window per point (ms)
#define BODE_SPD_SETTLE_CYCLES          2U          // Minimum integer cycles discarded during speed settle
#define BODE_SPD_MIN_MEASURE_MS         400U        // Minimum speed-loop DFT window per point (ms)
#define BODE_SPD_MEASURE_CYCLES_LOW     3U          // Integer cycles integrated for f <= 2 Hz
#define BODE_SPD_MEASURE_CYCLES_HIGH    5U          // Integer cycles integrated for f > 2 Hz
#define BODE_SPD_LOCK_WAIT_MIN_MS       1800U       // Minimum wait for I/F -> SL_SPD spin-up to 500 RPM (ms)
#define BODE_SPD_LOCK_WAIT_TIMEOUT_MS   5500U       // Safety abort timeout if motor fails to lock at 500 RPM (ms)
#define BODE_SPD_LOCK_TOL_RPM           75.0f       // Acceptable speed error around 500 RPM before sweep starts

#define BODE_BW_TARGET_DB               (-3.0f)     // Closed-loop bandwidth crossing threshold (dB)
#define BODE_MIN_SIGNAL_EPS             1e-5f       // Numerical floor to avoid log10(0)

// Sweep target loop type enumeration
typedef enum {
    Bode_Sweep_None = 0,        // No Bode sweep configured
    Bode_Sweep_Current_Id,      // Locked-rotor dq current loop Id_meas / Id_ref
    Bode_Sweep_Speed_Rpm,       // Sensorless closed-loop speed loop Est_Rpm / Ref_Rpm
} Bode_Sweep_Type_t;

// Core 0 Bode sweep supervisor finite state machine
typedef enum {
    Bode_State_Idle = 0,        // Inactive; zero impact on normal FOC operation
    Bode_State_Wait_Settle,     // Pre-aligning rotor (cur) or ramping to 500 RPM SL_SPD (spd)
    Bode_State_Running_Point,   // Waiting for Core 1 single-bin DFT point result
    Bode_State_Finished,        // Sweep ended; Core 0 should park safely
} Bode_Sweep_State_t;

// Core 1 real-time DFT stage enumeration
typedef enum {
    Bode_Core1_Idle = 0,        // No active injection
    Bode_Core1_Hold_Bias,       // Hold constant DC bias while waiting for next frequency
    Bode_Core1_Settle,          // Inject sine wave while discarding transient cycles
    Bode_Core1_Measure,         // Inject sine wave and accumulate orthogonal DFT bins
} Bode_Core1_Stage_t;

// Start a Bode sine-sweep session on one motor channel (called on Core 0)
bool App_Bode_Start_Sweep(Bode_Sweep_Type_t Sweep_Type, uint8_t Motor_Id, App_Dual_Foc_Shared_t *Ctx);

// Abort any active Bode sweep immediately (called on Core 0)
void App_Bode_Abort_Sweep(const char *Reason_Text);

// Return true while a Bode sweep session is active
bool App_Bode_Is_Active(void);

// Poll Core 1 DFT mailbox on Core 0, compute dB/deg, print [BODE] lines; returns true when sweep finishes
bool App_Bode_Poll_And_Process(App_Dual_Foc_Shared_t *Ctx);

// Core 1 IRAM hook: return active d-axis current reference during locked-rotor current sweep
float App_Bode_Get_Current_Ref_Id(uint8_t Motor_Id, float Default_Id_Amp);

// Core 1 IRAM hook: advance phase & accumulate 8 kHz current-loop DFT sample
void App_Bode_Accumulate_Current_Sample(uint8_t Motor_Id, float Id_Ref_Amp, float Id_Meas_Amp);

// Core 1 IRAM hook: return true when speed sine injection is active (bypasses ramp slew clamp)
bool App_Bode_Is_Speed_Injection_Active(uint8_t Motor_Id);

// Core 1 IRAM hook: return active speed reference during speed-loop sweep
float App_Bode_Get_Speed_Ref_Rpm(uint8_t Motor_Id, float Default_Rpm);

// Core 1 IRAM hook: advance phase & accumulate 1 kHz speed-loop DFT sample
void App_Bode_Accumulate_Speed_Sample(uint8_t Motor_Id, float Rpm_Ref, float Rpm_Meas);
