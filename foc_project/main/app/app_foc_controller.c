#include "app_foc_controller.h"
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "hal_adc_sense.h"
#include "hal_mcpwm_motor.h"
#include "app_flux_observer.h"
#include "app_bode_sweep.h"

// Internal per-motor real-time controller state maintained exclusively on Core 1
typedef struct {
    Motor_Control_Mode_t Active_Mode;   // Currently active control mode
    bool Output_Enabled;                // Tracks whether PWM force-low is currently released
    uint32_t Align_Ticks_Remaining;     // Countdown ticks for Scheme A pre-alignment (8 kHz ticks)
    float Align_Vd_Sum_Volt;            // Accumulator for warm Rs = Vd/Id calibration during late ALIGN
    float Align_Id_Sum_Amp;             // Accumulator for measured Id during late ALIGN
    uint32_t Align_Rs_Sample_Count;     // Sample count accumulated for ALIGN Rs estimate
    Hybrid_Speed_Substate_t Hybrid_State; // Active sub-state in hybrid I/F <-> Ortega speed mode
    float If_Angle_Rad;                 // Open-loop I/F rotating electrical angle [0, 2*pi) (rad)
    float If_Speed_Rpm;                 // Ramped mechanical speed of I/F rotating vector (RPM)
    uint32_t If_Lock_Qualify_Count;     // Consecutive observer-locked ticks before starting handover blend
    uint32_t If_Stall_Ticks;            // Continuous out-of-step/vibration ticks during open-loop I/F (8 kHz)
    float Blend_Alpha;                  // Normalized cross-fade progress [0=I/F, 1=Ortega]
    uint32_t Speed_Loop_Divider_Count;  // 8:1 decimation counter for 1 kHz speed loop
    float Speed_Ramp_Rpm;               // Rate-limited mechanical speed reference (RPM)
    float Speed_Pi_Integrator_Amp;      // Speed PI integrator state (A)
    float Speed_Loop_Iq_Cmd_Amp;        // Latest q-axis current command output from 1 kHz speed PI (A)
    uint32_t Startup_Grace_Ms;          // Remaining startup grace window before stall detector arms (ms)
    uint32_t Stall_Counter_Ms;          // Continuous stall condition accumulator (ms)
    uint32_t Loss_Of_Sync_Ms;           // Accumulator for brief load-induced zero-speed dip (ms)
    uint32_t Healthy_Run_Ms;            // Healthy closed-loop run timer to reset rescue retry budget (ms)
    uint8_t Rescue_Retry_Count;         // Number of automatic I/F catch-back rescues used since healthy run
    float Id_Integrator_Volt;           // d-axis current PI integrator state (V)
    float Iq_Integrator_Volt;           // q-axis current PI integrator state (V)
    float Elec_Angle_Rad;               // Current electrical angle used in Park/Inv-Park (rad)
    float Last_V_Alpha_Volt;            // Previous tick (k-1) actual clamped alpha terminal voltage (V)
    float Last_V_Beta_Volt;             // Previous tick (k-1) actual clamped beta terminal voltage (V)
    float Prev2_V_Alpha_Volt;           // Two-ticks-ago (k-2) actual clamped alpha terminal voltage (V)
    float Prev2_V_Beta_Volt;            // Two-ticks-ago (k-2) actual clamped beta terminal voltage (V)
    bool Voltage_Saturated;             // True when inner current loop hit Vmax circle (freezes outer speed PI)
    App_Flux_Observer_t Flux_Observer;  // Ortega nonlinear flux observer + PLL state
    float Last_Ia_Amp;                  // Latest measured Phase A current (A)
    float Last_Ib_Amp;                  // Latest measured Phase B current (A)
    float Filt_Ia_Amp;                  // Lightly filtered Phase A current for smooth low-speed control (A)
    float Filt_Ib_Amp;                  // Lightly filtered Phase B current for smooth low-speed control (A)
    float Last_Id_Amp;                  // Latest measured d-axis current (A)
    float Last_Iq_Amp;                  // Latest measured q-axis current (A)
    float Last_Id_Ref_Amp;              // Latest d-axis current reference (A)
    float Last_Iq_Ref_Amp;              // Latest q-axis current reference (A)
    float Last_Vd_Volt;                 // Latest d-axis applied voltage (V)
    float Last_Vq_Volt;                 // Latest q-axis applied voltage (V)
    float Last_Obs_Angle_Diff_Deg;      // Signed (Elec_Angle - Obs_Angle) in degrees
    float Window_Peak_Id_Amp;           // Peak measured Id inside current telemetry window (A)
    float Window_Peak_Iq_Amp;           // Peak measured Iq inside current telemetry window (A)
    uint32_t Window_Motor_Ticks;        // Number of 8 kHz ticks executed in current window
    int32_t Ocp_Consecutive_Count;      // Consecutive overcurrent samples for this motor
} Motor_Realtime_Runtime_t;

// Global cross-core shared data accessed by Core 0 FSM and Core 1 RT task
static App_Dual_Foc_Shared_t Dual_Foc_Shared = {
    .Adc_Slope_Mv_Per_Lsb = 0.80f,
    .Adc_Offset_Mv = 100.0f,
    .Zero_Raw_A = {2048.0f, 2048.0f},
    .Zero_Raw_B = {2048.0f, 2048.0f},
    .Vbus_Volt = 12.0f,
    .Request_Core1_Init_Mcpwm = false,
    .Core1_Mcpwm_Ready = false,
    .Request_Core1_Start_Timers = false,
    .Core1_Timers_Running = false,
    .Request_Core1_Stop_Timers = false,
    .Request_Core1_Clear_Fault = false,
    .Fault_Active = false,
    .Fault_Code = Fault_Code_None,
    .Fault_Motor_Id = MOTOR_ID_NONE,
};

// Per-motor real-time runtime contexts for M0 and M1
static Motor_Realtime_Runtime_t Motor_Runtime[MOTOR_CHANNEL_COUNT];
// 256-entry single-precision sine lookup table with wrap guard element
static float Sin_Lut_Table[SIN_LUT_SIZE + 1];
// FreeRTOS task handle of Core 1 real-time loop used by TEZ ISR notifications
static TaskHandle_t Core1_Task_Handle = NULL;
// Current state of Core 1 supervisor finite state machine
static Core1_Realtime_State_t Core1_Fsm_State = Core1_State_Wait_Init_Mcpwm;
// Last processed 16 kHz TEZ sequence number for exact overrun detection
static uint32_t Last_Isr_Sequence = 0;

// Spinlock protecting cross-core telemetry snapshot reads
static portMUX_TYPE Telemetry_Spinlock = portMUX_INITIALIZER_UNLOCKED;
// Telemetry window global 16 kHz tick counter
static uint32_t Window_Global_Ticks = 0;
// Telemetry window dropped-tick counter
static uint32_t Window_Overrun_Count = 0;
// Telemetry window ISR duration accumulator (us)
static float Window_Isr_Sum_Us = 0.0f;
// Telemetry window peak ISR duration (us)
static float Window_Isr_Max_Us = 0.0f;
// Telemetry window total end-to-end duration accumulator (us)
static float Window_Loop_Sum_Us = 0.0f;
// Telemetry window peak end-to-end duration (us)
static float Window_Loop_Max_Us = 0.0f;

// Populate 256-point sine lookup table once at startup
static void Init_Sin_Lut_Table(void)
{
    for (int Index = 0; Index <= SIN_LUT_SIZE; Index++) {
        Sin_Lut_Table[Index] = sinf((MATH_TWO_PI_F * (float)Index) / (float)SIN_LUT_SIZE);
    }
}

// Fast linearly interpolated sine and cosine using the 256-entry LUT (zero Flash libm calls)
static inline void Fast_Sin_Cos_Float(float Angle_Rad, float *Out_Sin, float *Out_Cos)
{
    float Index_Float = Angle_Rad * ((float)SIN_LUT_SIZE / MATH_TWO_PI_F);
    int Floor_Idx = (int)Index_Float;
    if ((float)Floor_Idx > Index_Float) {
        Floor_Idx--;
    }
    int Base_Index = Floor_Idx & (SIN_LUT_SIZE - 1);
    float Frac = Index_Float - (float)Floor_Idx;
    *Out_Sin = Sin_Lut_Table[Base_Index] + Frac * (Sin_Lut_Table[Base_Index + 1] - Sin_Lut_Table[Base_Index]);

    int Cos_Index = (Base_Index + (SIN_LUT_SIZE / 4)) & (SIN_LUT_SIZE - 1);
    *Out_Cos = Sin_Lut_Table[Cos_Index] + Frac * (Sin_Lut_Table[Cos_Index + 1] - Sin_Lut_Table[Cos_Index]);
}

// Clamp a float value to [Low_Limit, High_Limit]
static inline float Clamp_Float(float Value, float Low_Limit, float High_Limit)
{
    if (Value < Low_Limit) {
        return Low_Limit;
    }
    if (Value > High_Limit) {
        return High_Limit;
    }
    return Value;
}

// Smooth linear sign function in [-1, +1] for chatter-free inverter deadtime compensation
static inline float Smooth_Sign_Float(float Current_Amp, float Smooth_Band_Amp)
{
    if (Current_Amp >= Smooth_Band_Amp) {
        return 1.0f;
    }
    if (Current_Amp <= -Smooth_Band_Amp) {
        return -1.0f;
    }
    return Current_Amp / Smooth_Band_Amp;
}

// Reset internal integrators and runtime tracking for one motor channel
void IRAM_ATTR App_Foc_Reset_Motor_State(uint8_t Motor_Id)
{
    if (Motor_Id >= MOTOR_CHANNEL_COUNT) {
        return;
    }
    Motor_Runtime[Motor_Id].Align_Ticks_Remaining = 0U;
    Motor_Runtime[Motor_Id].Align_Vd_Sum_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Align_Id_Sum_Amp = 0.0f;
    Motor_Runtime[Motor_Id].Align_Rs_Sample_Count = 0U;
    Motor_Runtime[Motor_Id].Hybrid_State = Hybrid_Substate_If_Run;
    Motor_Runtime[Motor_Id].If_Angle_Rad = 0.0f;
    Motor_Runtime[Motor_Id].If_Speed_Rpm = 0.0f;
    Motor_Runtime[Motor_Id].If_Lock_Qualify_Count = 0U;
    Motor_Runtime[Motor_Id].If_Stall_Ticks = 0U;
    Motor_Runtime[Motor_Id].Blend_Alpha = 0.0f;
    Motor_Runtime[Motor_Id].Speed_Loop_Divider_Count = 0U;
    Motor_Runtime[Motor_Id].Speed_Ramp_Rpm = 0.0f;
    Motor_Runtime[Motor_Id].Speed_Pi_Integrator_Amp = 0.0f;
    Motor_Runtime[Motor_Id].Speed_Loop_Iq_Cmd_Amp = 0.0f;
    Motor_Runtime[Motor_Id].Startup_Grace_Ms = STALL_STARTUP_GRACE_MS;
    Motor_Runtime[Motor_Id].Stall_Counter_Ms = 0U;
    Motor_Runtime[Motor_Id].Loss_Of_Sync_Ms = 0U;
    Motor_Runtime[Motor_Id].Healthy_Run_Ms = 0U;
    Motor_Runtime[Motor_Id].Rescue_Retry_Count = 0U;
    Motor_Runtime[Motor_Id].Id_Integrator_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Iq_Integrator_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Last_V_Alpha_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Last_V_Beta_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Prev2_V_Alpha_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Prev2_V_Beta_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Voltage_Saturated = false;
    Motor_Runtime[Motor_Id].Last_Vd_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Last_Vq_Volt = 0.0f;
    Motor_Runtime[Motor_Id].Last_Obs_Angle_Diff_Deg = 0.0f;
    Motor_Runtime[Motor_Id].Filt_Ia_Amp = 0.0f;
    Motor_Runtime[Motor_Id].Filt_Ib_Amp = 0.0f;
    Motor_Runtime[Motor_Id].Ocp_Consecutive_Count = 0;
    App_Flux_Observer_Init_At_Angle(&Motor_Runtime[Motor_Id].Flux_Observer, 0.0f, 0.0f, 0.0f);
}

// Immediately shut down BOTH M0 & M1 PWM outputs and latch global fault state
static void Latch_Dual_Motor_Fault(System_Fault_Code_t Code,
                                   int8_t Motor_Id,
                                   float Ia_Amp,
                                   float Ib_Amp,
                                   float Ic_Amp)
{
    Hal_Mcpwm_Force_All_Shutdown_Low();
    Hal_Mcpwm_Stop_Dual_Timers();
    Dual_Foc_Shared.Core1_Timers_Running = false;

    for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
        Motor_Runtime[Idx].Output_Enabled = false;
        Motor_Runtime[Idx].Active_Mode = Motor_Mode_Disabled;
        App_Foc_Reset_Motor_State(Idx);
    }

    Dual_Foc_Shared.Fault_Code = Code;
    Dual_Foc_Shared.Fault_Motor_Id = Motor_Id;
    Dual_Foc_Shared.Fault_Ia_Amp = Ia_Amp;
    Dual_Foc_Shared.Fault_Ib_Amp = Ib_Amp;
    Dual_Foc_Shared.Fault_Ic_Amp = Ic_Amp;
    Dual_Foc_Shared.Fault_Active = true;
    Core1_Fsm_State = Core1_State_Fault_Latched;
}

// Return pointer to global cross-core shared structure
App_Dual_Foc_Shared_t *App_Foc_Get_Shared_Context(void)
{
    return &Dual_Foc_Shared;
}

// Clear timing and per-motor peak accumulators at the start of a measurement window
void App_Foc_Reset_Telemetry_Window(void)
{
    portENTER_CRITICAL(&Telemetry_Spinlock);
    Window_Global_Ticks = 0;
    Window_Overrun_Count = 0;
    Window_Isr_Sum_Us = 0.0f;
    Window_Isr_Max_Us = 0.0f;
    Window_Loop_Sum_Us = 0.0f;
    Window_Loop_Max_Us = 0.0f;
    for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
        Motor_Runtime[Idx].Window_Motor_Ticks = 0;
        Motor_Runtime[Idx].Window_Peak_Id_Amp = 0.0f;
        Motor_Runtime[Idx].Window_Peak_Iq_Amp = 0.0f;
    }
    portEXIT_CRITICAL(&Telemetry_Spinlock);
}

// Copy latest dual-motor telemetry atomically and reset window counters
void App_Foc_Read_Telemetry_And_Reset(System_Telemetry_t *Out_Telemetry)
{
    if (Out_Telemetry == NULL) {
        return;
    }

    portENTER_CRITICAL(&Telemetry_Spinlock);
    uint32_t Ticks = Window_Global_Ticks;
    Out_Telemetry->Global_Tick_Count = Ticks;
    Out_Telemetry->Overrun_Count = Window_Overrun_Count;
    Out_Telemetry->Isr_Avg_Us = (Ticks > 0U) ? (Window_Isr_Sum_Us / (float)Ticks) : 0.0f;
    Out_Telemetry->Isr_Max_Us = Window_Isr_Max_Us;
    Out_Telemetry->Loop_Avg_Us = (Ticks > 0U) ? (Window_Loop_Sum_Us / (float)Ticks) : 0.0f;
    Out_Telemetry->Loop_Max_Us = Window_Loop_Max_Us;
    Out_Telemetry->Fault_Code = Dual_Foc_Shared.Fault_Code;
    Out_Telemetry->Fault_Motor_Id = Dual_Foc_Shared.Fault_Motor_Id;
    Out_Telemetry->Fault_Ia_Amp = Dual_Foc_Shared.Fault_Ia_Amp;
    Out_Telemetry->Fault_Ib_Amp = Dual_Foc_Shared.Fault_Ib_Amp;
    Out_Telemetry->Fault_Ic_Amp = Dual_Foc_Shared.Fault_Ic_Amp;

    for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
        Motor_Realtime_Runtime_t *Rt = &Motor_Runtime[Idx];
        Motor_Telemetry_t *Dst = &Out_Telemetry->Motors[Idx];
        Dst->Active_Mode = Rt->Active_Mode;
        Dst->Ia_Amp = Rt->Last_Ia_Amp;
        Dst->Ib_Amp = Rt->Last_Ib_Amp;
        Dst->Id_Amp = Rt->Last_Id_Amp;
        Dst->Iq_Amp = Rt->Last_Iq_Amp;
        Dst->Id_Ref_Amp = Rt->Last_Id_Ref_Amp;
        Dst->Iq_Ref_Amp = Rt->Last_Iq_Ref_Amp;
        Dst->Vd_Volt = Rt->Last_Vd_Volt;
        Dst->Vq_Volt = Rt->Last_Vq_Volt;
        Dst->Elec_Angle_Rad = Rt->Elec_Angle_Rad;
        Dst->Obs_Angle_Rad = Rt->Flux_Observer.Obs_Angle_Rad;
        Dst->Obs_Angle_Diff_Deg = Rt->Last_Obs_Angle_Diff_Deg;
        Dst->Obs_Speed_Rpm = Rt->Flux_Observer.Est_Speed_Rpm;
        Dst->Obs_Flux_Mag_Wb = Rt->Flux_Observer.Est_Flux_Mag_Wb;
        Dst->Speed_Ramp_Rpm = Rt->Speed_Ramp_Rpm;
        Dst->Align_In_Progress = (Rt->Align_Ticks_Remaining > 0U);
        Dst->Hybrid_State = Rt->Hybrid_State;
        Dst->Peak_Id_Amp = Rt->Window_Peak_Id_Amp;
        Dst->Peak_Iq_Amp = Rt->Window_Peak_Iq_Amp;
        Dst->Motor_Tick_Count = Rt->Window_Motor_Ticks;

        Rt->Window_Motor_Ticks = 0;
        Rt->Window_Peak_Id_Amp = 0.0f;
        Rt->Window_Peak_Iq_Amp = 0.0f;
    }

    Window_Global_Ticks = 0;
    Window_Overrun_Count = 0;
    Window_Isr_Sum_Us = 0.0f;
    Window_Isr_Max_Us = 0.0f;
    Window_Loop_Sum_Us = 0.0f;
    Window_Loop_Max_Us = 0.0f;
    portEXIT_CRITICAL(&Telemetry_Spinlock);
}

// Initialize Core 1 real-time controller state before entering the infinite loop
void App_Foc_Controller_Init(void)
{
    Init_Sin_Lut_Table();
    Core1_Task_Handle = xTaskGetCurrentTaskHandle();
    Core1_Fsm_State = Core1_State_Wait_Init_Mcpwm;
    Last_Isr_Sequence = 0;

    for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
        Motor_Runtime[Idx].Active_Mode = Motor_Mode_Disabled;
        Motor_Runtime[Idx].Output_Enabled = false;
        Motor_Runtime[Idx].Elec_Angle_Rad = 0.0f;
        App_Foc_Reset_Motor_State(Idx);
    }

    // Warm up libm atan2f/sqrtf into instruction cache before 16 kHz timers start (zero tick-1 overrun)
    App_Flux_Observer_t Warmup_Obs = {0};
    App_Flux_Observer_Init_At_Angle(&Warmup_Obs, 0.0f, 0.0f, 0.0f);
    App_Flux_Observer_Update(&Warmup_Obs, 1.0f, 0.5f, 0.1f, 0.05f, FOC_CONTROL_TS_SEC);
    App_Foc_Reset_Telemetry_Window();
}

// Wrap electrical angle into [0, 2*pi) inside IRAM
static inline float Wrap_Angle_Zero_To_Two_Pi_Fast(float Angle_Rad)
{
    while (Angle_Rad >= MATH_TWO_PI_F) {
        Angle_Rad -= MATH_TWO_PI_F;
    }
    while (Angle_Rad < 0.0f) {
        Angle_Rad += MATH_TWO_PI_F;
    }
    return Angle_Rad;
}

// Fast IRAM-safe arcsine approximation valid for |x| <= 0.75 (error < 0.6 deg, zero Flash libm call)
static inline float Fast_Asin_Clamped_Iram(float X_Val)
{
    float X = Clamp_Float(X_Val, -0.75f, 0.75f);
    float X2 = X * X;
    return X * (1.0f + X2 * ((1.0f / 6.0f) + X2 * (3.0f / 40.0f)));
}

// Compute C1-continuous cosine S-curve weight in [0, 1] with zero slope at both ends
static inline float Smooth_Cosine_Blend_Weight(float Alpha)
{
    float Clamped = Clamp_Float(Alpha, 0.0f, 1.0f);
    float Sin_Unused = 0.0f;
    float Cos_Val = 1.0f;
    Fast_Sin_Cos_Float(MATH_PI_F * Clamped, &Sin_Unused, &Cos_Val);
    return 0.5f * (1.0f - Cos_Val);
}

// Run 1 kHz outer speed PI, smooth ramp generator, zero-crossing reversal, and stall detection
static bool IRAM_ATTR Run_Speed_Loop_1khz(uint8_t Motor_Id,
                                Motor_Realtime_Runtime_t *Rt,
                                const Motor_Command_t *Cmd,
                                float Ia_Amp,
                                float Ib_Amp,
                                float Ic_Amp)
{
    float Target_Rpm = Clamp_Float(Cmd->Target_Speed_Rpm, -SPEED_MAX_TARGET_RPM, SPEED_MAX_TARGET_RPM);
    if (fabsf(Target_Rpm) < SPEED_MIN_TARGET_RPM && fabsf(Target_Rpm) > 1.0f) {
        Target_Rpm = (Target_Rpm >= 0.0f) ? SPEED_MIN_TARGET_RPM : -SPEED_MIN_TARGET_RPM;
    }

    // Small-signal Bode speed sweep bypasses slew clamp so >5.5 Hz sine waves are undistorted
    bool Bode_Spd_Active = (Rt->Hybrid_State == Hybrid_Substate_Observer_Closed) &&
                           App_Bode_Is_Speed_Injection_Active(Motor_Id);
    if (Bode_Spd_Active) {
        Target_Rpm = Clamp_Float(App_Bode_Get_Speed_Ref_Rpm(Motor_Id, Target_Rpm),
                                 -SPEED_MAX_TARGET_RPM, SPEED_MAX_TARGET_RPM);
        Rt->Speed_Ramp_Rpm = Target_Rpm;
    } else {
        // Smooth acceleration/deceleration ramp
        float Max_Step_Rpm = SPEED_RAMP_RPM_PER_SEC * SPEED_LOOP_TS_SEC;
        float Rpm_Diff = Target_Rpm - Rt->Speed_Ramp_Rpm;
        if (Rpm_Diff > Max_Step_Rpm) {
            Rt->Speed_Ramp_Rpm += Max_Step_Rpm;
        } else if (Rpm_Diff < -Max_Step_Rpm) {
            Rt->Speed_Ramp_Rpm -= Max_Step_Rpm;
        } else {
            Rt->Speed_Ramp_Rpm = Target_Rpm;
        }
    }

    // Read real observer speed before checking dynamic zero-crossing reversal
    float Est_Rpm = Rt->Flux_Observer.Est_Speed_Rpm;
    if (Bode_Spd_Active) {
        App_Bode_Accumulate_Speed_Sample(Motor_Id, Rt->Speed_Ramp_Rpm, Est_Rpm);
    }

    // Fast fly-through zero-crossing reversal triggered by REAL Est_Rpm (or ramp) entering deadzone
    if (Rt->Hybrid_State == Hybrid_Substate_Observer_Closed) {
        bool Want_Opposite_Dir = (Target_Rpm * Rt->Speed_Ramp_Rpm < 0.0f);
        bool Near_Zero_Speed = (fabsf(Est_Rpm) <= FAST_REV_ZERO_CROSS_RPM) ||
                               (fabsf(Rt->Speed_Ramp_Rpm) <= SPEED_ZERO_CROSS_RPM);
        if (Want_Opposite_Dir && Near_Zero_Speed) {
            if (fabsf(Target_Rpm) >= FAST_REV_DIRECT_MIN_RPM) {
                float New_Dir = (Target_Rpm >= 0.0f) ? 1.0f : -1.0f;
                // Scale post-zero torque to target magnitude so +1000->-330 never slams past -330 RPM
                float Cross_Amp = (fabsf(Target_Rpm) > 550.0f)
                                  ? FAST_REV_CROSS_TORQUE_AMP
                                  : (0.5f * FAST_REV_CROSS_TORQUE_AMP);
                float Boost_Iq = New_Dir * Cross_Amp;
                Rt->Speed_Ramp_Rpm = New_Dir * SPEED_ZERO_CROSS_RPM;
                Rt->Speed_Pi_Integrator_Amp = Boost_Iq;
                Rt->Speed_Loop_Iq_Cmd_Amp = Clamp_Float(Boost_Iq,
                                                        -CURRENT_IQ_MAX_AMP,
                                                        CURRENT_IQ_MAX_AMP);
                Rt->Startup_Grace_Ms = FAST_REV_GRACE_MS;
                Rt->Stall_Counter_Ms = 0U;
                return true;
            }
            // Low-speed opposite target: preload I/F load angle and S-curve blend seamlessly
            float Load_Lead_Rad = Fast_Asin_Clamped_Iram(Rt->Speed_Loop_Iq_Cmd_Amp / IF_HOLD_CURRENT_AMP);
            Rt->If_Angle_Rad = Wrap_Angle_Zero_To_Two_Pi_Fast(Rt->Flux_Observer.Obs_Angle_Rad + Load_Lead_Rad);
            Rt->If_Speed_Rpm = Est_Rpm;
            Rt->Blend_Alpha = 1.0f;
            Rt->If_Lock_Qualify_Count = 0U;
            Rt->If_Stall_Ticks = 0U;
            Rt->Hybrid_State = Hybrid_Substate_Blend_To_If;
            Rt->Stall_Counter_Ms = 0U;
            return true;
        }
    }

    // 2-DOF Speed PI (weighted proportional setpoint minimizes step/decel overshoot while keeping high stiffness)
    float Speed_Err_Rpm = Rt->Speed_Ramp_Rpm - Est_Rpm;
    float Prop_Err_Rpm = (SPEED_PI_BETA_SETPOINT * Rt->Speed_Ramp_Rpm) - Est_Rpm;
    float Iq_Unsat = SPEED_PI_KP * Prop_Err_Rpm + Rt->Speed_Pi_Integrator_Amp;
    float Iq_Clamped = Clamp_Float(Iq_Unsat, -CURRENT_IQ_MAX_AMP, CURRENT_IQ_MAX_AMP);
    bool Speed_Saturated = (Iq_Clamped != Iq_Unsat);

    bool Freeze_Upward_Int = (Speed_Saturated || Rt->Voltage_Saturated);
    if (!Freeze_Upward_Int || (Speed_Err_Rpm * Iq_Clamped < 0.0f)) {
        Rt->Speed_Pi_Integrator_Amp = Clamp_Float(
            Rt->Speed_Pi_Integrator_Amp + SPEED_PI_KI * SPEED_LOOP_TS_SEC * Speed_Err_Rpm,
            -CURRENT_IQ_MAX_AMP,
            CURRENT_IQ_MAX_AMP);
    }
    Rt->Speed_Loop_Iq_Cmd_Amp = Iq_Clamped;

    // Stall & loss-of-sync monitor (only armed in full closed-loop Ortega mode)
    if (Rt->Hybrid_State != Hybrid_Substate_Observer_Closed) {
        Rt->Stall_Counter_Ms = 0U;
        Rt->Loss_Of_Sync_Ms = 0U;
        return true;
    }
    if (Rt->Startup_Grace_Ms > 0U) {
        Rt->Startup_Grace_Ms--;
        Rt->Stall_Counter_Ms = 0U;
        Rt->Loss_Of_Sync_Ms = 0U;
    } else if (fabsf(Rt->Speed_Ramp_Rpm) >= SPEED_ZERO_CROSS_RPM) {
        // Auto-rescue: if heavy load briefly drags rotor into zero-speed deadzone, catch back with I/F
        if (fabsf(Target_Rpm) >= IF_EXIT_RPM &&
            fabsf(Est_Rpm) < LOSS_OF_SYNC_RPM_THRESH &&
            fabsf(Iq_Clamped) >= LOSS_OF_SYNC_IQ_MIN_AMP) {
            Rt->Healthy_Run_Ms = 0U;
            Rt->Loss_Of_Sync_Ms++;
            if (Rt->Loss_Of_Sync_Ms >= LOSS_OF_SYNC_RESCUE_MS &&
                Rt->Rescue_Retry_Count < LOSS_OF_SYNC_MAX_RETRIES) {
                Rt->Rescue_Retry_Count++;
                Rt->Loss_Of_Sync_Ms = 0U;
                Rt->Stall_Counter_Ms = 0U;
                Rt->If_Angle_Rad = Rt->Flux_Observer.Obs_Angle_Rad;
                Rt->If_Speed_Rpm = (Target_Rpm >= 0.0f) ? 40.0f : -40.0f;
                Rt->If_Lock_Qualify_Count = 0U;
                Rt->If_Stall_Ticks = 0U;
                Rt->Blend_Alpha = 0.0f;
                Rt->Speed_Pi_Integrator_Amp = 0.0f;
                Rt->Speed_Loop_Iq_Cmd_Amp = 0.0f;
                Rt->Hybrid_State = Hybrid_Substate_If_Run;
                return true;
            }
        } else {
            Rt->Loss_Of_Sync_Ms = 0U;
            if (fabsf(Est_Rpm) >= 200.0f && fabsf(Iq_Clamped) < STALL_IQ_SAT_THRESH_AMP) {
                Rt->Healthy_Run_Ms++;
                if (Rt->Healthy_Run_Ms >= LOSS_OF_SYNC_RECOVER_OK_MS) {
                    Rt->Rescue_Retry_Count = 0U;
                    Rt->Healthy_Run_Ms = 0U;
                }
            }
        }

        bool High_Torque_Low_Speed = (fabsf(Iq_Clamped) >= STALL_IQ_SAT_THRESH_AMP) &&
                                     (fabsf(Est_Rpm) < STALL_MIN_RPM_THRESH);
        bool Wrong_Way_Slip = (Est_Rpm * Rt->Speed_Ramp_Rpm < STALL_REVERSE_PRODUCT_LIMIT) &&
                              (fabsf(Iq_Clamped) >= STALL_IQ_SAT_THRESH_AMP);
        if (High_Torque_Low_Speed || Wrong_Way_Slip) {
            Rt->Stall_Counter_Ms++;
            if (Rt->Stall_Counter_Ms >= STALL_DETECT_TIMEOUT_MS) {
                Latch_Dual_Motor_Fault(Fault_Code_Motor_Stall, (int8_t)Motor_Id, Ia_Amp, Ib_Amp, Ic_Amp);
                return false;
            }
        } else if (Rt->Stall_Counter_Ms > 0U) {
            Rt->Stall_Counter_Ms--;
        }
    } else {
        Rt->Stall_Counter_Ms = 0U;
    }
    return true;
}

// Execute one 8 kHz real-time FOC tick for the interleaved motor sampled by the TEZ ISR
static void IRAM_ATTR Execute_Interleaved_Motor_Tick(uint32_t Notify_Count)
{
    Hal_Mcpwm_Isr_Frame_t Isr_Frame = {0};
    Hal_Mcpwm_Read_Latest_Isr_Frame(&Isr_Frame);

    uint32_t Missed_Ticks = 0;
    if (Last_Isr_Sequence != 0U) {
        uint32_t Seq_Delta = Isr_Frame.Sequence_Number - Last_Isr_Sequence;
        if (Seq_Delta > 1U) {
            Missed_Ticks = Seq_Delta - 1U;
        }
    }
    if (Notify_Count > 1U && (Notify_Count - 1U) > Missed_Ticks) {
        Missed_Ticks = Notify_Count - 1U;
    }
    Last_Isr_Sequence = Isr_Frame.Sequence_Number;

    uint8_t Motor_Id = Isr_Frame.Motor_Id;
    if (Motor_Id >= MOTOR_CHANNEL_COUNT) {
        return;
    }

    Motor_Realtime_Runtime_t *Rt = &Motor_Runtime[Motor_Id];
    Motor_Command_t *Cmd = &Dual_Foc_Shared.Motor_Cmd[Motor_Id];

    // 1. Convert raw SAR1 counts to phase currents (A) using Core 1 FPU
    float Scale_Amp_Per_Lsb = (Dual_Foc_Shared.Adc_Slope_Mv_Per_Lsb / CURRENT_SENSE_MV_PER_A) * MOTOR_CURRENT_SENSE_SIGN;
    float Ia_Raw_Amp = ((float)Isr_Frame.Raw_Phase_A - Dual_Foc_Shared.Zero_Raw_A[Motor_Id]) * Scale_Amp_Per_Lsb;
    float Ib_Raw_Amp = ((float)Isr_Frame.Raw_Phase_B - Dual_Foc_Shared.Zero_Raw_B[Motor_Id]) * Scale_Amp_Per_Lsb;
    float Ic_Raw_Amp = -(Ia_Raw_Amp + Ib_Raw_Amp);

    // Light first-order LPF reduces ESP32 ADC1 noise spikes while raw values still guard OCP
    Rt->Filt_Ia_Amp += CURRENT_ADC_LPF_ALPHA * (Ia_Raw_Amp - Rt->Filt_Ia_Amp);
    Rt->Filt_Ib_Amp += CURRENT_ADC_LPF_ALPHA * (Ib_Raw_Amp - Rt->Filt_Ib_Amp);
    float Ia_Amp = Rt->Filt_Ia_Amp;
    float Ib_Amp = Rt->Filt_Ib_Amp;
    float Ic_Amp = -(Ia_Amp + Ib_Amp);

    // 2. Check ISR integer fast OCP or exact 3-tick float OCP on RAW currents (trips BOTH motors)
    if (Isr_Frame.Emergency_Ocp_Tripped) {
        Latch_Dual_Motor_Fault(Fault_Code_Isr_Emergency_Ocp,
                               Isr_Frame.Emergency_Ocp_Motor_Id,
                               Ia_Raw_Amp, Ib_Raw_Amp, Ic_Raw_Amp);
        return;
    }

    // Apply per-motor output enable / disable transitions cleanly on Core 1
    bool Want_Output = Cmd->Output_Enable_Request && (Cmd->Requested_Mode != Motor_Mode_Disabled);
    if (Want_Output != Rt->Output_Enabled) {
        if (!Want_Output) {
            Hal_Mcpwm_Set_Motor_Output_Enable(Motor_Id, false);
            Hal_Mcpwm_Set_Compare_Ticks(Motor_Id, PWM_ZERO_CMP_TICKS, PWM_ZERO_CMP_TICKS, PWM_ZERO_CMP_TICKS);
            App_Foc_Reset_Motor_State(Motor_Id);
            Rt->Output_Enabled = false;
        } else {
            App_Foc_Reset_Motor_State(Motor_Id);
            Hal_Mcpwm_Set_Compare_Ticks(Motor_Id, PWM_ZERO_CMP_TICKS, PWM_ZERO_CMP_TICKS, PWM_ZERO_CMP_TICKS);
            Hal_Mcpwm_Set_Motor_Output_Enable(Motor_Id, true);
            Rt->Output_Enabled = true;
        }
    }

    if (Rt->Output_Enabled) {
        if (fabsf(Ia_Raw_Amp) > CURRENT_OCP_LIMIT_AMP ||
            fabsf(Ib_Raw_Amp) > CURRENT_OCP_LIMIT_AMP ||
            fabsf(Ic_Raw_Amp) > CURRENT_OCP_LIMIT_AMP) {
            Rt->Ocp_Consecutive_Count++;
            if (Rt->Ocp_Consecutive_Count >= CURRENT_OCP_TRIP_TICKS) {
                Latch_Dual_Motor_Fault(Fault_Code_Task_Software_Ocp,
                                       (int8_t)Motor_Id,
                                       Ia_Raw_Amp, Ib_Raw_Amp, Ic_Raw_Amp);
                return;
            }
        } else {
            Rt->Ocp_Consecutive_Count = 0;
        }
    } else {
        Rt->Ocp_Consecutive_Count = 0;
    }

    // 3. Synchronize mode & internal Scheme A pre-alignment FSM
    Motor_Control_Mode_t Mode_Now = Cmd->Requested_Mode;
    if (Mode_Now != Rt->Active_Mode) {
        if (Mode_Now == Motor_Mode_Disabled) {
            App_Foc_Reset_Motor_State(Motor_Id);
        } else if (Mode_Now == Motor_Mode_Sensorless_Speed &&
                   Rt->Active_Mode != Motor_Mode_Sensorless_Speed &&
                   Rt->Active_Mode != Motor_Mode_Sensorless_Torque) {
            // Scheme A: automatic 0.25 s gentle alignment at 0 deg before direct sensorless speed loop
            App_Foc_Reset_Motor_State(Motor_Id);
            Rt->Align_Ticks_Remaining = ALIGN_START_TICKS;
        }
        Rt->Active_Mode = Mode_Now;
    }

    // Track whether Scheme A pre-alignment is actively running inside Sensorless_Speed mode
    bool In_Scheme_A_Align = (Mode_Now == Motor_Mode_Align_Init_Observer) ||
                             (Mode_Now == Motor_Mode_Sensorless_Speed && Rt->Align_Ticks_Remaining > 0U);
    if (Mode_Now == Motor_Mode_Sensorless_Speed && Rt->Align_Ticks_Remaining > 0U) {
        Rt->Align_Ticks_Remaining--;
        if (Rt->Align_Ticks_Remaining == 0U) {
            // Finalize hot-start Rs = Vd / Id calibration before releasing ALIGN into I/F ramp
            if (Rt->Align_Rs_Sample_Count >= (ALIGN_RS_CAL_TICKS / 2U) && Rt->Align_Id_Sum_Amp > 1.0f) {
                float Rs_Meas = Rt->Align_Vd_Sum_Volt / Rt->Align_Id_Sum_Amp;
                Rt->Flux_Observer.Rs_Est_Ohm = Clamp_Float(Rs_Meas, RS_EST_MIN_OHM, RS_EST_MAX_OHM);
            }
            Rt->Align_Vd_Sum_Volt = 0.0f;
            Rt->Align_Id_Sum_Amp = 0.0f;
            Rt->Align_Rs_Sample_Count = 0U;

            // Smooth handover from pre-align (0 deg) directly into I/F low-speed ramp (observer runs in shadow)
            Rt->Hybrid_State = Hybrid_Substate_If_Run;
            Rt->If_Angle_Rad = 0.0f;
            Rt->If_Speed_Rpm = 0.0f;
            Rt->If_Lock_Qualify_Count = 0U;
            Rt->If_Stall_Ticks = 0U;
            Rt->Blend_Alpha = 0.0f;
            Rt->Speed_Ramp_Rpm = 0.0f;
            Rt->Speed_Pi_Integrator_Amp = 0.0f;
            Rt->Speed_Loop_Iq_Cmd_Amp = 0.0f;
            Rt->Speed_Loop_Divider_Count = 0U;
            Rt->Startup_Grace_Ms = STALL_STARTUP_GRACE_MS;
            Rt->Stall_Counter_Ms = 0U;
        }
    }

    float Theta_Rad = Rt->Elec_Angle_Rad;
    float We_Decouple_Rad_S = 0.0f;
    float Hybrid_Blend_Weight = 1.0f; // 0 = pure I/F, 1 = pure Ortega closed-loop

    if (Mode_Now == Motor_Mode_Current_Fixed_Angle || In_Scheme_A_Align) {
        Theta_Rad = In_Scheme_A_Align ? 0.0f : Cmd->Fixed_Angle_Rad;
        Rt->Elec_Angle_Rad = Theta_Rad;
    } else if (Mode_Now == Motor_Mode_Voltage_Open_Spin) {
        We_Decouple_Rad_S = Cmd->Open_Spin_We_Rad_S;
        Theta_Rad = Wrap_Angle_Zero_To_Two_Pi_Fast(Theta_Rad + We_Decouple_Rad_S * FOC_CONTROL_TS_SEC);
        Rt->Elec_Angle_Rad = Theta_Rad;
    } else if (Mode_Now == Motor_Mode_Sensorless_Torque) {
        Theta_Rad = Rt->Flux_Observer.Obs_Angle_Rad;
        We_Decouple_Rad_S = Rt->Flux_Observer.Est_We_Filt_Rad_S;
        Rt->Elec_Angle_Rad = Theta_Rad;
    } else if (Mode_Now == Motor_Mode_Sensorless_Speed) {
        float Target_Rpm = Clamp_Float(Cmd->Target_Speed_Rpm, -SPEED_MAX_TARGET_RPM, SPEED_MAX_TARGET_RPM);
        float Obs_Angle = Rt->Flux_Observer.Obs_Angle_Rad;
        float Obs_Rpm = Rt->Flux_Observer.Est_Speed_Rpm;
        float Obs_Flux = Rt->Flux_Observer.Est_Flux_Mag_Wb;

        // Advance I/F vector smoothly, HARD-CAPPED at IF_MAX_HANDOVER_RPM (never buzz open-loop at 730/1000 RPM)
        if (Rt->Hybrid_State != Hybrid_Substate_Observer_Closed) {
            float If_Target_Rpm = Clamp_Float(Target_Rpm, -IF_MAX_HANDOVER_RPM, IF_MAX_HANDOVER_RPM);
            if (Rt->Hybrid_State == Hybrid_Substate_Blend_To_If && fabsf(Target_Rpm) >= IF_ENTER_RPM) {
                If_Target_Rpm = (Target_Rpm >= 0.0f) ? IF_ENTER_RPM : -IF_ENTER_RPM;
            }
            float If_Step_Rpm = IF_RAMP_RPM_PER_SEC * FOC_CONTROL_TS_SEC;
            float If_Err = If_Target_Rpm - Rt->If_Speed_Rpm;
            if (If_Err > If_Step_Rpm) {
                Rt->If_Speed_Rpm += If_Step_Rpm;
            } else if (If_Err < -If_Step_Rpm) {
                Rt->If_Speed_Rpm -= If_Step_Rpm;
            } else {
                Rt->If_Speed_Rpm = If_Target_Rpm;
            }
            Rt->If_Angle_Rad = Wrap_Angle_Zero_To_Two_Pi_Fast(
                Rt->If_Angle_Rad + (Rt->If_Speed_Rpm * RPM_TO_WE_RAD_S) * FOC_CONTROL_TS_SEC);
        }

        switch (Rt->Hybrid_State) {
        case Hybrid_Substate_If_Run: {
            Hybrid_Blend_Weight = 0.0f;
            Theta_Rad = Rt->If_Angle_Rad;
            We_Decouple_Rad_S = Rt->If_Speed_Rpm * RPM_TO_WE_RAD_S;

            // Open-loop I/F out-of-step & vibration guard: re-catch once or latch dual-motor stall fault
            bool If_Rotor_Lost_Step = (fabsf(Rt->If_Speed_Rpm) >= IF_STALL_MIN_VECTOR_RPM) &&
                                      ((fabsf(Obs_Rpm) < IF_STALL_MAX_REAL_RPM) ||
                                       ((Obs_Rpm * Rt->If_Speed_Rpm) < 0.0f));
            if (If_Rotor_Lost_Step) {
                Rt->If_Stall_Ticks++;
                if (Rt->If_Stall_Ticks >= IF_STALL_RESYNC_TICKS &&
                    Rt->Rescue_Retry_Count < LOSS_OF_SYNC_MAX_RETRIES) {
                    // Drop open-loop vector frequency back to a catchable low speed before trying again
                    Rt->Rescue_Retry_Count++;
                    Rt->If_Stall_Ticks = 0U;
                    Rt->If_Lock_Qualify_Count = 0U;
                    Rt->If_Angle_Rad = Obs_Angle;
                    Rt->If_Speed_Rpm = (Rt->If_Speed_Rpm >= 0.0f) ? 40.0f : -40.0f;
                    break;
                }
                if (Rt->If_Stall_Ticks >= IF_STALL_FAULT_TICKS) {
                    Latch_Dual_Motor_Fault(Fault_Code_Motor_Stall,
                                           (int8_t)Motor_Id,
                                           Ia_Raw_Amp, Ib_Raw_Amp, Ic_Raw_Amp);
                    return;
                }
            } else if (Rt->If_Stall_Ticks > 0U) {
                Rt->If_Stall_Ticks--;
            }

            // Qualify smooth observer lock + real rotor speed match before bumpless I/F -> Ortega cross-fade
            float Angle_Err = App_Flux_Observer_Wrap_Angle_Diff(Obs_Angle, Rt->If_Angle_Rad);
            bool Speed_Matched = (Obs_Rpm * Rt->If_Speed_Rpm > 0.0f) &&
                                 (fabsf(Obs_Rpm - Rt->If_Speed_Rpm) <= IF_LOCK_MAX_SPEED_ERR_RPM);
            bool Can_Handover = (fabsf(Target_Rpm) >= IF_EXIT_RPM) &&
                                (fabsf(Rt->If_Speed_Rpm) >= IF_EXIT_RPM) &&
                                (Rt->If_Speed_Rpm * Target_Rpm > 0.0f) &&
                                (Obs_Flux >= (IF_LOCK_MIN_FLUX_RATIO * MOTOR_FLUX_WB)) &&
                                (fabsf(Angle_Err) <= IF_LOCK_MAX_ANGLE_ERR_RAD) &&
                                Speed_Matched;
            if (Can_Handover) {
                Rt->If_Lock_Qualify_Count++;
                if (Rt->If_Lock_Qualify_Count >= IF_LOCK_QUALIFY_TICKS) {
                    // Bumpless torque preload: project I/F load angle onto q-axis, strictly SAME sign as motion
                    // (never allow a negative overshoot swing in I/F to preload reverse braking torque!)
                    float Active_If_Amp = (fabsf(Target_Rpm) >= IF_EXIT_RPM) ? IF_STARTUP_CURRENT_AMP : IF_HOLD_CURRENT_AMP;
                    float Sin_Delta = 0.0f;
                    float Cos_Unused = 1.0f;
                    float Lead_Rad = App_Flux_Observer_Wrap_Angle_Diff(Rt->If_Angle_Rad, Obs_Angle);
                    Fast_Sin_Cos_Float(Lead_Rad, &Sin_Delta, &Cos_Unused);
                    float Preload_Iq = Clamp_Float(Active_If_Amp * Sin_Delta,
                                                   -IF_HANDOVER_IQ_CLAMP_AMP,
                                                   IF_HANDOVER_IQ_CLAMP_AMP);
                    if (Target_Rpm >= 0.0f) {
                        if (Preload_Iq < STARTUP_IQ_KICK_AMP) {
                            Preload_Iq = STARTUP_IQ_KICK_AMP;
                        }
                    } else {
                        if (Preload_Iq > -STARTUP_IQ_KICK_AMP) {
                            Preload_Iq = -STARTUP_IQ_KICK_AMP;
                        }
                    }
                    // Initialize 2-DOF PI integrator for exact bumpless P+I = Preload_Iq at handover
                    float Two_Dof_Offset_Amp = SPEED_PI_KP * ((SPEED_PI_BETA_SETPOINT - 1.0f) * Rt->If_Speed_Rpm);
                    Rt->Speed_Ramp_Rpm = Rt->If_Speed_Rpm;
                    Rt->Speed_Pi_Integrator_Amp = Clamp_Float(Preload_Iq - Two_Dof_Offset_Amp,
                                                              -CURRENT_IQ_MAX_AMP,
                                                              CURRENT_IQ_MAX_AMP);
                    Rt->Speed_Loop_Iq_Cmd_Amp = Preload_Iq;
                    Rt->Blend_Alpha = 0.0f;
                    Rt->If_Lock_Qualify_Count = 0U;
                    Rt->Startup_Grace_Ms = FAST_REV_GRACE_MS;
                    Rt->Stall_Counter_Ms = 0U;
                    Rt->Hybrid_State = Hybrid_Substate_Blend_To_Obs;
                }
            } else {
                Rt->If_Lock_Qualify_Count = 0U;
            }
            break;
        }

        case Hybrid_Substate_Blend_To_Obs: {
            // Keep outer speed ramp synchronized to I/F ramp during cross-fade (prevents dual-ramp lag)
            Rt->Speed_Ramp_Rpm = Rt->If_Speed_Rpm;
            Rt->Blend_Alpha += IF_BLEND_STEP_ALPHA;
            if (Rt->Blend_Alpha >= 1.0f) {
                Rt->Blend_Alpha = 1.0f;
                Rt->Hybrid_State = Hybrid_Substate_Observer_Closed;
                Rt->Startup_Grace_Ms = STALL_STARTUP_GRACE_MS;
                Rt->Stall_Counter_Ms = 0U;
            }
            Hybrid_Blend_Weight = Smooth_Cosine_Blend_Weight(Rt->Blend_Alpha);
            float Arc_Rad = App_Flux_Observer_Wrap_Angle_Diff(Obs_Angle, Rt->If_Angle_Rad);
            Theta_Rad = Wrap_Angle_Zero_To_Two_Pi_Fast(Rt->If_Angle_Rad + Hybrid_Blend_Weight * Arc_Rad);
            We_Decouple_Rad_S = (1.0f - Hybrid_Blend_Weight) * (Rt->If_Speed_Rpm * RPM_TO_WE_RAD_S)
                                + Hybrid_Blend_Weight * Rt->Flux_Observer.Est_We_Filt_Rad_S;
            break;
        }

        case Hybrid_Substate_Observer_Closed: {
            Hybrid_Blend_Weight = 1.0f;
            Theta_Rad = Obs_Angle;
            We_Decouple_Rad_S = Rt->Flux_Observer.Est_We_Filt_Rad_S;

            // Hysteresis down-transition: preload load angle before S-curve cross-fade into I/F
            if (fabsf(Target_Rpm) < IF_ENTER_RPM && fabsf(Obs_Rpm) <= (IF_ENTER_RPM + 35.0f)) {
                float Load_Lead_Rad = Fast_Asin_Clamped_Iram(Rt->Speed_Loop_Iq_Cmd_Amp / IF_HOLD_CURRENT_AMP);
                Rt->If_Angle_Rad = Wrap_Angle_Zero_To_Two_Pi_Fast(Obs_Angle + Load_Lead_Rad);
                Rt->If_Speed_Rpm = Obs_Rpm;
                Rt->Blend_Alpha = 1.0f;
                Rt->If_Lock_Qualify_Count = 0U;
                Rt->If_Stall_Ticks = 0U;
                Rt->Stall_Counter_Ms = 0U;
                Rt->Hybrid_State = Hybrid_Substate_Blend_To_If;
            }
            break;
        }

        case Hybrid_Substate_Blend_To_If: {
            Rt->Blend_Alpha -= IF_BLEND_STEP_ALPHA;
            if (Rt->Blend_Alpha <= 0.0f) {
                Rt->Blend_Alpha = 0.0f;
                Rt->Hybrid_State = Hybrid_Substate_If_Run;
                Rt->Stall_Counter_Ms = 0U;
            }
            Hybrid_Blend_Weight = Smooth_Cosine_Blend_Weight(Rt->Blend_Alpha);
            float Arc_Rad = App_Flux_Observer_Wrap_Angle_Diff(Obs_Angle, Rt->If_Angle_Rad);
            Theta_Rad = Wrap_Angle_Zero_To_Two_Pi_Fast(Rt->If_Angle_Rad + Hybrid_Blend_Weight * Arc_Rad);
            We_Decouple_Rad_S = (1.0f - Hybrid_Blend_Weight) * (Rt->If_Speed_Rpm * RPM_TO_WE_RAD_S)
                                + Hybrid_Blend_Weight * Rt->Flux_Observer.Est_We_Filt_Rad_S;
            break;
        }

        default:
            Rt->Hybrid_State = Hybrid_Substate_If_Run;
            Hybrid_Blend_Weight = 0.0f;
            break;
        }
        Rt->Elec_Angle_Rad = Theta_Rad;
    }

    // Execute 1 kHz outer speed loop during Ortega closed-loop and both S-curve cross-fade windows
    if (Rt->Output_Enabled && Mode_Now == Motor_Mode_Sensorless_Speed && !In_Scheme_A_Align &&
        Rt->Hybrid_State != Hybrid_Substate_If_Run) {
        Rt->Speed_Loop_Divider_Count++;
        if (Rt->Speed_Loop_Divider_Count >= SPEED_LOOP_DECIMATION) {
            Rt->Speed_Loop_Divider_Count = 0U;
            if (!Run_Speed_Loop_1khz(Motor_Id, Rt, Cmd, Ia_Amp, Ib_Amp, Ic_Amp)) {
                return;
            }
        }
    }

    float Sin_Theta = 0.0f;
    float Cos_Theta = 1.0f;
    Fast_Sin_Cos_Float(Theta_Rad, &Sin_Theta, &Cos_Theta);

    // 4. Equal-amplitude Clarke + Park transform
    float I_Alpha_Amp = Ia_Amp;
    float I_Beta_Amp = (Ia_Amp + 2.0f * Ib_Amp) * MATH_INV_SQRT3_F;
    float Id_Amp =  I_Alpha_Amp * Cos_Theta + I_Beta_Amp * Sin_Theta;
    float Iq_Amp = -I_Alpha_Amp * Sin_Theta + I_Beta_Amp * Cos_Theta;

    // 5. dq Current Loop PI + cross-coupling feedforward + circular voltage anti-windup
    float Id_Ref_Amp = 0.0f;
    float Iq_Ref_Amp = 0.0f;
    float Vd_Volt = 0.0f;
    float Vq_Volt = 0.0f;
    float V_Alpha_Applied = 0.0f;
    float V_Beta_Applied = 0.0f;

    if (Rt->Output_Enabled && Mode_Now != Motor_Mode_Disabled) {
        if (Mode_Now == Motor_Mode_Voltage_Open_Spin) {
            // Damped constant-Vd voltage excitation for Milestone 2 observer benchmarking
            Vd_Volt = Clamp_Float(Cmd->Target_Id_Amp, -6.0f, 6.0f);
            Vq_Volt = 0.0f;
        } else {
            if (In_Scheme_A_Align) {
                Id_Ref_Amp = ALIGN_TARGET_ID_AMP;
                Iq_Ref_Amp = 0.0f;
            } else if (Mode_Now == Motor_Mode_Sensorless_Speed) {
                // Boost I/F current during accel toward Ortega (>=300 RPM) for crisp torque
                float Active_If_Amp = (fabsf(Cmd->Target_Speed_Rpm) >= IF_EXIT_RPM)
                                      ? IF_STARTUP_CURRENT_AMP
                                      : IF_HOLD_CURRENT_AMP;
                // Smooth C1-continuous cross-fade between pure sinusoidal I/F vector and Ortega torque command
                float Closed_Iq = Clamp_Float(Rt->Speed_Loop_Iq_Cmd_Amp,
                                              -CURRENT_IQ_MAX_AMP,
                                              CURRENT_IQ_MAX_AMP);
                // Prevent reverse braking dip while fading out of I/F into closed-loop speed control
                if (Rt->Hybrid_State == Hybrid_Substate_Blend_To_Obs) {
                    if (Cmd->Target_Speed_Rpm >= 0.0f && Closed_Iq < 0.0f) {
                        Closed_Iq = 0.0f;
                    } else if (Cmd->Target_Speed_Rpm < 0.0f && Closed_Iq > 0.0f) {
                        Closed_Iq = 0.0f;
                    }
                }
                Id_Ref_Amp = (1.0f - Hybrid_Blend_Weight) * Active_If_Amp;
                Iq_Ref_Amp = Hybrid_Blend_Weight * Closed_Iq;
            } else {
                float Cmd_Id_Target = Cmd->Target_Id_Amp;
                if (Mode_Now == Motor_Mode_Current_Fixed_Angle) {
                    Cmd_Id_Target = App_Bode_Get_Current_Ref_Id(Motor_Id, Cmd_Id_Target);
                }
                Id_Ref_Amp = Clamp_Float(Cmd_Id_Target, -CURRENT_ID_MAX_AMP, CURRENT_ID_MAX_AMP);
                Iq_Ref_Amp = Clamp_Float(Cmd->Target_Iq_Amp, -CURRENT_IQ_MAX_AMP, CURRENT_IQ_MAX_AMP);
                if (Mode_Now == Motor_Mode_Current_Fixed_Angle) {
                    App_Bode_Accumulate_Current_Sample(Motor_Id, Id_Ref_Amp, Id_Amp);
                }
            }

            float Err_Id = Id_Ref_Amp - Id_Amp;
            float Err_Iq = Iq_Ref_Amp - Iq_Amp;

            // Cross-coupling decoupling feedforward (back-EMF feedforward enabled in closed-loop sensorless modes)
            float Vd_Ff = -We_Decouple_Rad_S * MOTOR_LS_HENRY * Iq_Amp;
            float Vq_Ff =  We_Decouple_Rad_S * MOTOR_LS_HENRY * Id_Amp;
            if (Mode_Now == Motor_Mode_Sensorless_Torque || Mode_Now == Motor_Mode_Sensorless_Speed) {
                Vq_Ff += We_Decouple_Rad_S * MOTOR_FLUX_WB;
            }

            float Vd_Unsat = CURRENT_PI_KP * Err_Id + Rt->Id_Integrator_Volt + Vd_Ff;
            float Vq_Unsat = CURRENT_PI_KP * Err_Iq + Rt->Iq_Integrator_Volt + Vq_Ff;

            float V_Max_Volt = Dual_Foc_Shared.Vbus_Volt * VBUS_MODULATION_MAX_RATIO;
            bool Saturated = false;

            // d-axis priority voltage limiting preserves crisp Id=0 regulation under heavy torque saturation
            float Vd_Limit = 0.90f * V_Max_Volt;
            if (Vd_Unsat > Vd_Limit) {
                Vd_Volt = Vd_Limit;
                Saturated = true;
            } else if (Vd_Unsat < -Vd_Limit) {
                Vd_Volt = -Vd_Limit;
                Saturated = true;
            } else {
                Vd_Volt = Vd_Unsat;
            }
            float Vq_Budget_Sq = V_Max_Volt * V_Max_Volt - Vd_Volt * Vd_Volt;
            float Vq_Limit = (Vq_Budget_Sq > 0.0f) ? App_Flux_Observer_Fast_Sqrtf(Vq_Budget_Sq) : 0.0f;
            if (Vq_Unsat > Vq_Limit) {
                Vq_Volt = Vq_Limit;
                Saturated = true;
            } else if (Vq_Unsat < -Vq_Limit) {
                Vq_Volt = -Vq_Limit;
                Saturated = true;
            } else {
                Vq_Volt = Vq_Unsat;
            }
            Rt->Voltage_Saturated = Saturated;

            // Conditional integration anti-windup (only integrate when unsaturated or pulling back)
            if (!Saturated || (Err_Id * Vd_Volt < 0.0f)) {
                Rt->Id_Integrator_Volt = Clamp_Float(
                    Rt->Id_Integrator_Volt + CURRENT_PI_KI * FOC_CONTROL_TS_SEC * Err_Id,
                    -V_Max_Volt, V_Max_Volt);
            }
            if (!Saturated || (Err_Iq * Vq_Volt < 0.0f)) {
                Rt->Iq_Integrator_Volt = Clamp_Float(
                    Rt->Iq_Integrator_Volt + CURRENT_PI_KI * FOC_CONTROL_TS_SEC * Err_Iq,
                    -V_Max_Volt, V_Max_Volt);
            }
        }

        // 6. Inverse Park + smooth Vdt deadtime compensation + midpoint-injected SVPWM
        float V_Alpha_Cmd = Vd_Volt * Cos_Theta - Vq_Volt * Sin_Theta;
        float V_Beta_Cmd = Vd_Volt * Sin_Theta + Vq_Volt * Cos_Theta;

        float Va_Volt = V_Alpha_Cmd + INV_DEADTIME_VDT_VOLT * Smooth_Sign_Float(Ia_Amp, VDT_COMP_SMOOTH_AMP);
        float Vb_Volt = -0.5f * V_Alpha_Cmd + (MATH_SQRT3_F * 0.5f) * V_Beta_Cmd
                        + INV_DEADTIME_VDT_VOLT * Smooth_Sign_Float(Ib_Amp, VDT_COMP_SMOOTH_AMP);
        float Vc_Volt = -0.5f * V_Alpha_Cmd - (MATH_SQRT3_F * 0.5f) * V_Beta_Cmd
                        + INV_DEADTIME_VDT_VOLT * Smooth_Sign_Float(Ic_Amp, VDT_COMP_SMOOTH_AMP);

        float V_Min = Va_Volt;
        if (Vb_Volt < V_Min) V_Min = Vb_Volt;
        if (Vc_Volt < V_Min) V_Min = Vc_Volt;
        float V_Max = Va_Volt;
        if (Vb_Volt > V_Max) V_Max = Vb_Volt;
        if (Vc_Volt > V_Max) V_Max = Vc_Volt;
        float V_Mid_Offset = -0.5f * (V_Min + V_Max);

        float Vbus_Safe = (Dual_Foc_Shared.Vbus_Volt > 1.0f) ? Dual_Foc_Shared.Vbus_Volt : 12.0f;
        float Inv_Vbus = 1.0f / Vbus_Safe;
        float Duty_A_Raw = 0.5f + (Va_Volt + V_Mid_Offset) * Inv_Vbus;
        float Duty_B_Raw = 0.5f + (Vb_Volt + V_Mid_Offset) * Inv_Vbus;
        float Duty_C_Raw = 0.5f + (Vc_Volt + V_Mid_Offset) * Inv_Vbus;
        float Duty_A = Clamp_Float(Duty_A_Raw, PWM_DUTY_MIN_LIMIT, PWM_DUTY_MAX_LIMIT);
        float Duty_B = Clamp_Float(Duty_B_Raw, PWM_DUTY_MIN_LIMIT, PWM_DUTY_MAX_LIMIT);
        float Duty_C = Clamp_Float(Duty_C_Raw, PWM_DUTY_MIN_LIMIT, PWM_DUTY_MAX_LIMIT);
        if (Duty_A != Duty_A_Raw || Duty_B != Duty_B_Raw || Duty_C != Duty_C_Raw) {
            Rt->Voltage_Saturated = true;
        }

        // Reconstruct true post-clamp terminal voltage (removing zero-sequence) for accurate observer input
        float Duty_Zero_Seq = (Duty_A + Duty_B + Duty_C) * (1.0f / 3.0f);
        float Va_Real = (Duty_A - Duty_Zero_Seq) * Vbus_Safe - INV_DEADTIME_VDT_VOLT * Smooth_Sign_Float(Ia_Amp, VDT_COMP_SMOOTH_AMP);
        float Vb_Real = (Duty_B - Duty_Zero_Seq) * Vbus_Safe - INV_DEADTIME_VDT_VOLT * Smooth_Sign_Float(Ib_Amp, VDT_COMP_SMOOTH_AMP);
        float Vc_Real = (Duty_C - Duty_Zero_Seq) * Vbus_Safe - INV_DEADTIME_VDT_VOLT * Smooth_Sign_Float(Ic_Amp, VDT_COMP_SMOOTH_AMP);
        V_Alpha_Applied = (2.0f * Va_Real - Vb_Real - Vc_Real) * (1.0f / 3.0f);
        V_Beta_Applied = (Vb_Real - Vc_Real) * MATH_INV_SQRT3_F;

        uint32_t Compare_A = (uint32_t)((float)PWM_PEAK_TICKS * (1.0f - Duty_A) + 0.5f);
        uint32_t Compare_B = (uint32_t)((float)PWM_PEAK_TICKS * (1.0f - Duty_B) + 0.5f);
        uint32_t Compare_C = (uint32_t)((float)PWM_PEAK_TICKS * (1.0f - Duty_C) + 0.5f);

        Hal_Mcpwm_Set_Compare_Ticks(Motor_Id, Compare_A, Compare_B, Compare_C);
    } else {
        Rt->Voltage_Saturated = false;
    }

    // 6.5 Update Ortega observer using 1-tick delayed actual voltage 0.5*(V(k-2)+V(k-1)) & raw currents
    float I_Alpha_Obs = Ia_Raw_Amp;
    float I_Beta_Obs = (Ia_Raw_Amp + 2.0f * Ib_Raw_Amp) * MATH_INV_SQRT3_F;
    if (Rt->Output_Enabled && Mode_Now != Motor_Mode_Disabled) {
        if (Mode_Now == Motor_Mode_Current_Fixed_Angle || In_Scheme_A_Align) {
            if (In_Scheme_A_Align &&
                Rt->Align_Ticks_Remaining > 0U &&
                Rt->Align_Ticks_Remaining <= ALIGN_RS_CAL_TICKS &&
                Id_Amp > 0.15f) {
                Rt->Align_Vd_Sum_Volt += Vd_Volt;
                Rt->Align_Id_Sum_Amp += Id_Amp;
                Rt->Align_Rs_Sample_Count++;
            }
            App_Flux_Observer_Init_At_Angle(&Rt->Flux_Observer, Theta_Rad, I_Alpha_Obs, I_Beta_Obs);
        } else {
            float V_Alpha_Mid = 0.5f * (Rt->Prev2_V_Alpha_Volt + Rt->Last_V_Alpha_Volt);
            float V_Beta_Mid = 0.5f * (Rt->Prev2_V_Beta_Volt + Rt->Last_V_Beta_Volt);
            App_Flux_Observer_Update(&Rt->Flux_Observer,
                                     V_Alpha_Mid,
                                     V_Beta_Mid,
                                     I_Alpha_Obs,
                                     I_Beta_Obs,
                                     FOC_CONTROL_TS_SEC);

            // Ultra-slow online thermal Rs adaptation during healthy loaded closed-loop cruise
            if (Mode_Now == Motor_Mode_Sensorless_Speed &&
                Rt->Hybrid_State == Hybrid_Substate_Observer_Closed &&
                !Rt->Voltage_Saturated &&
                fabsf(Rt->Flux_Observer.Est_Speed_Rpm) > RS_ONLINE_ADAPT_MIN_RPM &&
                fabsf(Iq_Amp) > RS_ONLINE_ADAPT_MIN_IQ_AMP) {
                float Flux_Err = MOTOR_FLUX_WB - Rt->Flux_Observer.Est_Flux_Mag_Wb;
                float Dir_Sign = ((Rt->Flux_Observer.Est_We_Filt_Rad_S * Iq_Amp) >= 0.0f) ? 1.0f : -1.0f;
                Rt->Flux_Observer.Rs_Est_Ohm = Clamp_Float(
                    Rt->Flux_Observer.Rs_Est_Ohm - Dir_Sign * RS_ONLINE_ADAPT_GAIN * Flux_Err * FOC_CONTROL_TS_SEC,
                    RS_EST_MIN_OHM,
                    RS_EST_MAX_OHM);
            }
        }
    }

    Rt->Prev2_V_Alpha_Volt = Rt->Last_V_Alpha_Volt;
    Rt->Prev2_V_Beta_Volt = Rt->Last_V_Beta_Volt;
    Rt->Last_V_Alpha_Volt = V_Alpha_Applied;
    Rt->Last_V_Beta_Volt = V_Beta_Applied;
    float Angle_Diff_Deg = App_Flux_Observer_Wrap_Angle_Diff(Theta_Rad, Rt->Flux_Observer.Obs_Angle_Rad) * MATH_RAD_TO_DEG_F;

    // 7. Record cycle timing & per-motor live telemetry
    uint32_t Loop_Done_Cycle = esp_cpu_get_cycle_count();
    float Isr_Us = (float)(Isr_Frame.Exit_Cpu_Cycle - Isr_Frame.Entry_Cpu_Cycle) / CPU_FREQ_MHZ_F;
    float Loop_Us = (float)(Loop_Done_Cycle - Isr_Frame.Entry_Cpu_Cycle) / CPU_FREQ_MHZ_F;

    portENTER_CRITICAL(&Telemetry_Spinlock);
    Window_Global_Ticks++;
    Window_Overrun_Count += Missed_Ticks;
    Window_Isr_Sum_Us += Isr_Us;
    if (Isr_Us > Window_Isr_Max_Us) {
        Window_Isr_Max_Us = Isr_Us;
    }
    Window_Loop_Sum_Us += Loop_Us;
    if (Loop_Us > Window_Loop_Max_Us) {
        Window_Loop_Max_Us = Loop_Us;
    }

    Rt->Last_Ia_Amp = Ia_Amp;
    Rt->Last_Ib_Amp = Ib_Amp;
    Rt->Last_Id_Amp = Id_Amp;
    Rt->Last_Iq_Amp = Iq_Amp;
    Rt->Last_Id_Ref_Amp = Id_Ref_Amp;
    Rt->Last_Iq_Ref_Amp = Iq_Ref_Amp;
    Rt->Last_Vd_Volt = Vd_Volt;
    Rt->Last_Vq_Volt = Vq_Volt;
    Rt->Last_Obs_Angle_Diff_Deg = Angle_Diff_Deg;
    Rt->Window_Motor_Ticks++;
    if (fabsf(Id_Amp) > fabsf(Rt->Window_Peak_Id_Amp)) {
        Rt->Window_Peak_Id_Amp = Id_Amp;
    }
    if (fabsf(Iq_Amp) > fabsf(Rt->Window_Peak_Iq_Amp)) {
        Rt->Window_Peak_Iq_Amp = Iq_Amp;
    }
    portEXIT_CRITICAL(&Telemetry_Spinlock);
}

// Core 1 real-time supervisor FSM step invoked continuously inside Core1_Realtime_Loop
void App_Foc_Controller_Step(void)
{
    switch (Core1_Fsm_State) {
    case Core1_State_Wait_Init_Mcpwm:
        if (Dual_Foc_Shared.Request_Core1_Init_Mcpwm) {
            Hal_Mcpwm_Init_Dual_Force_Low(Core1_Task_Handle);
            Dual_Foc_Shared.Core1_Mcpwm_Ready = true;
            Core1_Fsm_State = Core1_State_Wait_Start_Timers;
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        break;

    case Core1_State_Wait_Start_Timers:
        if (Dual_Foc_Shared.Request_Core1_Start_Timers) {
            Dual_Foc_Shared.Request_Core1_Start_Timers = false;
            Dual_Foc_Shared.Request_Core1_Stop_Timers = false;
            // Re-warm libm atan2f/sqrtf into I-cache immediately before starting 16 kHz timers
            App_Flux_Observer_t Warmup_Obs = {0};
            App_Flux_Observer_Init_At_Angle(&Warmup_Obs, 0.0f, 0.0f, 0.0f);
            App_Flux_Observer_Update(&Warmup_Obs, 1.0f, 0.5f, 0.1f, 0.05f, FOC_CONTROL_TS_SEC);
            Last_Isr_Sequence = 0;
            App_Foc_Reset_Telemetry_Window();
            Hal_Mcpwm_Start_Dual_Timers();
            Dual_Foc_Shared.Core1_Timers_Running = true;
            Core1_Fsm_State = Core1_State_Running;
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        break;

    case Core1_State_Running:
        if (Dual_Foc_Shared.Request_Core1_Stop_Timers) {
            Dual_Foc_Shared.Request_Core1_Stop_Timers = false;
            Hal_Mcpwm_Force_All_Shutdown_Low();
            Hal_Mcpwm_Stop_Dual_Timers();
            for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
                Motor_Runtime[Idx].Output_Enabled = false;
                Motor_Runtime[Idx].Active_Mode = Motor_Mode_Disabled;
                App_Foc_Reset_Motor_State(Idx);
            }
            Dual_Foc_Shared.Core1_Timers_Running = false;
            Core1_Fsm_State = Core1_State_Stopped;
            break;
        }
        {
            uint32_t Notify_Count = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
            if (Notify_Count > 0U) {
                Execute_Interleaved_Motor_Tick(Notify_Count);
            }
        }
        break;

    case Core1_State_Stopped:
        if (Dual_Foc_Shared.Request_Core1_Start_Timers) {
            Core1_Fsm_State = Core1_State_Wait_Start_Timers;
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        break;

    case Core1_State_Fault_Latched:
        Hal_Mcpwm_Force_All_Shutdown_Low();
        if (Dual_Foc_Shared.Request_Core1_Clear_Fault) {
            Dual_Foc_Shared.Request_Core1_Clear_Fault = false;
            Dual_Foc_Shared.Fault_Active = false;
            Dual_Foc_Shared.Fault_Code = Fault_Code_None;
            Dual_Foc_Shared.Fault_Motor_Id = MOTOR_ID_NONE;
            Hal_Mcpwm_Clear_Isr_Ocp_Latch();
            Core1_Fsm_State = Core1_State_Stopped;
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        break;

    default:
        Core1_Fsm_State = Core1_State_Fault_Latched;
        break;
    }
}
