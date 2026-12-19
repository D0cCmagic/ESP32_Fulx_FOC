#include "app_bode_sweep.h"
#include <math.h>
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "app_foc_controller.h"

// ESP_LOG tag for Bode sine-sweep frequency-response analyzer
static const char *Bode_Log_Tag = "FOC_BODE";

// Logarithmic frequency grids for current loop (10 - 1000 Hz) and speed loop (0.5 - 34 Hz)
static const float Current_Freq_Table_Hz[BODE_CUR_POINT_COUNT] = {
    10.0f, 15.0f, 22.0f, 32.0f, 46.0f, 65.0f, 90.0f, 120.0f, 160.0f,
    200.0f, 250.0f, 310.0f, 380.0f, 460.0f, 560.0f, 680.0f, 820.0f, 1000.0f
};
static const float Speed_Freq_Table_Hz[BODE_SPD_POINT_COUNT] = {
    0.5f, 0.8f, 1.2f, 1.8f, 2.5f, 3.5f, 5.0f,
    7.0f, 9.5f, 12.5f, 16.0f, 20.0f, 26.0f, 34.0f
};

// Local 256-entry sine lookup table for zero-libm IRAM excitation on Core 1
static float Bode_Sin_Lut[SIN_LUT_SIZE + 1];
// Tracks whether Bode_Sin_Lut has been initialized
static bool Bode_Sin_Lut_Ready = false;

// Core 0 sweep supervisor state
static Bode_Sweep_State_t Bode_Core0_State = Bode_State_Idle;
// Active sweep type (none, current Id, or speed RPM)
static volatile Bode_Sweep_Type_t Active_Sweep_Type = Bode_Sweep_None;
// Target motor index (0 or 1)
static volatile uint8_t Active_Motor_Id = MOTOR_ID_0;
// Current frequency index being measured
static uint32_t Active_Point_Index = 0U;
// Total number of points in active sweep
static uint32_t Active_Point_Count = 0U;
// Timestamp (us) when initial settle state began
static int64_t Settle_Start_Us = 0;
// Previous unwrapped phase (deg) to prevent +/-180 wrap discontinuities
static float Prev_Phase_Deg = 0.0f;
// True once at least one frequency point has been processed
static bool Has_Prev_Phase = false;
// Estimated -3 dB closed-loop bandwidth frequency (Hz, -1 if not crossed)
static float Estimated_Bw_Hz = -1.0f;
// True once magnitude crossed below -3 dB
static bool Bw_Crossed = false;
// Previous frequency/magnitude pair for linear -3 dB interpolation
static float Prev_Freq_Hz = 0.0f;
static float Prev_Mag_Db = 0.0f;
// Peak closed-loop magnitude resonance (dB)
static float Peak_Mag_Db = -100.0f;

// Cross-core DFT configuration written by Core 0 before arming each frequency point
static volatile Bode_Core1_Stage_t Core1_Stage = Bode_Core1_Idle;
static volatile float Active_Bias_Val = 0.0f;
static volatile float Active_Sine_Amp = 0.0f;
static volatile float Active_Phase_Rad = 0.0f;
static volatile float Active_Phase_Step_Rad = 0.0f;
static volatile float Active_Last_Sin = 0.0f;
static volatile float Active_Last_Cos = 1.0f;
static volatile uint32_t Settle_Target_Samples = 0U;
static volatile uint32_t Measure_Target_Samples = 0U;
static volatile uint32_t Stage_Sample_Count = 0U;

// Cross-core DFT accumulators owned by Core 1 and copied to mailbox upon completion
static float Acc_In_Sin = 0.0f;
static float Acc_In_Cos = 0.0f;
static float Acc_Out_Sin = 0.0f;
static float Acc_Out_Cos = 0.0f;

// Completed DFT mailbox read by Core 0
static volatile bool Point_Result_Ready = false;
static volatile float Result_In_Sin = 0.0f;
static volatile float Result_In_Cos = 0.0f;
static volatile float Result_Out_Sin = 0.0f;
static volatile float Result_Out_Cos = 0.0f;
static volatile uint32_t Result_Sample_Count = 0U;

// Populate local sine table once on Core 0 before any sweep runs
static void Ensure_Bode_Sin_Lut(void)
{
    if (Bode_Sin_Lut_Ready) {
        return;
    }
    for (int Index = 0; Index <= SIN_LUT_SIZE; Index++) {
        Bode_Sin_Lut[Index] = sinf((MATH_TWO_PI_F * (float)Index) / (float)SIN_LUT_SIZE);
    }
    Bode_Sin_Lut_Ready = true;
}

// Fast linearly interpolated sine/cosine for IRAM Core 1 excitation
static inline void Bode_Fast_Sin_Cos(float Angle_Rad, float *Out_Sin, float *Out_Cos)
{
    float Index_Float = Angle_Rad * ((float)SIN_LUT_SIZE / MATH_TWO_PI_F);
    int Floor_Idx = (int)Index_Float;
    if ((float)Floor_Idx > Index_Float) {
        Floor_Idx--;
    }
    int Base_Index = Floor_Idx & (SIN_LUT_SIZE - 1);
    float Frac = Index_Float - (float)Floor_Idx;
    *Out_Sin = Bode_Sin_Lut[Base_Index] + Frac * (Bode_Sin_Lut[Base_Index + 1] - Bode_Sin_Lut[Base_Index]);

    int Cos_Index = (Base_Index + (SIN_LUT_SIZE / 4)) & (SIN_LUT_SIZE - 1);
    *Out_Cos = Bode_Sin_Lut[Cos_Index] + Frac * (Bode_Sin_Lut[Cos_Index + 1] - Bode_Sin_Lut[Cos_Index]);
}

// Program one frequency point on Core 0 with integer-cycle DFT windowing
static void Arm_Next_Frequency_Point(uint32_t Point_Index)
{
    bool Is_Current = (Active_Sweep_Type == Bode_Sweep_Current_Id);
    float Freq_Hz = Is_Current ? Current_Freq_Table_Hz[Point_Index] : Speed_Freq_Table_Hz[Point_Index];
    float Fs_Hz = Is_Current ? (float)FOC_CONTROL_FREQ_HZ : ((float)FOC_CONTROL_FREQ_HZ / (float)SPEED_LOOP_DECIMATION);

    float Samples_Per_Cycle = Fs_Hz / Freq_Hz;
    uint32_t Min_Settle = Is_Current
                          ? (BODE_CUR_MIN_SETTLE_MS * ((uint32_t)Fs_Hz / 1000U))
                          : (BODE_SPD_MIN_SETTLE_MS * ((uint32_t)Fs_Hz / 1000U));
    uint32_t Min_Measure = Is_Current
                           ? (BODE_CUR_MIN_MEASURE_MS * ((uint32_t)Fs_Hz / 1000U))
                           : (BODE_SPD_MIN_MEASURE_MS * ((uint32_t)Fs_Hz / 1000U));
    uint32_t Settle_Cycles = Is_Current ? BODE_CUR_SETTLE_CYCLES : BODE_SPD_SETTLE_CYCLES;
    uint32_t Measure_Cycles = Is_Current
                              ? BODE_CUR_MEASURE_CYCLES
                              : ((Freq_Hz <= 2.0f) ? BODE_SPD_MEASURE_CYCLES_LOW : BODE_SPD_MEASURE_CYCLES_HIGH);

    uint32_t Settle_From_Cycles = (uint32_t)((float)Settle_Cycles * Samples_Per_Cycle + 0.5f);
    if (Settle_From_Cycles < Min_Settle) {
        Settle_Cycles = (uint32_t)ceilf((float)Min_Settle / Samples_Per_Cycle);
        Settle_From_Cycles = (uint32_t)((float)Settle_Cycles * Samples_Per_Cycle + 0.5f);
    }

    uint32_t Measure_From_Cycles = (uint32_t)((float)Measure_Cycles * Samples_Per_Cycle + 0.5f);
    if (Measure_From_Cycles < Min_Measure) {
        Measure_Cycles = (uint32_t)ceilf((float)Min_Measure / Samples_Per_Cycle);
        Measure_From_Cycles = (uint32_t)((float)Measure_Cycles * Samples_Per_Cycle + 0.5f);
    }

    Point_Result_Ready = false;
    Active_Phase_Rad = 0.0f;
    Active_Phase_Step_Rad = MATH_TWO_PI_F * Freq_Hz / Fs_Hz;
    Settle_Target_Samples = Settle_From_Cycles;
    Measure_Target_Samples = Measure_From_Cycles;
    Stage_Sample_Count = 0U;
    __sync_synchronize();
    Core1_Stage = Bode_Core1_Settle;
    __sync_synchronize();
}

// Convert sweep type enum to short uppercase tag
static const char *Get_Sweep_Type_Tag(Bode_Sweep_Type_t Sweep_Type)
{
    return (Sweep_Type == Bode_Sweep_Current_Id) ? "CUR" : "SPD";
}

// Start a new Bode sine-sweep session on Core 0
bool App_Bode_Start_Sweep(Bode_Sweep_Type_t Sweep_Type, uint8_t Motor_Id, App_Dual_Foc_Shared_t *Ctx)
{
    if (Ctx == NULL || Motor_Id >= MOTOR_CHANNEL_COUNT || Sweep_Type == Bode_Sweep_None) {
        return false;
    }
    Ensure_Bode_Sin_Lut();

    Active_Sweep_Type = Sweep_Type;
    Active_Motor_Id = Motor_Id;
    Active_Point_Index = 0U;
    Active_Point_Count = (Sweep_Type == Bode_Sweep_Current_Id) ? BODE_CUR_POINT_COUNT : BODE_SPD_POINT_COUNT;
    Active_Bias_Val = (Sweep_Type == Bode_Sweep_Current_Id) ? BODE_CUR_BIAS_ID_AMP : BODE_SPD_BIAS_RPM;
    Active_Sine_Amp = (Sweep_Type == Bode_Sweep_Current_Id) ? BODE_CUR_SINE_ID_AMP : BODE_SPD_SINE_RPM;
    Active_Phase_Rad = 0.0f;
    Active_Last_Sin = 0.0f;
    Active_Last_Cos = 1.0f;
    Point_Result_Ready = false;
    Has_Prev_Phase = false;
    Prev_Phase_Deg = 0.0f;
    Estimated_Bw_Hz = -1.0f;
    Bw_Crossed = false;
    Prev_Freq_Hz = 0.0f;
    Prev_Mag_Db = 0.0f;
    Peak_Mag_Db = -100.0f;
    Settle_Start_Us = esp_timer_get_time();
    Core1_Stage = Bode_Core1_Hold_Bias;
    Bode_Core0_State = Bode_State_Wait_Settle;
    __sync_synchronize();

    // Disable the non-tested motor cleanly and arm the target motor
    for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
        if (Idx == Motor_Id) {
            if (Sweep_Type == Bode_Sweep_Current_Id) {
                Ctx->Motor_Cmd[Idx].Fixed_Angle_Rad = 0.0f;
                Ctx->Motor_Cmd[Idx].Target_Id_Amp = BODE_CUR_BIAS_ID_AMP;
                Ctx->Motor_Cmd[Idx].Target_Iq_Amp = 0.0f;
                Ctx->Motor_Cmd[Idx].Requested_Mode = Motor_Mode_Current_Fixed_Angle;
            } else {
                Ctx->Motor_Cmd[Idx].Target_Speed_Rpm = BODE_SPD_BIAS_RPM;
                Ctx->Motor_Cmd[Idx].Requested_Mode = Motor_Mode_Sensorless_Speed;
            }
            Ctx->Motor_Cmd[Idx].Output_Enable_Request = true;
        } else {
            Ctx->Motor_Cmd[Idx].Requested_Mode = Motor_Mode_Disabled;
            Ctx->Motor_Cmd[Idx].Output_Enable_Request = false;
            Ctx->Motor_Cmd[Idx].Target_Speed_Rpm = 0.0f;
        }
    }
    __sync_synchronize();

    ESP_LOGI(Bode_Log_Tag,
             "[BODE_START] type=%s motor=M%u points=%lu fs=%u",
             Get_Sweep_Type_Tag(Sweep_Type),
             (unsigned int)Motor_Id,
             (unsigned long)Active_Point_Count,
             (Sweep_Type == Bode_Sweep_Current_Id)
                 ? (unsigned int)FOC_CONTROL_FREQ_HZ
                 : (unsigned int)(FOC_CONTROL_FREQ_HZ / SPEED_LOOP_DECIMATION));
    return true;
}

// Immediately stop active Bode sweep and emit completion banner
void App_Bode_Abort_Sweep(const char *Reason_Text)
{
    if (Bode_Core0_State == Bode_State_Idle) {
        return;
    }
    Bode_Sweep_Type_t Old_Type = Active_Sweep_Type;
    uint8_t Old_Motor = Active_Motor_Id;
    Core1_Stage = Bode_Core1_Idle;
    Active_Sweep_Type = Bode_Sweep_None;
    Bode_Core0_State = Bode_State_Idle;
    Point_Result_Ready = false;
    __sync_synchronize();

    ESP_LOGI(Bode_Log_Tag,
             "[BODE_DONE] type=%s motor=M%u bw_hz=%.2f peak_db=%.2f reason=%s",
             Get_Sweep_Type_Tag(Old_Type),
             (unsigned int)Old_Motor,
             Estimated_Bw_Hz,
             (Peak_Mag_Db > -99.0f) ? Peak_Mag_Db : 0.0f,
             (Reason_Text != NULL) ? Reason_Text : "ABORT");
}

// Return true while Bode sweep owns the motors
bool App_Bode_Is_Active(void)
{
    return (Bode_Core0_State != Bode_State_Idle);
}

// Poll Core 1 DFT result on Core 0, compute magnitude/phase, log [BODE], advance sweep
bool App_Bode_Poll_And_Process(App_Dual_Foc_Shared_t *Ctx)
{
    if (Bode_Core0_State == Bode_State_Idle) {
        return false;
    }
    int64_t Elapsed_Ms = (esp_timer_get_time() - Settle_Start_Us) / 1000LL;

    if (Bode_Core0_State == Bode_State_Wait_Settle) {
        if (Active_Sweep_Type == Bode_Sweep_Current_Id) {
            if (Elapsed_Ms >= (int64_t)BODE_CUR_PREALIGN_MS) {
                Active_Point_Index = 0U;
                Arm_Next_Frequency_Point(Active_Point_Index);
                Bode_Core0_State = Bode_State_Running_Point;
            }
        } else {
            // Speed sweep: wait until rotor is stably locked in SL_SPD near BODE_SPD_BIAS_RPM
            if (Elapsed_Ms >= (int64_t)BODE_SPD_LOCK_WAIT_TIMEOUT_MS) {
                App_Bode_Abort_Sweep("LOCK_TIMEOUT");
                return true;
            }
            if (Elapsed_Ms >= (int64_t)BODE_SPD_LOCK_WAIT_MIN_MS) {
                System_Telemetry_t Snap = {0};
                App_Foc_Read_Telemetry_And_Reset(&Snap);
                const Motor_Telemetry_t *M = &Snap.Motors[Active_Motor_Id];
                if (M->Hybrid_State == Hybrid_Substate_Observer_Closed &&
                    fabsf(M->Obs_Speed_Rpm - BODE_SPD_BIAS_RPM) <= BODE_SPD_LOCK_TOL_RPM) {
                    Active_Point_Index = 0U;
                    Arm_Next_Frequency_Point(Active_Point_Index);
                    Bode_Core0_State = Bode_State_Running_Point;
                }
            }
        }
        return false;
    }

    if (Bode_Core0_State == Bode_State_Running_Point && Point_Result_Ready) {
        float In_Sin = Result_In_Sin;
        float In_Cos = Result_In_Cos;
        float Out_Sin = Result_Out_Sin;
        float Out_Cos = Result_Out_Cos;
        uint32_t Sample_N = Result_Sample_Count;
        Point_Result_Ready = false;

        bool Is_Current = (Active_Sweep_Type == Bode_Sweep_Current_Id);
        float Freq_Hz = Is_Current ? Current_Freq_Table_Hz[Active_Point_Index] : Speed_Freq_Table_Hz[Active_Point_Index];
        float Scale = (Sample_N > 0U) ? (2.0f / (float)Sample_N) : 0.0f;

        float In_Amp = Scale * sqrtf(In_Sin * In_Sin + In_Cos * In_Cos);
        float Out_Amp = Scale * sqrtf(Out_Sin * Out_Sin + Out_Cos * Out_Cos);
        float Safe_In = (In_Amp > BODE_MIN_SIGNAL_EPS) ? In_Amp : BODE_MIN_SIGNAL_EPS;
        float Safe_Out = (Out_Amp > BODE_MIN_SIGNAL_EPS) ? Out_Amp : BODE_MIN_SIGNAL_EPS;
        float Mag_Db = 20.0f * log10f(Safe_Out / Safe_In);

        float Phase_In_Rad = atan2f(In_Cos, In_Sin);
        float Phase_Out_Rad = atan2f(Out_Cos, Out_Sin);
        float Phase_Deg = (Phase_Out_Rad - Phase_In_Rad) * MATH_RAD_TO_DEG_F;
        while (Phase_Deg > 180.0f) {
            Phase_Deg -= 360.0f;
        }
        while (Phase_Deg <= -180.0f) {
            Phase_Deg += 360.0f;
        }
        // Unwrap phase smoothly across consecutive frequencies
        if (Has_Prev_Phase) {
            while ((Phase_Deg - Prev_Phase_Deg) > 180.0f) {
                Phase_Deg -= 360.0f;
            }
            while ((Phase_Deg - Prev_Phase_Deg) < -180.0f) {
                Phase_Deg += 360.0f;
            }
        }
        Prev_Phase_Deg = Phase_Deg;
        Has_Prev_Phase = true;

        if (Mag_Db > Peak_Mag_Db) {
            Peak_Mag_Db = Mag_Db;
        }
        if (!Bw_Crossed && Active_Point_Index > 0U &&
            Prev_Mag_Db > BODE_BW_TARGET_DB && Mag_Db <= BODE_BW_TARGET_DB) {
            float Ratio = (Prev_Mag_Db - BODE_BW_TARGET_DB) / (Prev_Mag_Db - Mag_Db);
            Estimated_Bw_Hz = Prev_Freq_Hz + Ratio * (Freq_Hz - Prev_Freq_Hz);
            Bw_Crossed = true;
        }
        Prev_Freq_Hz = Freq_Hz;
        Prev_Mag_Db = Mag_Db;

        ESP_LOGI(Bode_Log_Tag,
                 "[BODE] type=%s motor=M%u idx=%lu/%lu f=%.2f mag_db=%.2f phase_deg=%.2f in_amp=%.4f out_amp=%.4f",
                 Get_Sweep_Type_Tag(Active_Sweep_Type),
                 (unsigned int)Active_Motor_Id,
                 (unsigned long)(Active_Point_Index + 1U),
                 (unsigned long)Active_Point_Count,
                 Freq_Hz, Mag_Db, Phase_Deg, In_Amp, Out_Amp);

        Active_Point_Index++;
        if (Active_Point_Index >= Active_Point_Count) {
            App_Bode_Abort_Sweep("OK");
            return true;
        }
        Arm_Next_Frequency_Point(Active_Point_Index);
    }
    return false;
}

// Common IRAM DFT sample accumulator shared by current (8 kHz) and speed (1 kHz) loops
static inline void Accumulate_Dft_Sample_Iram(float In_Val, float Out_Val)
{
    if (Core1_Stage == Bode_Core1_Settle || Core1_Stage == Bode_Core1_Measure) {
        if (Core1_Stage == Bode_Core1_Measure) {
            float In_Ac = In_Val - Active_Bias_Val;
            float Out_Ac = Out_Val - Active_Bias_Val;
            float Sin_V = Active_Last_Sin;
            float Cos_V = Active_Last_Cos;
            Acc_In_Sin += In_Ac * Sin_V;
            Acc_In_Cos += In_Ac * Cos_V;
            Acc_Out_Sin += Out_Ac * Sin_V;
            Acc_Out_Cos += Out_Ac * Cos_V;
        }

        Stage_Sample_Count++;
        float Next_Phase = Active_Phase_Rad + Active_Phase_Step_Rad;
        if (Next_Phase >= MATH_TWO_PI_F) {
            Next_Phase -= MATH_TWO_PI_F;
        }
        Active_Phase_Rad = Next_Phase;

        if (Core1_Stage == Bode_Core1_Settle && Stage_Sample_Count >= Settle_Target_Samples) {
            Acc_In_Sin = 0.0f;
            Acc_In_Cos = 0.0f;
            Acc_Out_Sin = 0.0f;
            Acc_Out_Cos = 0.0f;
            Stage_Sample_Count = 0U;
            Active_Phase_Rad = 0.0f;
            Core1_Stage = Bode_Core1_Measure;
        } else if (Core1_Stage == Bode_Core1_Measure && Stage_Sample_Count >= Measure_Target_Samples) {
            Result_In_Sin = Acc_In_Sin;
            Result_In_Cos = Acc_In_Cos;
            Result_Out_Sin = Acc_Out_Sin;
            Result_Out_Cos = Acc_Out_Cos;
            Result_Sample_Count = Stage_Sample_Count;
            Point_Result_Ready = true;
            Core1_Stage = Bode_Core1_Hold_Bias;
        }
    }
}

// Core 1 IRAM hook: return active d-axis reference during locked-rotor current sweep
float IRAM_ATTR App_Bode_Get_Current_Ref_Id(uint8_t Motor_Id, float Default_Id_Amp)
{
    if (Active_Sweep_Type != Bode_Sweep_Current_Id || Motor_Id != Active_Motor_Id) {
        return Default_Id_Amp;
    }
    if (Core1_Stage == Bode_Core1_Settle || Core1_Stage == Bode_Core1_Measure) {
        float Sin_V = 0.0f;
        float Cos_V = 1.0f;
        Bode_Fast_Sin_Cos(Active_Phase_Rad, &Sin_V, &Cos_V);
        Active_Last_Sin = Sin_V;
        Active_Last_Cos = Cos_V;
        return Active_Bias_Val + Active_Sine_Amp * Sin_V;
    }
    if (Core1_Stage == Bode_Core1_Hold_Bias) {
        return Active_Bias_Val;
    }
    return Default_Id_Amp;
}

// Core 1 IRAM hook: accumulate 8 kHz current-loop DFT sample
void IRAM_ATTR App_Bode_Accumulate_Current_Sample(uint8_t Motor_Id, float Id_Ref_Amp, float Id_Meas_Amp)
{
    if (Active_Sweep_Type != Bode_Sweep_Current_Id || Motor_Id != Active_Motor_Id) {
        return;
    }
    Accumulate_Dft_Sample_Iram(Id_Ref_Amp, Id_Meas_Amp);
}

// Core 1 IRAM hook: true when speed-loop sine injection owns Target_Rpm
bool IRAM_ATTR App_Bode_Is_Speed_Injection_Active(uint8_t Motor_Id)
{
    return (Active_Sweep_Type == Bode_Sweep_Speed_Rpm) &&
           (Motor_Id == Active_Motor_Id) &&
           (Core1_Stage == Bode_Core1_Settle || Core1_Stage == Bode_Core1_Measure);
}

// Core 1 IRAM hook: return active speed reference during speed-loop sweep
float IRAM_ATTR App_Bode_Get_Speed_Ref_Rpm(uint8_t Motor_Id, float Default_Rpm)
{
    if (Active_Sweep_Type != Bode_Sweep_Speed_Rpm || Motor_Id != Active_Motor_Id) {
        return Default_Rpm;
    }
    if (Core1_Stage == Bode_Core1_Settle || Core1_Stage == Bode_Core1_Measure) {
        float Sin_V = 0.0f;
        float Cos_V = 1.0f;
        Bode_Fast_Sin_Cos(Active_Phase_Rad, &Sin_V, &Cos_V);
        Active_Last_Sin = Sin_V;
        Active_Last_Cos = Cos_V;
        return Active_Bias_Val + Active_Sine_Amp * Sin_V;
    }
    return Default_Rpm;
}

// Core 1 IRAM hook: accumulate 1 kHz speed-loop DFT sample
void IRAM_ATTR App_Bode_Accumulate_Speed_Sample(uint8_t Motor_Id, float Rpm_Ref, float Rpm_Meas)
{
    if (Active_Sweep_Type != Bode_Sweep_Speed_Rpm || Motor_Id != Active_Motor_Id) {
        return;
    }
    Accumulate_Dft_Sample_Iram(Rpm_Ref, Rpm_Meas);
}
