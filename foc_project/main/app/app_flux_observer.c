#include "app_flux_observer.h"
#include <math.h>
#include "esp_attr.h"
#include "app_foc_config.h"

// Fast 256-entry sine lookup table for PLL trig to minimize Core 1 loop time
static float Observer_Sin_Lut[SIN_LUT_SIZE + 1];
// Tracks whether Observer_Sin_Lut has been initialized
static bool Observer_Lut_Ready = false;

// Populate local sine table once for fast PLL sin/cos calculation
static void IRAM_ATTR Ensure_Observer_Sin_Lut(void)
{
    if (Observer_Lut_Ready) {
        return;
    }
    for (int Index = 0; Index <= SIN_LUT_SIZE; Index++) {
        Observer_Sin_Lut[Index] = sinf((MATH_TWO_PI_F * (float)Index) / (float)SIN_LUT_SIZE);
    }
    Observer_Lut_Ready = true;
}

// Fast LUT-interpolated sine and cosine with negative-angle floor guard
static inline void Observer_Fast_Sin_Cos(float Angle_Rad, float *Out_Sin, float *Out_Cos)
{
    float Index_Float = Angle_Rad * ((float)SIN_LUT_SIZE / MATH_TWO_PI_F);
    int Floor_Idx = (int)Index_Float;
    if ((float)Floor_Idx > Index_Float) {
        Floor_Idx--;
    }
    int Base_Index = Floor_Idx & (SIN_LUT_SIZE - 1);
    float Frac = Index_Float - (float)Floor_Idx;
    *Out_Sin = Observer_Sin_Lut[Base_Index] + Frac * (Observer_Sin_Lut[Base_Index + 1] - Observer_Sin_Lut[Base_Index]);

    int Cos_Index = (Base_Index + (SIN_LUT_SIZE / 4)) & (SIN_LUT_SIZE - 1);
    *Out_Cos = Observer_Sin_Lut[Cos_Index] + Frac * (Observer_Sin_Lut[Cos_Index + 1] - Observer_Sin_Lut[Cos_Index]);
}

// Clamp floating-point value to symmetric/asymmetric bounds
static inline float Clamp_Observer_Float(float Value, float Low_Val, float High_Val)
{
    if (Value < Low_Val) {
        return Low_Val;
    }
    if (Value > High_Val) {
        return High_Val;
    }
    return Value;
}

// Wrap electrical angle into [0, 2*pi)
static inline float Wrap_Angle_Zero_To_Two_Pi(float Angle_Rad)
{
    while (Angle_Rad >= MATH_TWO_PI_F) {
        Angle_Rad -= MATH_TWO_PI_F;
    }
    while (Angle_Rad < 0.0f) {
        Angle_Rad += MATH_TWO_PI_F;
    }
    return Angle_Rad;
}

// Fast IRAM-resident single-precision square root (3 Newton-Raphson iterations, full 24-bit accuracy)
float IRAM_ATTR App_Flux_Observer_Fast_Sqrtf(float Value)
{
    if (Value <= 0.0f) {
        return 0.0f;
    }
    union {
        float Float_Val;
        uint32_t Bits_Val;
    } Approx = { .Float_Val = Value };
    Approx.Bits_Val = (Approx.Bits_Val >> 1) + 0x1fc00000U;
    float Guess = Approx.Float_Val;
    Guess = 0.5f * (Guess + Value / Guess);
    Guess = 0.5f * (Guess + Value / Guess);
    Guess = 0.5f * (Guess + Value / Guess);
    return Guess;
}

// Minimax polynomial approximation of atan(z) for |z| <= 1 (max error < 0.003 deg, pure IRAM)
static inline float Fast_Atan_Unit_Iram(float Z_Val)
{
    float Z2 = Z_Val * Z_Val;
    return Z_Val * (0.9998660f + Z2 * (-0.3302995f + Z2 * (0.1801410f + Z2 * (-0.0851330f + Z2 * 0.0208351f))));
}

// Fast 4-quadrant IRAM-resident atan2f replacement (zero Flash libm calls on Core 1)
static float IRAM_ATTR Fast_Atan2f_Iram(float Y_Val, float X_Val)
{
    float Abs_X = (X_Val >= 0.0f) ? X_Val : -X_Val;
    float Abs_Y = (Y_Val >= 0.0f) ? Y_Val : -Y_Val;
    if (Abs_X < 1e-12f && Abs_Y < 1e-12f) {
        return 0.0f;
    }
    float Angle_Rad = 0.0f;
    if (Abs_X >= Abs_Y) {
        Angle_Rad = Fast_Atan_Unit_Iram(Y_Val / X_Val);
        if (X_Val < 0.0f) {
            Angle_Rad += (Y_Val >= 0.0f) ? MATH_PI_F : -MATH_PI_F;
        }
    } else {
        Angle_Rad = -Fast_Atan_Unit_Iram(X_Val / Y_Val);
        Angle_Rad += (Y_Val >= 0.0f) ? MATH_HALF_PI_F : -MATH_HALF_PI_F;
    }
    return Angle_Rad;
}

// Compute shortest signed angle error in (-pi, +pi]
float IRAM_ATTR App_Flux_Observer_Wrap_Angle_Diff(float Angle_A_Rad, float Angle_B_Rad)
{
    float Diff_Rad = Angle_A_Rad - Angle_B_Rad;
    while (Diff_Rad > MATH_PI_F) {
        Diff_Rad -= MATH_TWO_PI_F;
    }
    while (Diff_Rad <= -MATH_PI_F) {
        Diff_Rad += MATH_TWO_PI_F;
    }
    return Diff_Rad;
}

// Preload stator flux x = psi_f*[cos, sin] + Ls*i so initial angle error is ~0 deg after alignment
void IRAM_ATTR App_Flux_Observer_Init_At_Angle(App_Flux_Observer_t *Obs,
                                               float Init_Angle_Rad,
                                               float I_Alpha_Amp,
                                               float I_Beta_Amp)
{
    if (Obs == NULL) {
        return;
    }
    Ensure_Observer_Sin_Lut();
    float Wrapped_Angle = Wrap_Angle_Zero_To_Two_Pi(Init_Angle_Rad);
    float Sin_A = 0.0f;
    float Cos_A = 1.0f;
    Observer_Fast_Sin_Cos(Wrapped_Angle, &Sin_A, &Cos_A);

    Obs->Rotor_Flux_Alpha_Wb = MOTOR_FLUX_WB * Cos_A;
    Obs->Rotor_Flux_Beta_Wb = MOTOR_FLUX_WB * Sin_A;
    Obs->Stator_Flux_Alpha_Wb = Obs->Rotor_Flux_Alpha_Wb + MOTOR_LS_HENRY * I_Alpha_Amp;
    Obs->Stator_Flux_Beta_Wb = Obs->Rotor_Flux_Beta_Wb + MOTOR_LS_HENRY * I_Beta_Amp;
    Obs->Obs_Angle_Rad = Wrapped_Angle;
    Obs->Pll_Angle_Rad = Wrapped_Angle;
    Obs->Pll_We_Integrator_Rad_S = 0.0f;
    Obs->Pll_We_Raw_Rad_S = 0.0f;
    Obs->Est_We_Filt_Rad_S = 0.0f;
    Obs->Est_Speed_Rpm = 0.0f;
    Obs->Est_Flux_Mag_Wb = MOTOR_FLUX_WB;
    if (Obs->Rs_Est_Ohm < RS_EST_MIN_OHM || Obs->Rs_Est_Ohm > RS_EST_MAX_OHM) {
        Obs->Rs_Est_Ohm = MOTOR_RS_OHM;
    }
}

// Execute one discrete Ortega nonlinear flux observer & normalized cross-product PLL iteration
void IRAM_ATTR App_Flux_Observer_Update(App_Flux_Observer_t *Obs,
                              float V_Alpha_Volt,
                              float V_Beta_Volt,
                              float I_Alpha_Amp,
                              float I_Beta_Amp,
                              float Ts_Sec)
{
    // 1. Compute rotor PM flux estimate from current stator flux & measured current
    float Psi_R_Alpha = Obs->Stator_Flux_Alpha_Wb - MOTOR_LS_HENRY * I_Alpha_Amp;
    float Psi_R_Beta = Obs->Stator_Flux_Beta_Wb - MOTOR_LS_HENRY * I_Beta_Amp;

    // 2. Nonlinear radial magnitude correction: gamma * (psi_f^2 - ||psi_r||^2) * psi_r
    float Psi_Mag_Sq = Psi_R_Alpha * Psi_R_Alpha + Psi_R_Beta * Psi_R_Beta;
    float Err_Limit = OBSERVER_ERR_CLAMP_FACTOR * OBSERVER_FLUX_SQ_TARGET;
    float Flux_Sq_Err = Clamp_Observer_Float(OBSERVER_FLUX_SQ_TARGET - Psi_Mag_Sq, -Err_Limit, Err_Limit);
    float Correction_Gain = OBSERVER_GAMMA_GAIN * Flux_Sq_Err;

    // 3. Integrate stator flux x_dot = v - Rs_est*i + gamma*(psi_f^2 - ||psi_r||^2)*psi_r
    float Active_Rs = Obs->Rs_Est_Ohm;
    if (Active_Rs < RS_EST_MIN_OHM || Active_Rs > RS_EST_MAX_OHM) {
        Active_Rs = MOTOR_RS_OHM;
    }
    float Dx_Alpha = V_Alpha_Volt - Active_Rs * I_Alpha_Amp + Correction_Gain * Psi_R_Alpha;
    float Dx_Beta = V_Beta_Volt - Active_Rs * I_Beta_Amp + Correction_Gain * Psi_R_Beta;
    Obs->Stator_Flux_Alpha_Wb += Ts_Sec * Dx_Alpha;
    Obs->Stator_Flux_Beta_Wb += Ts_Sec * Dx_Beta;

    // 4. Updated rotor PM flux & direct atan2f angle (zero lag during acceleration)
    Psi_R_Alpha = Obs->Stator_Flux_Alpha_Wb - MOTOR_LS_HENRY * I_Alpha_Amp;
    Psi_R_Beta = Obs->Stator_Flux_Beta_Wb - MOTOR_LS_HENRY * I_Beta_Amp;
    Obs->Rotor_Flux_Alpha_Wb = Psi_R_Alpha;
    Obs->Rotor_Flux_Beta_Wb = Psi_R_Beta;

    float Psi_Mag = App_Flux_Observer_Fast_Sqrtf(Psi_R_Alpha * Psi_R_Alpha + Psi_R_Beta * Psi_R_Beta);
    Obs->Est_Flux_Mag_Wb = Psi_Mag;

    float Raw_Angle = Fast_Atan2f_Iram(Psi_R_Beta, Psi_R_Alpha);
    if (Raw_Angle < 0.0f) {
        Raw_Angle += MATH_TWO_PI_F;
    }
    Obs->Obs_Angle_Rad = Raw_Angle;

    // 5. Normalized cross-product PLL for smooth electrical & mechanical speed estimation
    float Sin_Pll = 0.0f;
    float Cos_Pll = 1.0f;
    Observer_Fast_Sin_Cos(Obs->Pll_Angle_Rad, &Sin_Pll, &Cos_Pll);
    float Inv_Mag = (Psi_Mag > (0.1f * MOTOR_FLUX_WB)) ? (1.0f / Psi_Mag) : (1.0f / MOTOR_FLUX_WB);
    float Phase_Err = (Psi_R_Beta * Cos_Pll - Psi_R_Alpha * Sin_Pll) * Inv_Mag;

    Obs->Pll_We_Integrator_Rad_S = Clamp_Observer_Float(
        Obs->Pll_We_Integrator_Rad_S + PLL_KI_GAIN * Ts_Sec * Phase_Err,
        -OBSERVER_MAX_WE_RAD_S,
        OBSERVER_MAX_WE_RAD_S);
    Obs->Pll_We_Raw_Rad_S = Clamp_Observer_Float(
        Obs->Pll_We_Integrator_Rad_S + PLL_KP_GAIN * Phase_Err,
        -OBSERVER_MAX_WE_RAD_S,
        OBSERVER_MAX_WE_RAD_S);
    Obs->Pll_Angle_Rad = Wrap_Angle_Zero_To_Two_Pi(Obs->Pll_Angle_Rad + Obs->Pll_We_Raw_Rad_S * Ts_Sec);

    Obs->Est_We_Filt_Rad_S += PLL_SPEED_LPF_ALPHA * (Obs->Pll_We_Raw_Rad_S - Obs->Est_We_Filt_Rad_S);
    Obs->Est_Speed_Rpm = Obs->Est_We_Filt_Rad_S * WE_RAD_S_TO_RPM;
}
