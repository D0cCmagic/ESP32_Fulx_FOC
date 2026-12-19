#pragma once

#include <stdint.h>
#include <stdbool.h>

// Ortega nonlinear flux observer + normalized-error PLL state per motor
typedef struct {
    float Stator_Flux_Alpha_Wb;     // Estimated alpha-axis total stator flux x_alpha (Wb)
    float Stator_Flux_Beta_Wb;      // Estimated beta-axis total stator flux x_beta (Wb)
    float Rotor_Flux_Alpha_Wb;      // Estimated alpha-axis rotor PM flux psi_r_alpha (Wb)
    float Rotor_Flux_Beta_Wb;       // Estimated beta-axis rotor PM flux psi_r_beta (Wb)
    float Obs_Angle_Rad;            // Direct atan2f rotor electrical angle [0, 2*pi) (rad)
    float Pll_Angle_Rad;            // PLL tracked electrical angle [0, 2*pi) (rad)
    float Pll_We_Integrator_Rad_S;  // PLL PI integrator state (rad/s)
    float Pll_We_Raw_Rad_S;         // Unfiltered PLL electrical angular velocity (rad/s)
    float Est_We_Filt_Rad_S;        // Low-pass filtered electrical angular velocity (rad/s)
    float Est_Speed_Rpm;            // Filtered mechanical speed estimate (RPM)
    float Est_Flux_Mag_Wb;          // Instantaneous rotor flux vector magnitude (Wb)
    float Rs_Est_Ohm;               // Active stator phase resistance estimate (auto-calibrated & thermal-adapted)
} App_Flux_Observer_t;

// Reset observer and initialize rotor PM flux vector at known electrical angle (used by Scheme A align)
void App_Flux_Observer_Init_At_Angle(App_Flux_Observer_t *Obs,
                                     float Init_Angle_Rad,
                                     float I_Alpha_Amp,
                                     float I_Beta_Amp);

// Run one 8 kHz Ortega nonlinear flux observer + PLL update step
void App_Flux_Observer_Update(App_Flux_Observer_t *Obs,
                              float V_Alpha_Volt,
                              float V_Beta_Volt,
                              float I_Alpha_Amp,
                              float I_Beta_Amp,
                              float Ts_Sec);

// Compute shortest signed angular difference (Angle_A - Angle_B) wrapped to (-pi, +pi]
float App_Flux_Observer_Wrap_Angle_Diff(float Angle_A_Rad, float Angle_B_Rad);

// Fast IRAM-resident single-precision square root (avoids Flash libm cache misses on Core 1)
float App_Flux_Observer_Fast_Sqrtf(float Value);
