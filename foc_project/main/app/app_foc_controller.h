#pragma once

#include "app_foc_config.h"

// Return pointer to global cross-core shared dual-motor FOC context
App_Dual_Foc_Shared_t *App_Foc_Get_Shared_Context(void);

// Initialize Core 1 real-time FOC controller, sine lookup table, and per-motor runtime states
void App_Foc_Controller_Init(void);

// Execute one step of Core 1 real-time supervisor FSM (16 kHz interleaved 8 kHz M0/M1 FOC)
void App_Foc_Controller_Step(void);

// Reset timing and peak-tracking telemetry accumulators
void App_Foc_Reset_Telemetry_Window(void);

// Atomically snapshot dual-motor telemetry and reset window accumulators
void App_Foc_Read_Telemetry_And_Reset(System_Telemetry_t *Out_Telemetry);

// Reset per-motor current PI integrators cleanly when transitioning modes
void App_Foc_Reset_Motor_State(uint8_t Motor_Id);
