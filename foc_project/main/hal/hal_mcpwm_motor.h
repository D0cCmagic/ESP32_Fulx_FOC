#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Dual-motor count and index constants
#define MOTOR_CHANNEL_COUNT     2U
#define MOTOR_ID_0              0U
#define MOTOR_ID_1              1U
#define MOTOR_ID_NONE           (-1)

// 16 kHz silent center-aligned 3-PWM carrier; interleaved 8 kHz FOC control per motor
#define PWM_TIMER_RES_HZ        16000000U
#define PWM_CARRIER_FREQ_HZ     16000U
#define PWM_PERIOD_TICKS        (PWM_TIMER_RES_HZ / PWM_CARRIER_FREQ_HZ)    // 1000
#define PWM_PEAK_TICKS          (PWM_PERIOD_TICKS / 2U)                     // 500
#define PWM_ZERO_CMP_TICKS      (PWM_PEAK_TICKS / 2U)                       // 250 (50% = 0 V)
#define PWM_ISR_OCP_LIMIT_TICKS 3

// Atomic ISR-to-Core1 sample packet for one interleaved motor tick
typedef struct {
    uint32_t Sequence_Number;       // Monotonic global 16 kHz TEZ tick sequence counter
    uint32_t Entry_Cpu_Cycle;       // CPU cycle counter captured on ISR entry
    uint32_t Exit_Cpu_Cycle;        // CPU cycle counter captured before ISR exit
    uint8_t Motor_Id;               // Interleaved motor sampled on this tick (0=M0, 1=M1)
    int16_t Raw_Phase_A;            // Raw 12-bit SAR1 reading for Phase A shunt
    int16_t Raw_Phase_B;            // Raw 12-bit SAR1 reading for Phase B shunt
    bool Emergency_Ocp_Tripped;     // True if ISR integer fast OCP latched on either motor
    int8_t Emergency_Ocp_Motor_Id;  // Motor index that triggered ISR fast OCP (-1 if none)
} Hal_Mcpwm_Isr_Frame_t;

// Initialize MCPWM Group 0 (M0) and Group 1 (M1) on Core 1 with all 6 phases forced LOW
void Hal_Mcpwm_Init_Dual_Force_Low(TaskHandle_t Target_Realtime_Task);

// Start both MCPWM timers synchronously to begin 16 kHz interleaved TEZ interrupts
void Hal_Mcpwm_Start_Dual_Timers(void);

// Stop both MCPWM timers cleanly when entering idle or fault shutdown
void Hal_Mcpwm_Stop_Dual_Timers(void);

// Configure integer-only ISR emergency OCP bounds for one motor channel
void Hal_Mcpwm_Config_Isr_Ocp_Raw(uint8_t Motor_Id, int32_t Zero_Raw_A, int32_t Zero_Raw_B, int32_t Limit_Delta_Raw);

// Reset latched ISR emergency OCP state before restarting motors
void Hal_Mcpwm_Clear_Isr_Ocp_Latch(void);

// Enable (release force) or disable (force LOW) 3-phase PWM output for one motor channel
void Hal_Mcpwm_Set_Motor_Output_Enable(uint8_t Motor_Id, bool Enable_Flag);

// Update 3-phase comparator shadow registers for one motor channel
void Hal_Mcpwm_Set_Compare_Ticks(uint8_t Motor_Id, uint32_t Compare_A, uint32_t Compare_B, uint32_t Compare_C);

// Immediately clamp all 6 phases (M0 & M1) to 50% compare and force outputs LOW
void Hal_Mcpwm_Force_All_Shutdown_Low(void);

// Atomically read the latest ISR sample frame produced by the 16 kHz TEZ interrupt
void Hal_Mcpwm_Read_Latest_Isr_Frame(Hal_Mcpwm_Isr_Frame_t *Out_Frame);
