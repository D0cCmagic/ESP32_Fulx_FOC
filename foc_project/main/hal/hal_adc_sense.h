#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "hal/adc_types.h"
#include "soc/sens_struct.h"

// Dengfoc-V4 dual-motor ADC hardware mapping verified against V4-原理图.pdf & Milestone 1 hardware test
// Note: On Dengfoc-V4 PCB (U12 mirrored layout), M1_OUT1 (Phase A) maps to GPIO35 (CH7) and M1_OUT2 (Phase B) to GPIO34 (CH6)
#define ADC1_CH_M0_CS1          ADC_CHANNEL_3   // GPIO39 (M0 Phase A inline shunt -> M0_OUT1)
#define ADC1_CH_M0_CS2          ADC_CHANNEL_0   // GPIO36 (M0 Phase B inline shunt -> M0_OUT2)
#define ADC1_CH_M1_CS1          ADC_CHANNEL_7   // GPIO35 (M1 Phase A inline shunt -> M1_OUT1)
#define ADC1_CH_M1_CS2          ADC_CHANNEL_6   // GPIO34 (M1 Phase B inline shunt -> M1_OUT2)
#define ADC2_CH_VBUS            ADC_CHANNEL_4   // GPIO13 (VIN_MEA, Wi-Fi disabled)

#define ADC_ATTEN_CONFIG        ADC_ATTEN_DB_12
#define ADC_VBUS_AVG_SAMPLES    32
#define ADC_SAR1_WAIT_US        4
#define VBUS_DIVIDER_RATIO      8.5f            // (7.5k + 1k) / 1k
#define CURRENT_SENSE_MV_PER_A  500.0f          // 10 mOhm * 50 V/V (INA240A2PWR)

// Calibration summary returned by Hal_Adc_Sense_Init
typedef struct {
    float Adc_Slope_Mv_Per_Lsb;     // Linearized ADC1 slope in mV per LSB
    float Adc_Offset_Mv;            // Linearized ADC1 zero-code intercept in mV
    bool Adc1_Cali_Valid;           // True if ADC1 eFuse calibration succeeded
    bool Adc2_Cali_Valid;           // True if ADC2 eFuse calibration succeeded
    int M0_Oneshot_A;               // Pre-check oneshot reading for M0 CS1
    int M0_Oneshot_B;               // Pre-check oneshot reading for M0 CS2
    int M1_Oneshot_A;               // Pre-check oneshot reading for M1 CS1
    int M1_Oneshot_B;               // Pre-check oneshot reading for M1 CS2
    int M0_Fast_A;                  // Pre-check SAR1 direct register reading for M0 CS1
    int M0_Fast_B;                  // Pre-check SAR1 direct register reading for M0 CS2
    int M1_Fast_A;                  // Pre-check SAR1 direct register reading for M1 CS1
    int M1_Fast_B;                  // Pre-check SAR1 direct register reading for M1 CS2
} Hal_Adc_Calibration_Info_t;

// Initialize ADC1 (4 current channels) & ADC2 (Vbus), eFuse calibration, and direct SAR1 mode
void Hal_Adc_Sense_Init(Hal_Adc_Calibration_Info_t *Out_Info);

// Read averaged DC bus voltage via ADC2 (only call while PWM outputs are idle/safe)
float Hal_Adc_Read_Vbus_Volt(int *Out_Raw_Avg, int *Out_Mv_Avg);

// Switch ESP32 SAR1 controller into direct RTC register mode for lock-free ISR sampling
void Hal_Adc_Enter_Fast_Sar1_Mode(void);

// Direct ESP32 SAR1 register read: IRAM-safe, zero float, zero mutex, APB-paced
static inline int IRAM_ATTR Hal_Adc_Read_Sar1_Raw_Fast(adc_channel_t Channel_Id)
{
    SENS.sar_meas_start1.sar1_en_pad = (1U << (uint32_t)Channel_Id);
    SENS.sar_meas_start1.meas1_start_sar = 0;
    SENS.sar_meas_start1.meas1_start_sar = 1;
    // 12-bit SAR1 conversion takes ~7-8 us; 4 us pre-wait avoids saturating APB/RTC bridge
    esp_rom_delay_us(ADC_SAR1_WAIT_US);
    while (!SENS.sar_meas_start1.meas1_done_sar) {
        __asm__ volatile("nop; nop; nop; nop; nop; nop; nop; nop;");
    }
    return (int)(SENS.sar_meas_start1.meas1_data_sar & 0x0FFFU);
}
