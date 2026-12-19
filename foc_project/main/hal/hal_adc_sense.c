#include "hal_adc_sense.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

// ESP-IDF ADC1 oneshot driver handle (kept alive to maintain SAR ADC power domain)
static adc_oneshot_unit_handle_t Adc1_Unit_Handle = NULL;
// ESP-IDF ADC2 oneshot driver handle for DC bus voltage sampling
static adc_oneshot_unit_handle_t Adc2_Unit_Handle = NULL;
// ESP-IDF ADC1 eFuse line-fitting calibration handle
static adc_cali_handle_t Adc1_Cali_Handle = NULL;
// ESP-IDF ADC2 eFuse line-fitting calibration handle
static adc_cali_handle_t Adc2_Cali_Handle = NULL;
// Fallback ADC linear slope (mV/LSB) when ADC2 eFuse calibration is unavailable
static float Adc_Fallback_Slope_Mv_Per_Lsb = 0.80f;
// Fallback ADC linear offset (mV) when ADC2 eFuse calibration is unavailable
static float Adc_Fallback_Offset_Mv = 100.0f;

// Force ESP32 SAR1 ADC under direct software RTC register control
void Hal_Adc_Enter_Fast_Sar1_Mode(void)
{
    SENS.sar_read_ctrl.sar1_dig_force = 0;
    SENS.sar_meas_start1.meas1_start_force = 1;
    SENS.sar_meas_start1.sar1_en_pad_force = 1;
    SENS.sar_touch_ctrl1.xpd_hall_force = 1;
    SENS.sar_touch_ctrl1.hall_phase_force = 1;
}

// Configure all 4 INA240 current channels on ADC1 and Vbus on ADC2, then verify direct SAR1 reads
void Hal_Adc_Sense_Init(Hal_Adc_Calibration_Info_t *Out_Info)
{
    Hal_Adc_Calibration_Info_t Local_Info = {
        .Adc_Slope_Mv_Per_Lsb = 0.80f,
        .Adc_Offset_Mv = 100.0f,
        .Adc1_Cali_Valid = false,
        .Adc2_Cali_Valid = false,
    };

    adc_oneshot_unit_init_cfg_t Unit1_Config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&Unit1_Config, &Adc1_Unit_Handle));

    adc_oneshot_chan_cfg_t Channel_Config = {
        .atten = ADC_ATTEN_CONFIG,
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(Adc1_Unit_Handle, ADC1_CH_M0_CS1, &Channel_Config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(Adc1_Unit_Handle, ADC1_CH_M0_CS2, &Channel_Config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(Adc1_Unit_Handle, ADC1_CH_M1_CS1, &Channel_Config));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(Adc1_Unit_Handle, ADC1_CH_M1_CS2, &Channel_Config));

    adc_cali_line_fitting_config_t Cali1_Config = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_CONFIG,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_line_fitting(&Cali1_Config, &Adc1_Cali_Handle) == ESP_OK) {
        int Mv_Low = 0;
        int Mv_High = 0;
        if (adc_cali_raw_to_voltage(Adc1_Cali_Handle, 500, &Mv_Low) == ESP_OK &&
            adc_cali_raw_to_voltage(Adc1_Cali_Handle, 3000, &Mv_High) == ESP_OK &&
            Mv_High > Mv_Low) {
            Local_Info.Adc_Slope_Mv_Per_Lsb = (float)(Mv_High - Mv_Low) / 2500.0f;
            Local_Info.Adc_Offset_Mv = (float)Mv_Low - Local_Info.Adc_Slope_Mv_Per_Lsb * 500.0f;
            Local_Info.Adc1_Cali_Valid = true;
            Adc_Fallback_Slope_Mv_Per_Lsb = Local_Info.Adc_Slope_Mv_Per_Lsb;
            Adc_Fallback_Offset_Mv = Local_Info.Adc_Offset_Mv;
        }
    }

    // Prime all 4 SAR1 channels via official driver so attenuation & invert registers are initialized
    ESP_ERROR_CHECK(adc_oneshot_read(Adc1_Unit_Handle, ADC1_CH_M0_CS1, &Local_Info.M0_Oneshot_A));
    ESP_ERROR_CHECK(adc_oneshot_read(Adc1_Unit_Handle, ADC1_CH_M0_CS2, &Local_Info.M0_Oneshot_B));
    ESP_ERROR_CHECK(adc_oneshot_read(Adc1_Unit_Handle, ADC1_CH_M1_CS1, &Local_Info.M1_Oneshot_A));
    ESP_ERROR_CHECK(adc_oneshot_read(Adc1_Unit_Handle, ADC1_CH_M1_CS2, &Local_Info.M1_Oneshot_B));

    // ADC2: DC bus voltage VIN_MEA
    adc_oneshot_unit_init_cfg_t Unit2_Config = {
        .unit_id = ADC_UNIT_2,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&Unit2_Config, &Adc2_Unit_Handle));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(Adc2_Unit_Handle, ADC2_CH_VBUS, &Channel_Config));

    adc_cali_line_fitting_config_t Cali2_Config = {
        .unit_id = ADC_UNIT_2,
        .atten = ADC_ATTEN_CONFIG,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_cali_create_scheme_line_fitting(&Cali2_Config, &Adc2_Cali_Handle) == ESP_OK) {
        Local_Info.Adc2_Cali_Valid = true;
    }

    // Enter direct SAR1 register mode and cross-check all 4 channels
    Hal_Adc_Enter_Fast_Sar1_Mode();
    Local_Info.M0_Fast_A = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M0_CS1);
    Local_Info.M0_Fast_B = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M0_CS2);
    Local_Info.M1_Fast_A = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M1_CS1);
    Local_Info.M1_Fast_B = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M1_CS2);

    if (Out_Info != NULL) {
        *Out_Info = Local_Info;
    }
}

// Average 32 ADC2 readings on VIN_MEA and convert to DC bus voltage (V)
float Hal_Adc_Read_Vbus_Volt(int *Out_Raw_Avg, int *Out_Mv_Avg)
{
    int64_t Sum_Raw = 0;
    int64_t Sum_Mv = 0;

    for (int Index = 0; Index < ADC_VBUS_AVG_SAMPLES; Index++) {
        int Raw_Value = 0;
        int Mv_Value = 0;
        ESP_ERROR_CHECK(adc_oneshot_read(Adc2_Unit_Handle, ADC2_CH_VBUS, &Raw_Value));
        Sum_Raw += Raw_Value;
        if (Adc2_Cali_Handle != NULL &&
            adc_cali_raw_to_voltage(Adc2_Cali_Handle, Raw_Value, &Mv_Value) == ESP_OK) {
            Sum_Mv += Mv_Value;
        } else {
            Sum_Mv += (int)(Adc_Fallback_Slope_Mv_Per_Lsb * (float)Raw_Value + Adc_Fallback_Offset_Mv);
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    int Raw_Avg = (int)(Sum_Raw / ADC_VBUS_AVG_SAMPLES);
    int Mv_Avg = (int)(Sum_Mv / ADC_VBUS_AVG_SAMPLES);
    if (Out_Raw_Avg != NULL) {
        *Out_Raw_Avg = Raw_Avg;
    }
    if (Out_Mv_Avg != NULL) {
        *Out_Mv_Avg = Mv_Avg;
    }
    return ((float)Mv_Avg) * VBUS_DIVIDER_RATIO / 1000.0f;
}
