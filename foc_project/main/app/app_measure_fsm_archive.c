#include "app_measure_fsm.h"
#include <stdio.h>
#include <math.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "hal_uart_console.h"
#include "hal_board_gpio.h"
#include "hal_adc_sense.h"
#include "hal_mcpwm_motor.h"
#include "app_foc_types.h"
#include "app_foc_realtime.h"

static const char *Log_Tag = "FOC_MEAS";

static Measure_Fsm_State_t Current_Fsm_State = Measure_State_Boot_Init;
static const char *Fault_Reason_Text = "None";

// Measurement results across FSM states
static float Rs_Vd1_Volt = V_RS_DEFAULT_STEP1;
static float Rs_Vd2_Volt = V_RS_DEFAULT_STEP2;
static App_Steady_Avg_Result_t Rs_Point1_Avg = {0};
static App_Steady_Avg_Result_t Rs_Point2_Avg = {0};
static float Measured_Rs_Ohm = 0.0f;
static float Measured_Vdt_Volt = 0.0f;
static float Measured_Ls_Henry = LS_FALLBACK_HENRIES;
static float Measured_Psi30_Raw_Wb = 0.0f;
static float Measured_Psi30_Comp_Wb = 0.0f;
static float Measured_Psi50_Raw_Wb = 0.0f;
static float Measured_Psi50_Comp_Wb = 0.0f;
static float Measured_Psi_Avg_Wb = 0.0f;

static void Transition_To_Fault(const char *Reason_Text)
{
    Fault_Reason_Text = Reason_Text;
    Current_Fsm_State = Measure_State_Fault_Stop;
}

static bool Check_Core1_Fault(const App_Foc_Shared_Data_t *Data)
{
    if (!Data->Fault_Active) {
        return false;
    }
    if (Data->Fault_Code == Fault_Code_Isr_Emergency_Ocp) {
        Transition_To_Fault("ISR 整型快保护触发过流 (>1.5 A 连续 3 拍)");
    } else {
        Transition_To_Fault("Core 1 实时任务软件过流保护触发 (>1.5 A 连续 3 拍)");
    }
    return true;
}

static bool Delay_Ms_Or_Fault(const App_Foc_Shared_Data_t *Data, uint32_t Total_Ms)
{
    uint32_t Elapsed_Ms = 0;
    while (Elapsed_Ms < Total_Ms) {
        if (Data->Fault_Active) {
            return false;
        }
        uint32_t Step_Ms = (Total_Ms - Elapsed_Ms > 10U) ? 10U : (Total_Ms - Elapsed_Ms);
        vTaskDelay(pdMS_TO_TICKS(Step_Ms));
        Elapsed_Ms += Step_Ms;
    }
    return !Data->Fault_Active;
}

static float Clamp_Float_Local(float Value, float Low_Val, float High_Val)
{
    if (Value < Low_Val) return Low_Val;
    if (Value > High_Val) return High_Val;
    return Value;
}

static void Run_Zero_Drift_Calibration(App_Foc_Shared_Data_t *Data)
{
    int64_t Sum_A = 0;
    int64_t Sum_B = 0;
    int32_t Min_A = 4095;
    int32_t Max_A = 0;
    int32_t Min_B = 4095;
    int32_t Max_B = 0;

    for (int Index = 0; Index < ZERO_CAL_SAMPLE_COUNT; Index++) {
        int32_t Raw_A = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_CS1);
        int32_t Raw_B = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_CS2);
        Sum_A += Raw_A;
        Sum_B += Raw_B;
        if (Raw_A < Min_A) Min_A = Raw_A;
        if (Raw_A > Max_A) Max_A = Raw_A;
        if (Raw_B < Min_B) Min_B = Raw_B;
        if (Raw_B > Max_B) Max_B = Raw_B;
        esp_rom_delay_us(20);
    }

    Data->Zero_Raw_Phase_A = (float)Sum_A / (float)ZERO_CAL_SAMPLE_COUNT;
    Data->Zero_Raw_Phase_B = (float)Sum_B / (float)ZERO_CAL_SAMPLE_COUNT;

    // Configure ISR integer-only emergency OCP raw threshold (zero float inside ISR)
    int32_t Zero_Int_A = (int32_t)(Data->Zero_Raw_Phase_A + 0.5f);
    int32_t Zero_Int_B = (int32_t)(Data->Zero_Raw_Phase_B + 0.5f);
    int32_t Ocp_Raw_Delta = (int32_t)((I_OCP_LIMIT_AMP * CURRENT_SENSE_MV_PER_A) / Data->Adc_Slope_Mv_Per_Lsb + 0.5f);
    Hal_Mcpwm_Config_Isr_Ocp_Raw(Zero_Int_A, Zero_Int_B, Ocp_Raw_Delta);

    float Zero_Mv_A = Data->Adc_Slope_Mv_Per_Lsb * Data->Zero_Raw_Phase_A + Data->Adc_Offset_Mv;
    float Zero_Mv_B = Data->Adc_Slope_Mv_Per_Lsb * Data->Zero_Raw_Phase_B + Data->Adc_Offset_Mv;
    ESP_LOGI(Log_Tag, "零漂校准 (%d点): CS1=%.1f (%.1f mV, p-p=%ld) | CS2=%.1f (%.1f mV, p-p=%ld) | ISR整型OCP=+/-%ld LSB",
             ZERO_CAL_SAMPLE_COUNT,
             Data->Zero_Raw_Phase_A, Zero_Mv_A, (long)(Max_A - Min_A),
             Data->Zero_Raw_Phase_B, Zero_Mv_B, (long)(Max_B - Min_B),
             (long)Ocp_Raw_Delta);
}

static bool Measure_Flux_At_Freq(App_Foc_Shared_Data_t *Data,
                                 float Target_Fe_Hz,
                                 float Spin_Volt,
                                 float *Out_Psi_Raw_Wb,
                                 float *Out_Psi_Comp_Wb)
{
    float We_Target = MATH_TWO_PI_F * Target_Fe_Hz;
    float We_Start = Data->Cmd_We_Rad_Per_Sec;
    Data->Cmd_Vd_Volt = Spin_Volt;
    Data->Cmd_Vq_Volt = 0.0f;
    Data->Control_Mode = Foc_Mode_Spin;

    const int Ramp_Steps = 100;
    for (int Step = 1; Step <= Ramp_Steps; Step++) {
        if (Data->Fault_Active) {
            return false;
        }
        Data->Cmd_We_Rad_Per_Sec = We_Start + (We_Target - We_Start) * ((float)Step / (float)Ramp_Steps);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    // Wait 1.0 s for mechanical rotor oscillation damping
    if (!Delay_Ms_Or_Fault(Data, 1000)) {
        return false;
    }

    App_Steady_Avg_Result_t Spin_Avg = {0};
    if (!App_Foc_Run_Steady_Avg_Blocking(AVG_WINDOW_TICKS, &Spin_Avg)) {
        return false;
    }

    float Ed_Raw = Spin_Avg.Vd_Volt - Measured_Rs_Ohm * Spin_Avg.Id_Amp + We_Target * Measured_Ls_Henry * Spin_Avg.Iq_Amp;
    float Eq_Raw = Spin_Avg.Vq_Volt - Measured_Rs_Ohm * Spin_Avg.Iq_Amp - We_Target * Measured_Ls_Henry * Spin_Avg.Id_Amp;
    float Psi_Raw = sqrtf(Ed_Raw * Ed_Raw + Eq_Raw * Eq_Raw) / We_Target;

    float Current_Mag = sqrtf(Spin_Avg.Id_Amp * Spin_Avg.Id_Amp + Spin_Avg.Iq_Amp * Spin_Avg.Iq_Amp);
    float Vd_Comp = Spin_Avg.Vd_Volt;
    float Vq_Comp = Spin_Avg.Vq_Volt;
    if (Measured_Vdt_Volt > 0.0f && Current_Mag > 0.05f) {
        Vd_Comp -= Measured_Vdt_Volt * (Spin_Avg.Id_Amp / Current_Mag);
        Vq_Comp -= Measured_Vdt_Volt * (Spin_Avg.Iq_Amp / Current_Mag);
    }
    float Ed_Comp = Vd_Comp - Measured_Rs_Ohm * Spin_Avg.Id_Amp + We_Target * Measured_Ls_Henry * Spin_Avg.Iq_Amp;
    float Eq_Comp = Vq_Comp - Measured_Rs_Ohm * Spin_Avg.Iq_Amp - We_Target * Measured_Ls_Henry * Spin_Avg.Id_Amp;
    float Psi_Comp = sqrtf(Ed_Comp * Ed_Comp + Eq_Comp * Eq_Comp) / We_Target;

    ESP_LOGI(Log_Tag,
             "fe=%.0f Hz (we=%.1f): Vd=%.2f V, Id=%+.3f A, Iq=%+.3f A (|I|=%.3f A) -> psi_raw=%.5f Wb, psi_comp=%.5f Wb",
             Target_Fe_Hz, We_Target, Spin_Avg.Vd_Volt,
             Spin_Avg.Id_Amp, Spin_Avg.Iq_Amp, Current_Mag,
             Psi_Raw, Psi_Comp);

    *Out_Psi_Raw_Wb = Psi_Raw;
    *Out_Psi_Comp_Wb = Psi_Comp;
    return true;
}

void App_Measure_Fsm_Init(void)
{
    Current_Fsm_State = Measure_State_Boot_Init;
    Fault_Reason_Text = "None";
    Rs_Vd1_Volt = V_RS_DEFAULT_STEP1;
    Rs_Vd2_Volt = V_RS_DEFAULT_STEP2;
    Measured_Rs_Ohm = 0.0f;
    Measured_Vdt_Volt = 0.0f;
    Measured_Ls_Henry = LS_FALLBACK_HENRIES;
    Measured_Psi30_Raw_Wb = 0.0f;
    Measured_Psi30_Comp_Wb = 0.0f;
    Measured_Psi50_Raw_Wb = 0.0f;
    Measured_Psi50_Comp_Wb = 0.0f;
    Measured_Psi_Avg_Wb = 0.0f;
}

void App_Measure_Fsm_Step(void)
{
    App_Foc_Shared_Data_t *Data = App_Foc_Get_Shared_Data();

    if (Current_Fsm_State != Measure_State_Fault_Stop &&
        Current_Fsm_State != Measure_State_Idle_Done) {
        if (Check_Core1_Fault(Data)) {
            return;
        }
    }

    switch (Current_Fsm_State) {
    case Measure_State_Boot_Init: {
        // Install interrupt-driven UART0 TX ring buffer first to prevent APB polling corruption
        Hal_Uart_Console_Init();

        uint32_t Flash_Size_Mb = Hal_Board_Get_Flash_Size_Mb();
        ESP_LOGI(Log_Tag, "================================================================");
        ESP_LOGI(Log_Tag, "Dengfoc-V4 (M0) 2208 全自动参数实测 (节点 6 终版)");
        ESP_LOGI(Log_Tag, "流程: Vbus/零漂 -> [1/4]Rs/Vdt -> [2/4]Ls -> [3/4]psi_f -> [4/4]极对数");
        ESP_LOGI(Log_Tag, "FSM=Core%d | FOC=Core1 | CPU=%d MHz | RTOS=%d Hz | Flash=%lu MB",
                 xPortGetCoreID(),
                 CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
                 configTICK_RATE_HZ,
                 (unsigned long)Flash_Size_Mb);
        ESP_LOGI(Log_Tag, "================================================================");

        Hal_Board_Gpio_Init();

        // Reserve M0_IN1/2/3 on Core 1 and force LOW BEFORE M_EN is ever enabled (zero GPIO warnings)
        Data->Request_Core1_Init_Peripherals = true;
        while (!Data->Core1_Peripherals_Ready) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }

        Hal_Adc_Calibration_Info_t Adc_Info = {0};
        Hal_Adc_Sense_Init(&Adc_Info);
        Data->Adc_Slope_Mv_Per_Lsb = Adc_Info.Adc_Slope_Mv_Per_Lsb;
        Data->Adc_Offset_Mv = Adc_Info.Adc_Offset_Mv;

        ESP_LOGI(Log_Tag, "ADC1 校准(%s): k=%.4f mV/LSB, b=%.1f mV | 预读 CS1=%d/%d CS2=%d/%d",
                 Adc_Info.Adc1_Cali_Valid ? "eFuse" : "近似",
                 Adc_Info.Adc_Slope_Mv_Per_Lsb,
                 Adc_Info.Adc_Offset_Mv,
                 Adc_Info.Oneshot_Check_A, Adc_Info.Fast_Check_A,
                 Adc_Info.Oneshot_Check_B, Adc_Info.Fast_Check_B);

        Current_Fsm_State = Measure_State_Check_Vbus;
        break;
    }

    case Measure_State_Check_Vbus: {
        int Raw_Avg = 0;
        int Mv_Avg = 0;
        float Vbus_Volt = Hal_Adc_Read_Vbus_Volt(&Raw_Avg, &Mv_Avg);
        Data->Vbus_Volt = Vbus_Volt;

        ESP_LOGI(Log_Tag, "母线电压检测: raw=%d, pin=%d mV -> Vbus=%.2f V", Raw_Avg, Mv_Avg, Vbus_Volt);
        if (Vbus_Volt >= VBUS_MIN_VOLT && Vbus_Volt <= VBUS_MAX_VOLT) {
            Current_Fsm_State = Measure_State_Enable_Driver;
        } else {
            Hal_Board_Set_Driver_Enable(false);
            ESP_LOGE(Log_Tag, "Vbus=%.2f V 超出 %.1f-%.1f V 安全范围! 保持 M_EN=0，2 s 后自动复检...",
                     Vbus_Volt, VBUS_MIN_VOLT, VBUS_MAX_VOLT);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        break;
    }

    case Measure_State_Enable_Driver:
        Hal_Board_Set_Driver_Enable(true);
        ESP_LOGI(Log_Tag, "M_EN 已拉高 (LED5 亮起)，等待 20 ms 使 10 V 驱动电源稳定...");
        vTaskDelay(pdMS_TO_TICKS(20));
        Current_Fsm_State = Measure_State_Calibrate_Zero;
        break;

    case Measure_State_Calibrate_Zero:
        Run_Zero_Drift_Calibration(Data);
        Current_Fsm_State = Measure_State_Start_Core1_Timer;
        break;

    case Measure_State_Start_Core1_Timer:
        Data->Request_Core1_Start_Timer = true;
        while (!Data->Core1_Timer_Running) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        vTaskDelay(pdMS_TO_TICKS(10));

        // Release PWM outputs at zero voltage vector first
        Data->Current_Sense_Sign = 1.0f;
        Data->Elec_Angle_Rad = 0.0f;
        Data->Cmd_Vd_Volt = 0.0f;
        Data->Cmd_Vq_Volt = 0.0f;
        Data->Cmd_We_Rad_Per_Sec = 0.0f;
        Data->Control_Mode = Foc_Mode_Hold_Vd;
        Data->Pwm_Output_Enabled = true;
        Hal_Mcpwm_Set_Output_Enable(true);

        if (!Delay_Ms_Or_Fault(Data, 50)) {
            break;
        }
        App_Foc_Reset_Telemetry_Window();
        Current_Fsm_State = Measure_State_Rs_Soft_Probe;
        break;

    case Measure_State_Rs_Soft_Probe: {
        ESP_LOGI(Log_Tag, "---- [1/4] 阶段 A: 低电压安全软探针 (防低阻电机过流) ----");
        const float Probe_Levels[4] = {0.25f, 0.50f, 1.00f, 2.00f};
        bool Low_R_Detected = false;

        for (int Index = 0; Index < 4; Index++) {
            float Probe_V = Probe_Levels[Index];
            Data->Cmd_Vd_Volt = Probe_V;
            Data->Cmd_Vq_Volt = 0.0f;

            if (!Delay_Ms_Or_Fault(Data, 150)) {
                return;
            }
            App_Steady_Avg_Result_t Probe_Avg = {0};
            if (!App_Foc_Run_Steady_Avg_Blocking(AVG_PROBE_TICKS, &Probe_Avg)) {
                return;
            }

            float Abs_Id = fabsf(Probe_Avg.Id_Amp);
            ESP_LOGI(Log_Tag, "软探针 Vd=%.2f V -> Ia=%+.3f A, Ib=%+.3f A, Id=%+.3f A, Iq=%+.3f A",
                     Probe_V, Probe_Avg.Ia_Amp, Probe_Avg.Ib_Amp, Probe_Avg.Id_Amp, Probe_Avg.Iq_Amp);

            if (Abs_Id >= RS_PROBE_TARGET_AMP) {
                Rs_Vd1_Volt = Probe_V;
                float Est_Rs = Probe_V / Abs_Id;
                if (Probe_V < V_RS_DEFAULT_STEP1) {
                    // Low-resistance motor detected: pick safe Vd2 targeting ~0.50-0.85 A
                    float Safe_Step = Clamp_Float_Local(0.35f * Est_Rs, 0.25f, Probe_V);
                    Rs_Vd2_Volt = Clamp_Float_Local(Rs_Vd1_Volt + Safe_Step, Rs_Vd1_Volt + 0.25f, V_RS_DEFAULT_STEP2);
                    Low_R_Detected = true;
                } else {
                    // Standard high-R 2208 gimbal motor (or medium-R): cap Vd2 so Id2 <= ~0.9 A
                    float Max_Safe_Vd2 = Clamp_Float_Local(0.85f * Est_Rs, 2.5f, V_RS_DEFAULT_STEP2);
                    Rs_Vd2_Volt = (Max_Safe_Vd2 < V_RS_DEFAULT_STEP2) ? Max_Safe_Vd2 : V_RS_DEFAULT_STEP2;
                }
                break;
            }
        }

        if (!Low_R_Detected && Rs_Vd1_Volt == V_RS_DEFAULT_STEP1) {
            // If loop completed without hitting 0.15 A, use standard spec 2.0 V / 4.0 V
            Rs_Vd1_Volt = V_RS_DEFAULT_STEP1;
            Rs_Vd2_Volt = V_RS_DEFAULT_STEP2;
        }

        // Brief zero-voltage pause before formal Point 1 measurement
        Data->Cmd_Vd_Volt = 0.0f;
        ESP_LOGI(Log_Tag, "选定两点法激励电压: Vd1=%.2f V, Vd2=%.2f V (%s)",
                 Rs_Vd1_Volt, Rs_Vd2_Volt, Low_R_Detected ? "低阻自适应保护档" : "云台 2208 标准档");
        if (!Delay_Ms_Or_Fault(Data, 80)) {
            break;
        }
        Current_Fsm_State = Measure_State_Rs_Point1;
        break;
    }

    case Measure_State_Rs_Point1:
        ESP_LOGI(Log_Tag, "---- [1/4] 阶段 B: 两点法测 Rs & Vdt ----");
        Data->Cmd_Vd_Volt = Rs_Vd1_Volt;
        Data->Cmd_Vq_Volt = 0.0f;
        if (!Delay_Ms_Or_Fault(Data, 300)) {
            break;
        }
        if (!App_Foc_Run_Steady_Avg_Blocking(AVG_WINDOW_TICKS, &Rs_Point1_Avg)) {
            break;
        }

        if (Rs_Point1_Avg.Id_Amp < -0.02f) {
            Data->Current_Sense_Sign = -1.0f;
            Rs_Point1_Avg.Ia_Amp = -Rs_Point1_Avg.Ia_Amp;
            Rs_Point1_Avg.Ib_Amp = -Rs_Point1_Avg.Ib_Amp;
            Rs_Point1_Avg.Id_Amp = -Rs_Point1_Avg.Id_Amp;
            Rs_Point1_Avg.Iq_Amp = -Rs_Point1_Avg.Iq_Amp;
            ESP_LOGW(Log_Tag, "检测到电流极性反向，已自动将 Current_Sense_Sign 设为 -1.0f");
        }

        {
            float Ratio_Ib_Ia = (fabsf(Rs_Point1_Avg.Ia_Amp) > 0.03f)
                                ? (Rs_Point1_Avg.Ib_Amp / Rs_Point1_Avg.Ia_Amp)
                                : 0.0f;
            ESP_LOGI(Log_Tag, "Vd1=%.2f V: Ia=%+.3f A, Ib=%+.3f A (Ib/Ia=%.2f, 理论-0.50), Id1=%+.3f A, Iq1=%+.3f A",
                     Rs_Vd1_Volt,
                     Rs_Point1_Avg.Ia_Amp, Rs_Point1_Avg.Ib_Amp, Ratio_Ib_Ia,
                     Rs_Point1_Avg.Id_Amp, Rs_Point1_Avg.Iq_Amp);
            if (fabsf(Rs_Point1_Avg.Ia_Amp) > 0.05f && (Rs_Point1_Avg.Ib_Amp * Rs_Point1_Avg.Ia_Amp > 0.0f)) {
                ESP_LOGW(Log_Tag, "警告: Ib 与 Ia 同号，请核对 CS1/CS2 与 M0_OUT1/OUT2 相序对应!");
            }
        }

        Current_Fsm_State = Measure_State_Rs_Point2;
        break;

    case Measure_State_Rs_Point2: {
        Data->Cmd_Vd_Volt = Rs_Vd2_Volt;
        Data->Cmd_Vq_Volt = 0.0f;
        if (!Delay_Ms_Or_Fault(Data, 300)) {
            break;
        }
        if (!App_Foc_Run_Steady_Avg_Blocking(AVG_WINDOW_TICKS, &Rs_Point2_Avg)) {
            break;
        }

        // Immediately zero voltage once Point 2 average is captured
        Data->Cmd_Vd_Volt = 0.0f;

        float Ratio_Ib_Ia = (fabsf(Rs_Point2_Avg.Ia_Amp) > 0.03f)
                            ? (Rs_Point2_Avg.Ib_Amp / Rs_Point2_Avg.Ia_Amp)
                            : 0.0f;
        ESP_LOGI(Log_Tag, "Vd2=%.2f V: Ia=%+.3f A, Ib=%+.3f A (Ib/Ia=%.2f), Id2=%+.3f A, Iq2=%+.3f A",
                 Rs_Vd2_Volt,
                 Rs_Point2_Avg.Ia_Amp, Rs_Point2_Avg.Ib_Amp, Ratio_Ib_Ia,
                 Rs_Point2_Avg.Id_Amp, Rs_Point2_Avg.Iq_Amp);

        float Delta_Id = Rs_Point2_Avg.Id_Amp - Rs_Point1_Avg.Id_Amp;
        if (Delta_Id < RS_MIN_DELTA_I_AMP) {
            Transition_To_Fault("电流增量过小 (<0.03 A)，请检查 M0 三相电机线是否接牢");
            break;
        }

        Measured_Rs_Ohm = (Rs_Vd2_Volt - Rs_Vd1_Volt) / Delta_Id;
        Measured_Vdt_Volt = Rs_Vd1_Volt - Measured_Rs_Ohm * Rs_Point1_Avg.Id_Amp;

        ESP_LOGI(Log_Tag, "步骤 1 结果: I_SENSE_SIGN=%.1ff | Rs=%.3f Ohm | Vdt=%.3f V",
                 Data->Current_Sense_Sign, Measured_Rs_Ohm, Measured_Vdt_Volt);

        Current_Fsm_State = Measure_State_Ls_Step_Measure;
        break;
    }

    case Measure_State_Ls_Step_Measure: {
        float Step_Volt = Rs_Vd2_Volt;
        ESP_LOGI(Log_Tag, "---- [2/4] 8 次相位锁定阶跃响应测 Ls (阶跃幅值 Vd=%.2f V, 128 拍=8.0 ms) ----", Step_Volt);

        for (int Index = 0; Index < LS_SAMPLE_COUNT; Index++) {
            Data->Ls_Capture_Acc[Index] = 0.0f;
        }
        Data->Ls_Step_Target_Volt = Step_Volt;

        for (int Trial = 0; Trial < LS_TRIAL_COUNT; Trial++) {
            Data->Cmd_Vd_Volt = 0.0f;
            Data->Cmd_Vq_Volt = 0.0f;
            Data->Control_Mode = Foc_Mode_Hold_Vd;
            if (!Delay_Ms_Or_Fault(Data, 60)) {
                return;
            }

            Data->Ls_Capture_Done = false;
            Data->Ls_Trial_Arm = true;

            while (!Data->Ls_Capture_Done) {
                if (Data->Fault_Active) {
                    return;
                }
                vTaskDelay(pdMS_TO_TICKS(2));
            }
        }

        for (int Index = 0; Index < LS_SAMPLE_COUNT; Index++) {
            Data->Ls_Capture_Acc[Index] /= (float)LS_TRIAL_COUNT;
        }

        float Current_I0 = Data->Ls_Capture_Acc[0];
        float Current_Iss = 0.0f;
        for (int Index = 96; Index < LS_SAMPLE_COUNT; Index++) {
            Current_Iss += Data->Ls_Capture_Acc[Index];
        }
        Current_Iss /= 32.0f;

        printf("前 20 拍阶跃电流 Id(A): ");
        for (int Index = 0; Index < 20; Index++) {
            printf("%.3f%s", Data->Ls_Capture_Acc[Index], (Index == 19) ? "\n" : ", ");
        }
        fflush(stdout);

        float Span_Amp = Current_Iss - Current_I0;
        float Fit_Ls_Henry = 0.0f;
        int Fit_Point_Count = 0;
        double Fit_Tau_Ms = 0.0;

        if (Span_Amp > 0.05f) {
            double Sum_T = 0.0;
            double Sum_Y = 0.0;
            double Sum_TT = 0.0;
            double Sum_TY = 0.0;
            bool Entered_Rise = false;

            for (int Index = 0; Index < 90; Index++) {
                float Frac = (Data->Ls_Capture_Acc[Index] - Current_I0) / Span_Amp;
                if (Frac >= 0.15f && Frac <= 0.88f) {
                    Entered_Rise = true;
                    double Time_Sec = (double)Index * (double)PWM_TS_SEC;
                    double Log_Val = log((double)(1.0f - Frac));
                    Sum_T += Time_Sec;
                    Sum_Y += Log_Val;
                    Sum_TT += Time_Sec * Time_Sec;
                    Sum_TY += Time_Sec * Log_Val;
                    Fit_Point_Count++;
                } else if (Entered_Rise && Frac > 0.88f) {
                    break;
                }
            }

            double Denom = (double)Fit_Point_Count * Sum_TT - Sum_T * Sum_T;
            if (Fit_Point_Count >= 2 && Denom > 1e-18) {
                double Slope = ((double)Fit_Point_Count * Sum_TY - Sum_T * Sum_Y) / Denom;
                if (Slope < -1.0) {
                    Fit_Tau_Ms = (1.0 / (-Slope)) * 1000.0;
                    Fit_Ls_Henry = (float)((double)Measured_Rs_Ohm / (-Slope));
                }
            }
        }

        if (Fit_Ls_Henry > 0.0f) {
            Measured_Ls_Henry = Fit_Ls_Henry;
            ESP_LOGI(Log_Tag, "步骤 2 结果: Ls = %.3f mH (tau=%.3f ms, 拟合点数=%d, I0=%.3f A, Iss=%.3f A)",
                     Measured_Ls_Henry * 1000.0f, Fit_Tau_Ms, Fit_Point_Count, Current_I0, Current_Iss);
        } else {
            Measured_Ls_Henry = LS_FALLBACK_HENRIES;
            ESP_LOGW(Log_Tag, "有效上升沿点数不足 (n=%d, I0=%.3f A, Iss=%.3f A)，暂按 %.2f mH 处理",
                     Fit_Point_Count, Current_I0, Current_Iss, Measured_Ls_Henry * 1000.0f);
        }

        Data->Cmd_We_Rad_Per_Sec = 0.0f;
        Current_Fsm_State = Measure_State_Flux_30Hz;
        break;
    }

    case Measure_State_Flux_30Hz:
        ESP_LOGI(Log_Tag, "---- [3/4] 旋转模长法测永磁磁链 psi_f (30 Hz / 50 Hz) ----");
        if (!Measure_Flux_At_Freq(Data, FE_PSI_POINT1_HZ, V_PSI_30HZ_VOLT,
                                  &Measured_Psi30_Raw_Wb, &Measured_Psi30_Comp_Wb)) {
            break;
        }
        Current_Fsm_State = Measure_State_Flux_50Hz;
        break;

    case Measure_State_Flux_50Hz: {
        if (!Measure_Flux_At_Freq(Data, FE_PSI_POINT2_HZ, V_PSI_50HZ_VOLT,
                                  &Measured_Psi50_Raw_Wb, &Measured_Psi50_Comp_Wb)) {
            break;
        }

        Measured_Psi_Avg_Wb = 0.5f * (Measured_Psi30_Comp_Wb + Measured_Psi50_Comp_Wb);
        float Diff_Pct = (Measured_Psi_Avg_Wb > 1e-6f)
                         ? (fabsf(Measured_Psi30_Comp_Wb - Measured_Psi50_Comp_Wb) / Measured_Psi_Avg_Wb * 100.0f)
                         : 999.0f;

        ESP_LOGI(Log_Tag, "步骤 3 结果: 建议 psi_f = %.5f Wb (%.3f mWb, 30/50 Hz 差异 %.1f%%)",
                 Measured_Psi_Avg_Wb, Measured_Psi_Avg_Wb * 1000.0f, Diff_Pct);

        // Brief coast-down before slow pole-pair stepping alignment
        Data->Cmd_Vd_Volt = 0.0f;
        Data->Cmd_Vq_Volt = 0.0f;
        Data->Cmd_We_Rad_Per_Sec = 0.0f;
        Data->Control_Mode = Foc_Mode_Hold_Vd;
        if (!Delay_Ms_Or_Fault(Data, 500)) {
            break;
        }
        Current_Fsm_State = Measure_State_Pole_Pair_Check;
        break;
    }

    case Measure_State_Pole_Pair_Check:
        ESP_LOGI(Log_Tag, "---- [4/4] 极对数辅助核对 (请在外壳做标记，观察回正时的序号) ----");
        Data->Control_Mode = Foc_Mode_Hold_Vd;
        Data->Cmd_We_Rad_Per_Sec = 0.0f;
        Data->Elec_Angle_Rad = 0.0f;
        Data->Cmd_Vd_Volt = V_PP_ALIGN_VOLT;
        Data->Cmd_Vq_Volt = 0.0f;
        if (!Delay_Ms_Or_Fault(Data, 2500)) {
            break;
        }

        ESP_LOGI(Log_Tag, "开始缓慢步进 %d 个电周期，请观察转子回到标记起点时打印的序号...", PP_TEST_ELEC_CYCLES);
        for (int Cycle = 1; Cycle <= PP_TEST_ELEC_CYCLES; Cycle++) {
            for (int Step = 1; Step <= PP_SUB_STEPS_PER_CYCLE; Step++) {
                if (Data->Fault_Active) {
                    return;
                }
                float Next_Angle = MATH_TWO_PI_F * ((float)Step / (float)PP_SUB_STEPS_PER_CYCLE);
                Data->Elec_Angle_Rad = (Next_Angle >= MATH_TWO_PI_F) ? 0.0f : Next_Angle;
                vTaskDelay(pdMS_TO_TICKS(15));
            }
            ESP_LOGI(Log_Tag, "完成第 %d / %d 个电周期", Cycle, PP_TEST_ELEC_CYCLES);
            if (!Delay_Ms_Or_Fault(Data, 500)) {
                return;
            }
        }

        Current_Fsm_State = Measure_State_Safe_Shutdown;
        break;

    case Measure_State_Safe_Shutdown: {
        Data->Control_Mode = Foc_Mode_Idle;
        Data->Cmd_Vd_Volt = 0.0f;
        Data->Cmd_Vq_Volt = 0.0f;
        Data->Cmd_We_Rad_Per_Sec = 0.0f;
        Data->Pwm_Output_Enabled = false;
        Hal_Mcpwm_Set_Output_Enable(false);
        Data->Request_Core1_Stop_Timer = true;
        Hal_Board_Set_Driver_Enable(false);

        App_Foc_Telemetry_t Telemetry = {0};
        App_Foc_Read_Telemetry_And_Reset_Window(&Telemetry);
        float Safe_Vdt_Volt = (Measured_Vdt_Volt > 0.0f) ? Measured_Vdt_Volt : 0.0f;

        ESP_LOGI(Log_Tag, "全流程完成，已安全封波、停止 MCPWM 并关闭 M_EN (LED5 熄灭)。");
        ESP_LOGI(Log_Tag, "实时链路统计: Overrun=%lu | ISR=%.1f/%.1f us | Total=%.1f/%.1f us",
                 (unsigned long)Telemetry.Overrun_Count,
                 Telemetry.Isr_Avg_Us, Telemetry.Isr_Max_Us,
                 Telemetry.Loop_Avg_Us, Telemetry.Loop_Max_Us);

        printf("\n===== 可直接复制到无感 FOC 工程的实测参数 =====\n");
        printf("#define I_SENSE_SIGN     %.1ff\n", Data->Current_Sense_Sign);
        printf("#define MOTOR_RS_OHM     %.3ff\n", Measured_Rs_Ohm);
        printf("#define MOTOR_LS_H       %.6ff   // %.3f mH\n", Measured_Ls_Henry, Measured_Ls_Henry * 1000.0f);
        printf("#define MOTOR_FLUX_WB    %.6ff   // %.3f mWb\n", Measured_Psi_Avg_Wb, Measured_Psi_Avg_Wb * 1000.0f);
        printf("#define INV_VDT_VOLT     %.3ff   // 死区等效压降初值\n", Safe_Vdt_Volt);
        printf("#define MOTOR_POLE_PAIRS %d       // 请按步骤 4 目视核对结果确认\n", PP_TEST_ELEC_CYCLES);
        printf("===============================================\n");
        fflush(stdout);

        Current_Fsm_State = Measure_State_Idle_Done;
        break;
    }

    case Measure_State_Fault_Stop:
        Data->Control_Mode = Foc_Mode_Idle;
        Data->Cmd_Vd_Volt = 0.0f;
        Data->Cmd_Vq_Volt = 0.0f;
        Data->Pwm_Output_Enabled = false;
        Hal_Mcpwm_Force_Shutdown_Low();
        Data->Request_Core1_Stop_Timer = true;
        Hal_Board_Set_Driver_Enable(false);

        ESP_LOGE(Log_Tag, "================================================================");
        ESP_LOGE(Log_Tag, "故障封波停机: %s", Fault_Reason_Text);
        ESP_LOGE(Log_Tag, "故障瞬间电流: Ia=%+.3f A, Ib=%+.3f A, Ic=%+.3f A (M_EN 已强制拉低)",
                 Data->Fault_Ia_Amp, Data->Fault_Ib_Amp, Data->Fault_Ic_Amp);
        ESP_LOGE(Log_Tag, "================================================================");
        Current_Fsm_State = Measure_State_Idle_Done;
        break;

    case Measure_State_Idle_Done:
        vTaskDelay(pdMS_TO_TICKS(1000));
        break;

    default:
        Transition_To_Fault("FSM 非法状态异常");
        break;
    }
}
