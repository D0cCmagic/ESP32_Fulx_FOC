#include "app_system_fsm.h"
#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "hal_uart_console.h"
#include "hal_board_gpio.h"
#include "hal_adc_sense.h"
#include "hal_mcpwm_motor.h"
#include "app_foc_config.h"
#include "app_foc_controller.h"
#include "app_bode_sweep.h"
#include "app_serial_cmd.h"

// ESP_LOG tag for Core 0 application finite state machine
static const char *System_Log_Tag = "FOC_SYS";
// Current state of Core 0 top-level finite state machine
static System_Fsm_State_t Current_System_State = System_State_Boot_Init;
// Human-readable fault reason printed upon entering System_State_Fault_Latched
static const char *Fault_Reason_Message = "None";
// Tracks whether the one-shot fault banner has already been printed for the current latch
static bool Fault_Banner_Printed = false;
// Tracks whether 10 V driver rail M_EN is currently energized
static bool Driver_Power_Enabled = false;
// Tracks whether periodic 2 Hz telemetry printing is enabled
static bool Telemetry_Print_Enabled = false;
// Timestamp (us) of the last periodic telemetry printout
static int64_t Last_Telemetry_Print_Us = 0;
// Timestamp (us) of the last live 20 Hz Vbus ADC2 refresh on Core 0
static int64_t Last_Vbus_Poll_Us = 0;
// Last requested target speed per motor channel (remembered across stop/start)
static float Saved_Target_Rpm[MOTOR_CHANNEL_COUNT] = {DEFAULT_START_SPEED_RPM, DEFAULT_START_SPEED_RPM};
// Tracks whether each motor channel is currently enabled by the user
static bool Motor_Channel_Enabled[MOTOR_CHANNEL_COUNT] = {false, false};

// Convert System_Fsm_State_t enum to concise text label
static const char *Get_System_State_Name(System_Fsm_State_t State_Val)
{
    switch (State_Val) {
    case System_State_Boot_Init:            return "BOOT_INIT";
    case System_State_Check_Vbus:           return "CHECK_VBUS";
    case System_State_Calibrate_Zero:       return "CALIBRATE_ZERO";
    case System_State_Start_Core1_Timers:   return "START_TIMERS";
    case System_State_Standby_Idle:         return "STANDBY_IDLE";
    case System_State_Running_Active:       return "RUNNING_ACTIVE";
    case System_State_Safe_Shutdown:        return "SAFE_SHUTDOWN";
    case System_State_Fault_Latched:        return "FAULT_LATCHED";
    default:                                return "UNKNOWN";
    }
}

// Convert Motor_Control_Mode_t & hybrid I/F sub-state enum to concise text label
static const char *Get_Motor_Mode_Name(Motor_Control_Mode_t Mode_Val,
                                       bool Aligning,
                                       Hybrid_Speed_Substate_t Hybrid_State)
{
    if (Aligning) {
        return "ALIGN";
    }
    switch (Mode_Val) {
    case Motor_Mode_Disabled:               return "OFF";
    case Motor_Mode_Current_Fixed_Angle:    return "CUR_FIX";
    case Motor_Mode_Voltage_Open_Spin:      return "V_SPIN";
    case Motor_Mode_Align_Init_Observer:    return "ALIGN";
    case Motor_Mode_Sensorless_Torque:      return "SL_IQ";
    case Motor_Mode_Sensorless_Speed:
        if (Hybrid_State == Hybrid_Substate_If_Run) {
            return "IF_RUN";
        }
        if (Hybrid_State == Hybrid_Substate_Blend_To_Obs ||
            Hybrid_State == Hybrid_Substate_Blend_To_If) {
            return "IF_BLD";
        }
        return "SL_SPD";
    default:                                return "UNK";
    }
}

// Clamp commanded non-zero speed into safe sensorless operating window [+/-30, +/-1000 RPM]
static float Sanitize_Command_Speed_Rpm(float Raw_Rpm)
{
    if (fabsf(Raw_Rpm) < 1.0f) {
        return 0.0f;
    }
    float Sign = (Raw_Rpm >= 0.0f) ? 1.0f : -1.0f;
    float Mag = fabsf(Raw_Rpm);
    if (Mag < SPEED_MIN_TARGET_RPM) {
        Mag = SPEED_MIN_TARGET_RPM;
    } else if (Mag > SPEED_MAX_TARGET_RPM) {
        Mag = SPEED_MAX_TARGET_RPM;
    }
    return Sign * Mag;
}

// Transition Core 0 FSM into latched fault state with diagnostic message
static void Enter_System_Fault(const char *Reason_Text)
{
    Fault_Reason_Message = Reason_Text;
    Fault_Banner_Printed = false;
    Current_System_State = System_State_Fault_Latched;
}

// Poll Core 1 fault flag and latch Core 0 FSM fault immediately if triggered
static bool Poll_Core1_Fault(const App_Dual_Foc_Shared_t *Ctx)
{
    if (!Ctx->Fault_Active) {
        return false;
    }
    if (Ctx->Fault_Code == Fault_Code_Isr_Emergency_Ocp) {
        Enter_System_Fault("ISR 整型硬件级快保护触发过流 (>1.5 A 连续 3 拍)");
    } else if (Ctx->Fault_Code == Fault_Code_Task_Software_Ocp) {
        Enter_System_Fault("Core 1 实时任务浮点过流保护触发 (>1.5 A 连续 3 拍)");
    } else if (Ctx->Fault_Code == Fault_Code_Motor_Stall) {
        Enter_System_Fault("检测到电机堵转/失步，已双路封波停机");
    } else {
        Enter_System_Fault("未知实时故障");
    }
    return true;
}

// Calibrate static zero-current offsets across all 4 INA240 channels (M0 & M1)
static void Calibrate_All_Four_Current_Channels(App_Dual_Foc_Shared_t *Ctx)
{
    int64_t Sum_A[MOTOR_CHANNEL_COUNT] = {0, 0};
    int64_t Sum_B[MOTOR_CHANNEL_COUNT] = {0, 0};
    int32_t Min_A[MOTOR_CHANNEL_COUNT] = {4095, 4095};
    int32_t Max_A[MOTOR_CHANNEL_COUNT] = {0, 0};
    int32_t Min_B[MOTOR_CHANNEL_COUNT] = {4095, 4095};
    int32_t Max_B[MOTOR_CHANNEL_COUNT] = {0, 0};

    for (int Sample_Idx = 0; Sample_Idx < ZERO_CAL_SAMPLE_COUNT; Sample_Idx++) {
        int32_t M0_A = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M0_CS1);
        int32_t M0_B = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M0_CS2);
        int32_t M1_A = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M1_CS1);
        int32_t M1_B = Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M1_CS2);

        Sum_A[MOTOR_ID_0] += M0_A;
        Sum_B[MOTOR_ID_0] += M0_B;
        Sum_A[MOTOR_ID_1] += M1_A;
        Sum_B[MOTOR_ID_1] += M1_B;

        if (M0_A < Min_A[0]) Min_A[0] = M0_A;
        if (M0_A > Max_A[0]) Max_A[0] = M0_A;
        if (M0_B < Min_B[0]) Min_B[0] = M0_B;
        if (M0_B > Max_B[0]) Max_B[0] = M0_B;
        if (M1_A < Min_A[1]) Min_A[1] = M1_A;
        if (M1_A > Max_A[1]) Max_A[1] = M1_A;
        if (M1_B < Min_B[1]) Min_B[1] = M1_B;
        if (M1_B > Max_B[1]) Max_B[1] = M1_B;
        esp_rom_delay_us(20);
    }

    int32_t Ocp_Raw_Delta = (int32_t)((CURRENT_OCP_LIMIT_AMP * CURRENT_SENSE_MV_PER_A)
                                      / Ctx->Adc_Slope_Mv_Per_Lsb + 0.5f);

    for (uint8_t Motor_Id = 0; Motor_Id < MOTOR_CHANNEL_COUNT; Motor_Id++) {
        Ctx->Zero_Raw_A[Motor_Id] = (float)Sum_A[Motor_Id] / (float)ZERO_CAL_SAMPLE_COUNT;
        Ctx->Zero_Raw_B[Motor_Id] = (float)Sum_B[Motor_Id] / (float)ZERO_CAL_SAMPLE_COUNT;

        int32_t Zero_Int_A = (int32_t)(Ctx->Zero_Raw_A[Motor_Id] + 0.5f);
        int32_t Zero_Int_B = (int32_t)(Ctx->Zero_Raw_B[Motor_Id] + 0.5f);
        Hal_Mcpwm_Config_Isr_Ocp_Raw(Motor_Id, Zero_Int_A, Zero_Int_B, Ocp_Raw_Delta);

        float Zero_Mv_A = Ctx->Adc_Slope_Mv_Per_Lsb * Ctx->Zero_Raw_A[Motor_Id] + Ctx->Adc_Offset_Mv;
        float Zero_Mv_B = Ctx->Adc_Slope_Mv_Per_Lsb * Ctx->Zero_Raw_B[Motor_Id] + Ctx->Adc_Offset_Mv;
        ESP_LOGI(System_Log_Tag,
                 "M%u 零漂校准 (%d点): CS1=%.1f (%.1f mV, p-p=%ld) | CS2=%.1f (%.1f mV, p-p=%ld) | OCP=+/-%ld LSB",
                 Motor_Id, ZERO_CAL_SAMPLE_COUNT,
                 Ctx->Zero_Raw_A[Motor_Id], Zero_Mv_A, (long)(Max_A[Motor_Id] - Min_A[Motor_Id]),
                 Ctx->Zero_Raw_B[Motor_Id], Zero_Mv_B, (long)(Max_B[Motor_Id] - Min_B[Motor_Id]),
                 (long)Ocp_Raw_Delta);
    }
}

// Energize 10 V driver rail (after Vbus check) and start Core 1 16 kHz interleaved timers
static bool Ensure_Power_Stage_And_Timers_Active(App_Dual_Foc_Shared_t *Ctx)
{
    if (!Driver_Power_Enabled) {
        int Raw_Avg = 0;
        int Mv_Avg = 0;
        float Vbus_Now = Hal_Adc_Read_Vbus_Volt(&Raw_Avg, &Mv_Avg);
        Ctx->Vbus_Volt = Vbus_Now;
        if (Vbus_Now < VBUS_MIN_SAFE_VOLT || Vbus_Now > VBUS_MAX_SAFE_VOLT) {
            ESP_LOGE(System_Log_Tag, "拒绝启动: Vbus=%.2f V 超出 %.1f-%.1f V 安全窗口!",
                     Vbus_Now, VBUS_MIN_SAFE_VOLT, VBUS_MAX_SAFE_VOLT);
            return false;
        }
        Hal_Board_Set_Driver_Enable(true);
        Driver_Power_Enabled = true;
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    if (!Ctx->Core1_Timers_Running) {
        Ctx->Request_Core1_Start_Timers = true;
        while (!Ctx->Core1_Timers_Running) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        App_Foc_Reset_Telemetry_Window();
    }
    return true;
}

// Print one-line dual-motor live telemetry snapshot
static void Print_Dual_Motor_Telemetry(const App_Dual_Foc_Shared_t *Ctx, bool Include_Header)
{
    System_Telemetry_t Snap = {0};
    App_Foc_Read_Telemetry_And_Reset(&Snap);

    if (Include_Header) {
        ESP_LOGI(System_Log_Tag,
                 "[STATUS] State=%s | Vbus=%.2f V | M_EN=%d | Overrun=%lu | ISR_Max=%.1f us | Loop=%.1f/%.1f us",
                 Get_System_State_Name(Current_System_State),
                 Ctx->Vbus_Volt,
                 Driver_Power_Enabled ? 1 : 0,
                 (unsigned long)Snap.Overrun_Count,
                 Snap.Isr_Max_Us, Snap.Loop_Avg_Us, Snap.Loop_Max_Us);
    }

    ESP_LOGI(System_Log_Tag,
             "[TELEM] M0(%s): RPM=%+6.1f/%+6.1f Iq=%+.3f Id=%+.3f Psi=%.2f | M1(%s): RPM=%+6.1f/%+6.1f Iq=%+.3f Id=%+.3f Psi=%.2f | Ov=%lu Loop=%.1f/%.1f us",
             Get_Motor_Mode_Name(Snap.Motors[0].Active_Mode, Snap.Motors[0].Align_In_Progress, Snap.Motors[0].Hybrid_State),
             Snap.Motors[0].Obs_Speed_Rpm,
             Motor_Channel_Enabled[0] ? Ctx->Motor_Cmd[0].Target_Speed_Rpm : 0.0f,
             Snap.Motors[0].Iq_Amp, Snap.Motors[0].Id_Amp,
             Snap.Motors[0].Obs_Flux_Mag_Wb * 1000.0f,
             Get_Motor_Mode_Name(Snap.Motors[1].Active_Mode, Snap.Motors[1].Align_In_Progress, Snap.Motors[1].Hybrid_State),
             Snap.Motors[1].Obs_Speed_Rpm,
             Motor_Channel_Enabled[1] ? Ctx->Motor_Cmd[1].Target_Speed_Rpm : 0.0f,
             Snap.Motors[1].Iq_Amp, Snap.Motors[1].Id_Amp,
             Snap.Motors[1].Obs_Flux_Mag_Wb * 1000.0f,
             (unsigned long)Snap.Overrun_Count,
             Snap.Loop_Avg_Us, Snap.Loop_Max_Us);
}

// Check if a command target selector applies to a given motor index
static bool Target_Matches_Motor(int8_t Target_Selector, uint8_t Motor_Id)
{
    return (Target_Selector == CMD_TARGET_MOTOR_ALL) ||
           ((Target_Selector == CMD_TARGET_MOTOR_0) && (Motor_Id == MOTOR_ID_0)) ||
           ((Target_Selector == CMD_TARGET_MOTOR_1) && (Motor_Id == MOTOR_ID_1));
}

// Execute one parsed serial command against Core 0 FSM and Core 1 motor mailboxes
static void Handle_Serial_Command(App_Dual_Foc_Shared_t *Ctx, const App_Serial_Cmd_t *Cmd)
{
    switch (Cmd->Cmd_Type) {
    case Serial_Cmd_Help:
        App_Serial_Cmd_Print_Help();
        break;

    case Serial_Cmd_Status:
        Print_Dual_Motor_Telemetry(Ctx, true);
        break;

    case Serial_Cmd_Toggle_Print:
        if (Cmd->Print_Mode_Arg < 0) {
            Telemetry_Print_Enabled = !Telemetry_Print_Enabled;
        } else {
            Telemetry_Print_Enabled = (Cmd->Print_Mode_Arg != 0);
        }
        Last_Telemetry_Print_Us = esp_timer_get_time();
        ESP_LOGI(System_Log_Tag, "周期遥测打印: %s", Telemetry_Print_Enabled ? "ON (2 Hz)" : "OFF");
        break;

    case Serial_Cmd_Reset_Fault:
        if (Current_System_State == System_State_Fault_Latched || Ctx->Fault_Active) {
            Ctx->Request_Core1_Clear_Fault = true;
            while (Ctx->Fault_Active) {
                vTaskDelay(pdMS_TO_TICKS(5));
            }
            Fault_Reason_Message = "None";
            Fault_Banner_Printed = false;
            Motor_Channel_Enabled[MOTOR_ID_0] = false;
            Motor_Channel_Enabled[MOTOR_ID_1] = false;
            Saved_Target_Rpm[MOTOR_ID_0] = DEFAULT_START_SPEED_RPM;
            Saved_Target_Rpm[MOTOR_ID_1] = DEFAULT_START_SPEED_RPM;
            Current_System_State = System_State_Standby_Idle;
            ESP_LOGI(System_Log_Tag, "故障锁存已清除，已回到安全待机 (M_EN=0，下次默认起动 %.0f RPM)。",
                     DEFAULT_START_SPEED_RPM);
        } else {
            ESP_LOGI(System_Log_Tag, "当前无故障锁存。");
        }
        break;

    case Serial_Cmd_Stop:
        if (App_Bode_Is_Active()) {
            App_Bode_Abort_Sweep("ABORT");
        }
        for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
            if (Target_Matches_Motor(Cmd->Target_Motor, Idx)) {
                Motor_Channel_Enabled[Idx] = false;
                Ctx->Motor_Cmd[Idx].Requested_Mode = Motor_Mode_Disabled;
                Ctx->Motor_Cmd[Idx].Output_Enable_Request = false;
                Ctx->Motor_Cmd[Idx].Target_Speed_Rpm = 0.0f;
            }
        }
        __sync_synchronize();
        if (!Motor_Channel_Enabled[MOTOR_ID_0] && !Motor_Channel_Enabled[MOTOR_ID_1]) {
            if (Current_System_State == System_State_Running_Active) {
                Current_System_State = System_State_Safe_Shutdown;
            } else {
                ESP_LOGI(System_Log_Tag, "双电机已处于停机待机状态 (M_EN=0)。");
            }
        } else {
            ESP_LOGI(System_Log_Tag, "已停止目标电机 (当前使能: M0=%d, M1=%d)",
                     Motor_Channel_Enabled[0] ? 1 : 0, Motor_Channel_Enabled[1] ? 1 : 0);
        }
        break;

    case Serial_Cmd_Start:
        if (Current_System_State == System_State_Fault_Latched) {
            ESP_LOGW(System_Log_Tag, "处于故障锁存状态，请先输入 reset 清除故障!");
            break;
        }
        if (App_Bode_Is_Active()) {
            App_Bode_Abort_Sweep("ABORT");
        }
        if (!Ensure_Power_Stage_And_Timers_Active(Ctx)) {
            break;
        }
        for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
            if (Target_Matches_Motor(Cmd->Target_Motor, Idx)) {
                float Start_Rpm = Sanitize_Command_Speed_Rpm(Saved_Target_Rpm[Idx]);
                if (fabsf(Start_Rpm) < SAFE_BARE_START_MIN_RPM) {
                    float Dir_Sign = (Start_Rpm < 0.0f) ? -1.0f : 1.0f;
                    Start_Rpm = Dir_Sign * DEFAULT_START_SPEED_RPM;
                }
                Saved_Target_Rpm[Idx] = Start_Rpm;
                Motor_Channel_Enabled[Idx] = true;
                Ctx->Motor_Cmd[Idx].Target_Speed_Rpm = Start_Rpm;
                Ctx->Motor_Cmd[Idx].Requested_Mode = Motor_Mode_Sensorless_Speed;
                Ctx->Motor_Cmd[Idx].Output_Enable_Request = true;
            }
        }
        __sync_synchronize();
        Current_System_State = System_State_Running_Active;
        Last_Telemetry_Print_Us = esp_timer_get_time();
        ESP_LOGI(System_Log_Tag, "已启动方案 A 直接无感双闭环 (M0=%s %.0f RPM, M1=%s %.0f RPM)",
                 Motor_Channel_Enabled[0] ? "ON" : "OFF",
                 Motor_Channel_Enabled[0] ? Ctx->Motor_Cmd[0].Target_Speed_Rpm : 0.0f,
                 Motor_Channel_Enabled[1] ? "ON" : "OFF",
                 Motor_Channel_Enabled[1] ? Ctx->Motor_Cmd[1].Target_Speed_Rpm : 0.0f);
        break;

    case Serial_Cmd_Set_Speed: {
        if (Current_System_State == System_State_Fault_Latched) {
            ESP_LOGW(System_Log_Tag, "处于故障锁存状态，请先输入 reset 清除故障!");
            break;
        }
        float Clean_Rpm = Sanitize_Command_Speed_Rpm(Cmd->Speed_Rpm_Arg);
        if (fabsf(Clean_Rpm) < 1.0f) {
            // Setting speed to 0 stops the targeted motor channel(s)
            App_Serial_Cmd_t Stop_Equivalent = {
                .Cmd_Type = Serial_Cmd_Stop,
                .Target_Motor = Cmd->Target_Motor,
            };
            Handle_Serial_Command(Ctx, &Stop_Equivalent);
            break;
        }

        if (App_Bode_Is_Active()) {
            App_Bode_Abort_Sweep("ABORT");
        }
        if (!Ensure_Power_Stage_And_Timers_Active(Ctx)) {
            break;
        }
        for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
            if (Target_Matches_Motor(Cmd->Target_Motor, Idx)) {
                Saved_Target_Rpm[Idx] = Clean_Rpm;
                Motor_Channel_Enabled[Idx] = true;
                Ctx->Motor_Cmd[Idx].Target_Speed_Rpm = Clean_Rpm;
                Ctx->Motor_Cmd[Idx].Requested_Mode = Motor_Mode_Sensorless_Speed;
                Ctx->Motor_Cmd[Idx].Output_Enable_Request = true;
            }
        }
        __sync_synchronize();
        Current_System_State = System_State_Running_Active;
        ESP_LOGI(System_Log_Tag, "已设置转速 (M0=%s %+.0f RPM, M1=%s %+.0f RPM)",
                 Motor_Channel_Enabled[0] ? "ON" : "OFF",
                 Motor_Channel_Enabled[0] ? Ctx->Motor_Cmd[0].Target_Speed_Rpm : 0.0f,
                 Motor_Channel_Enabled[1] ? "ON" : "OFF",
                 Motor_Channel_Enabled[1] ? Ctx->Motor_Cmd[1].Target_Speed_Rpm : 0.0f);
        break;
    }

    case Serial_Cmd_Bode_Start: {
        if (Current_System_State == System_State_Fault_Latched) {
            ESP_LOGW(System_Log_Tag, "处于故障锁存状态，请先输入 reset 清除故障!");
            break;
        }
        if (App_Bode_Is_Active()) {
            App_Bode_Abort_Sweep("RESTART");
        }
        if (!Ensure_Power_Stage_And_Timers_Active(Ctx)) {
            break;
        }
        Bode_Sweep_Type_t Sweep_Type = (Cmd->Bode_Type_Arg == 1U)
                                       ? Bode_Sweep_Current_Id
                                       : Bode_Sweep_Speed_Rpm;
        uint8_t Motor_Idx = (Cmd->Target_Motor == CMD_TARGET_MOTOR_1) ? MOTOR_ID_1 : MOTOR_ID_0;
        Motor_Channel_Enabled[MOTOR_ID_0] = (Motor_Idx == MOTOR_ID_0);
        Motor_Channel_Enabled[MOTOR_ID_1] = (Motor_Idx == MOTOR_ID_1);
        Telemetry_Print_Enabled = false;
        if (App_Bode_Start_Sweep(Sweep_Type, Motor_Idx, Ctx)) {
            Current_System_State = System_State_Running_Active;
            Last_Telemetry_Print_Us = esp_timer_get_time();
        }
        break;
    }

    case Serial_Cmd_Bode_Stop:
        if (App_Bode_Is_Active()) {
            App_Bode_Abort_Sweep("ABORT");
            Current_System_State = System_State_Safe_Shutdown;
        } else {
            ESP_LOGI(System_Log_Tag, "当前无正在运行的伯德图扫频。");
        }
        break;

    case Serial_Cmd_Invalid:
        ESP_LOGW(System_Log_Tag, "无效命令，输入 help 查看支持格式。");
        break;

    default:
        break;
    }
}

// Poll UART0 for a complete command line and dispatch it
static void Poll_And_Process_Serial_Input(App_Dual_Foc_Shared_t *Ctx)
{
    char Line_Buffer[SERIAL_CMD_MAX_LEN];
    if (Hal_Uart_Read_Line_Nonblocking(Line_Buffer, sizeof(Line_Buffer))) {
        App_Serial_Cmd_t Parsed_Cmd = {0};
        App_Serial_Cmd_Parse_Line(Line_Buffer, &Parsed_Cmd);
        if (Parsed_Cmd.Cmd_Type != Serial_Cmd_None) {
            Handle_Serial_Command(Ctx, &Parsed_Cmd);
        }
    }
}

// Initialize Core 0 top-level application FSM state
void App_System_Fsm_Init(void)
{
    Current_System_State = System_State_Boot_Init;
    Fault_Reason_Message = "None";
    Fault_Banner_Printed = false;
    Driver_Power_Enabled = false;
    Telemetry_Print_Enabled = false;
    Last_Telemetry_Print_Us = 0;
    Saved_Target_Rpm[MOTOR_ID_0] = DEFAULT_START_SPEED_RPM;
    Saved_Target_Rpm[MOTOR_ID_1] = DEFAULT_START_SPEED_RPM;
    Motor_Channel_Enabled[MOTOR_ID_0] = false;
    Motor_Channel_Enabled[MOTOR_ID_1] = false;
}

// Execute one iteration of Core 0 top-level application finite state machine
void App_System_Fsm_Step(void)
{
    App_Dual_Foc_Shared_t *Ctx = App_Foc_Get_Shared_Context();

    if (Current_System_State == System_State_Running_Active) {
        if (Poll_Core1_Fault(Ctx)) {
            return;
        }
    }

    switch (Current_System_State) {
    case System_State_Boot_Init: {
        Hal_Uart_Console_Init();
        uint32_t Flash_Mb = Hal_Board_Get_Flash_Size_Mb();

        ESP_LOGI(System_Log_Tag, "==================================================================");
        ESP_LOGI(System_Log_Tag, "Dengfoc-V4 双电机 (M0+M1) 无感 FOC 双闭环系统 (Ortega 非线性磁链观测器)");
        ESP_LOGI(System_Log_Tag, "FSM=Core%d | FOC=Core1 | CPU=%d MHz | RTOS=%d Hz | Flash=%lu MB",
                 xPortGetCoreID(), CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ,
                 configTICK_RATE_HZ, (unsigned long)Flash_Mb);
        ESP_LOGI(System_Log_Tag, "PWM=%u Hz 中心对齐 | 交错 FOC=%u Hz/路 | 参数 Rs=%.2f Ls=%.2fmH Psi=%.2fmWb PP=%d",
                 PWM_CARRIER_FREQ_HZ, FOC_CONTROL_FREQ_HZ,
                 MOTOR_RS_OHM, MOTOR_LS_HENRY * 1000.0f, MOTOR_FLUX_WB * 1000.0f, MOTOR_POLE_PAIRS);
        ESP_LOGI(System_Log_Tag, "==================================================================");

        Hal_Board_Gpio_Init();

        // Reserve all 6 PWM pins on Core 1 and force LOW before M_EN is ever enabled
        Ctx->Request_Core1_Init_Mcpwm = true;
        while (!Ctx->Core1_Mcpwm_Ready) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }

        Hal_Adc_Calibration_Info_t Adc_Info = {0};
        Hal_Adc_Sense_Init(&Adc_Info);
        Ctx->Adc_Slope_Mv_Per_Lsb = Adc_Info.Adc_Slope_Mv_Per_Lsb;
        Ctx->Adc_Offset_Mv = Adc_Info.Adc_Offset_Mv;

        ESP_LOGI(System_Log_Tag, "ADC1(%s): k=%.4f mV/LSB, b=%.1f mV | M0=%d/%d,%d/%d | M1=%d/%d,%d/%d",
                 Adc_Info.Adc1_Cali_Valid ? "eFuse" : "近似",
                 Adc_Info.Adc_Slope_Mv_Per_Lsb, Adc_Info.Adc_Offset_Mv,
                 Adc_Info.M0_Oneshot_A, Adc_Info.M0_Fast_A,
                 Adc_Info.M0_Oneshot_B, Adc_Info.M0_Fast_B,
                 Adc_Info.M1_Oneshot_A, Adc_Info.M1_Fast_A,
                 Adc_Info.M1_Oneshot_B, Adc_Info.M1_Fast_B);

        Current_System_State = System_State_Check_Vbus;
        break;
    }

    case System_State_Check_Vbus: {
        int Raw_Avg = 0;
        int Mv_Avg = 0;
        float Vbus_Volt = Hal_Adc_Read_Vbus_Volt(&Raw_Avg, &Mv_Avg);
        Ctx->Vbus_Volt = Vbus_Volt;
        ESP_LOGI(System_Log_Tag, "母线电压: raw=%d, pin=%d mV -> Vbus=%.2f V", Raw_Avg, Mv_Avg, Vbus_Volt);

        if (Vbus_Volt >= VBUS_MIN_SAFE_VOLT && Vbus_Volt <= VBUS_MAX_SAFE_VOLT) {
            Current_System_State = System_State_Calibrate_Zero;
        } else {
            Hal_Board_Set_Driver_Enable(false);
            Driver_Power_Enabled = false;
            ESP_LOGE(System_Log_Tag, "Vbus=%.2f V 超出 %.1f-%.1f V 窗口! 保持 M_EN=0，2 s 后重试...",
                     Vbus_Volt, VBUS_MIN_SAFE_VOLT, VBUS_MAX_SAFE_VOLT);
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        break;
    }

    case System_State_Calibrate_Zero:
        Hal_Board_Set_Driver_Enable(true);
        Driver_Power_Enabled = true;
        vTaskDelay(pdMS_TO_TICKS(20));
        Calibrate_All_Four_Current_Channels(Ctx);

        // Return to safe standby immediately after calibration (M_EN=0, never spin unattended at boot)
        Hal_Board_Set_Driver_Enable(false);
        Driver_Power_Enabled = false;
        ESP_LOGI(System_Log_Tag, "初始化与四路零漂校准完成，已进入安全待机 (M_EN=0)。");
        App_Serial_Cmd_Print_Help();
        Current_System_State = System_State_Standby_Idle;
        break;

    case System_State_Standby_Idle:
        Poll_And_Process_Serial_Input(Ctx);
        vTaskDelay(pdMS_TO_TICKS(FSM_ACTIVE_POLL_DELAY_MS));
        break;

    case System_State_Running_Active: {
        Poll_And_Process_Serial_Input(Ctx);
        if (App_Bode_Is_Active()) {
            if (App_Bode_Poll_And_Process(Ctx)) {
                Current_System_State = System_State_Safe_Shutdown;
                break;
            }
        }
        int64_t Now_Us = esp_timer_get_time();
        // Refresh Vbus at 5 Hz via EMA so sag under load & regen voltage spikes stay tracked
        if ((Now_Us - Last_Vbus_Poll_Us) >= ((int64_t)VBUS_LIVE_POLL_PERIOD_MS * 1000LL)) {
            Last_Vbus_Poll_Us = Now_Us;
            int Raw_Dummy = 0;
            int Mv_Dummy = 0;
            float Vbus_Sample = Hal_Adc_Read_Vbus_Volt(&Raw_Dummy, &Mv_Dummy);
            if (Vbus_Sample >= 6.0f && Vbus_Sample <= 18.0f) {
                Ctx->Vbus_Volt += VBUS_LIVE_EMA_ALPHA * (Vbus_Sample - Ctx->Vbus_Volt);
            }
        }
        if (Telemetry_Print_Enabled) {
            if ((Now_Us - Last_Telemetry_Print_Us) >= ((int64_t)TELEMETRY_PRINT_PERIOD_MS * 1000LL)) {
                Last_Telemetry_Print_Us = Now_Us;
                Print_Dual_Motor_Telemetry(Ctx, false);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(FSM_ACTIVE_POLL_DELAY_MS));
        break;
    }

    case System_State_Safe_Shutdown:
        for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
            Motor_Channel_Enabled[Idx] = false;
            Ctx->Motor_Cmd[Idx].Requested_Mode = Motor_Mode_Disabled;
            Ctx->Motor_Cmd[Idx].Output_Enable_Request = false;
            Ctx->Motor_Cmd[Idx].Target_Speed_Rpm = 0.0f;
        }
        __sync_synchronize();
        if (Ctx->Core1_Timers_Running) {
            Ctx->Request_Core1_Stop_Timers = true;
            while (Ctx->Core1_Timers_Running) {
                vTaskDelay(pdMS_TO_TICKS(2));
            }
        } else {
            Hal_Mcpwm_Force_All_Shutdown_Low();
        }
        Hal_Board_Set_Driver_Enable(false);
        Driver_Power_Enabled = false;
        ESP_LOGI(System_Log_Tag, "已安全封波 M0/M1、停止定时并拉低 M_EN=0，进入安全待机。");
        Current_System_State = System_State_Standby_Idle;
        break;

    case System_State_Fault_Latched:
        if (!Fault_Banner_Printed) {
            if (App_Bode_Is_Active()) {
                App_Bode_Abort_Sweep("FAULT");
            }
            for (uint8_t Idx = 0; Idx < MOTOR_CHANNEL_COUNT; Idx++) {
                Motor_Channel_Enabled[Idx] = false;
                Ctx->Motor_Cmd[Idx].Requested_Mode = Motor_Mode_Disabled;
                Ctx->Motor_Cmd[Idx].Output_Enable_Request = false;
                Ctx->Motor_Cmd[Idx].Target_Speed_Rpm = 0.0f;
            }
            __sync_synchronize();
            // Avoid concurrent Core 0/Core 1 register writes while Core 1 is still shutting down timers
            if (!Ctx->Core1_Timers_Running) {
                Hal_Mcpwm_Force_All_Shutdown_Low();
            }
            Hal_Board_Set_Driver_Enable(false);
            Driver_Power_Enabled = false;

            ESP_LOGE(System_Log_Tag, "==================================================================");
            ESP_LOGE(System_Log_Tag, "[FAULT] 双电机故障封波停机: %s (Fault_Motor=M%d)",
                     Fault_Reason_Message, (int)Ctx->Fault_Motor_Id);
            ESP_LOGE(System_Log_Tag, "[FAULT] 故障瞬间电流: Ia=%+.3f A, Ib=%+.3f A, Ic=%+.3f A | M_EN=0",
                     Ctx->Fault_Ia_Amp, Ctx->Fault_Ib_Amp, Ctx->Fault_Ic_Amp);
            ESP_LOGE(System_Log_Tag, "[FAULT] 排查异常后请输入 reset 清除故障锁存。");
            ESP_LOGE(System_Log_Tag, "==================================================================");
            Fault_Banner_Printed = true;
        }
        Poll_And_Process_Serial_Input(Ctx);
        vTaskDelay(pdMS_TO_TICKS(FSM_ACTIVE_POLL_DELAY_MS));
        break;

    default:
        Enter_System_Fault("Core 0 FSM 非法状态");
        break;
    }
}
