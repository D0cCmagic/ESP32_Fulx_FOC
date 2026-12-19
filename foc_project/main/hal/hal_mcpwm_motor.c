#include "hal_mcpwm_motor.h"
#include "hal_board_gpio.h"
#include "hal_adc_sense.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "driver/mcpwm_prelude.h"
#include "hal/mcpwm_ll.h"
#include "soc/mcpwm_struct.h"

// Shared DRAM state accessed inside the IRAM-safe 16 kHz TEZ ISR
typedef struct {
    TaskHandle_t Target_Task_Handle;                        // Core 1 real-time FOC task handle
    volatile bool Motor_Output_Active[MOTOR_CHANNEL_COUNT]; // Per-motor PWM active state
    volatile bool Emergency_Ocp_Latched;                    // Global ISR integer OCP latch
    volatile int8_t Emergency_Ocp_Motor_Id;                 // Which motor tripped ISR OCP
    volatile int32_t Emergency_Ocp_Count[MOTOR_CHANNEL_COUNT]; // Consecutive over-limit ticks per motor
    volatile int32_t Zero_Raw_Int_A[MOTOR_CHANNEL_COUNT];   // Calibrated integer zero raw for Phase A
    volatile int32_t Zero_Raw_Int_B[MOTOR_CHANNEL_COUNT];   // Calibrated integer zero raw for Phase B
    volatile int32_t Ocp_Limit_Raw_Delta[MOTOR_CHANNEL_COUNT]; // Integer raw OCP delta per motor
    volatile uint32_t Isr_Sequence_Counter;                 // Global monotonic 16 kHz TEZ counter
    Hal_Mcpwm_Isr_Frame_t Latest_Frame;                     // Protected latest sample frame
} Hal_Mcpwm_Dual_Isr_Context_t;

// MCPWM timer handles for Group 0 (M0) and Group 1 (M1)
static mcpwm_timer_handle_t Pwm_Timer_Handles[MOTOR_CHANNEL_COUNT] = {NULL, NULL};
// MCPWM comparator handles [Motor_Id][Phase_Index]
static mcpwm_cmpr_handle_t Pwm_Comparator_Handles[MOTOR_CHANNEL_COUNT][3] = {{NULL}};
// MCPWM generator handles [Motor_Id][Phase_Index]
static mcpwm_gen_handle_t Pwm_Generator_Handles[MOTOR_CHANNEL_COUNT][3] = {{NULL}};
// Tracks whether the dual MCPWM timers are currently running
static bool Dual_Timers_Running = false;
// Spinlock protecting Latest_Frame and ISR OCP configuration
static portMUX_TYPE Isr_Frame_Spinlock = portMUX_INITIALIZER_UNLOCKED;

// Placed in internal DRAM as required by CONFIG_MCPWM_ISR_CACHE_SAFE
static DRAM_ATTR Hal_Mcpwm_Dual_Isr_Context_t Isr_Shared_Context = {
    .Target_Task_Handle = NULL,
    .Motor_Output_Active = {false, false},
    .Emergency_Ocp_Latched = false,
    .Emergency_Ocp_Motor_Id = MOTOR_ID_NONE,
    .Emergency_Ocp_Count = {0, 0},
    .Zero_Raw_Int_A = {2048, 2048},
    .Zero_Raw_Int_B = {2048, 2048},
    .Ocp_Limit_Raw_Delta = {938, 938},
    .Isr_Sequence_Counter = 0,
    .Latest_Frame = {0},
};

// Fast branchless-friendly 32-bit integer absolute value for IRAM ISR
static inline int32_t IRAM_ATTR Abs_Int32_Fast(int32_t Value)
{
    return (Value < 0) ? -Value : Value;
}

// 16 kHz TEZ ISR on Core 1: STRICTLY ZERO-FLOAT, IRAM-SAFE, odd/even interleaved M0/M1 sampling
static bool IRAM_ATTR Hal_Mcpwm_Timer_Empty_Isr(mcpwm_timer_handle_t Timer_Handle,
                                                const mcpwm_timer_event_data_t *Event_Data,
                                                void *User_Context)
{
    (void)Timer_Handle;
    (void)Event_Data;
    Hal_Mcpwm_Dual_Isr_Context_t *Context = (Hal_Mcpwm_Dual_Isr_Context_t *)User_Context;

    uint32_t Entry_Cycle = esp_cpu_get_cycle_count();
    uint32_t Next_Seq = Context->Isr_Sequence_Counter + 1U;
    Context->Isr_Sequence_Counter = Next_Seq;

    // Interleave sampling: odd sequence -> M0 (8 kHz), even sequence -> M1 (8 kHz)
    uint8_t Motor_Id = (uint8_t)(Next_Seq & 1U) ? MOTOR_ID_0 : MOTOR_ID_1;
    int32_t Raw_A = 0;
    int32_t Raw_B = 0;
    if (Motor_Id == MOTOR_ID_0) {
        Raw_A = (int32_t)Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M0_CS1);
        Raw_B = (int32_t)Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M0_CS2);
    } else {
        Raw_A = (int32_t)Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M1_CS1);
        Raw_B = (int32_t)Hal_Adc_Read_Sar1_Raw_Fast(ADC1_CH_M1_CS2);
    }

    // Integer-only emergency hardware OCP backup: trips BOTH motors immediately on 3 consecutive hits
    if (Context->Motor_Output_Active[Motor_Id] && !Context->Emergency_Ocp_Latched) {
        int32_t Delta_A = Raw_A - Context->Zero_Raw_Int_A[Motor_Id];
        int32_t Delta_B = Raw_B - Context->Zero_Raw_Int_B[Motor_Id];
        int32_t Delta_C = -(Delta_A + Delta_B);
        int32_t Limit = Context->Ocp_Limit_Raw_Delta[Motor_Id];

        if (Abs_Int32_Fast(Delta_A) > Limit ||
            Abs_Int32_Fast(Delta_B) > Limit ||
            Abs_Int32_Fast(Delta_C) > Limit) {
            Context->Emergency_Ocp_Count[Motor_Id]++;
            if (Context->Emergency_Ocp_Count[Motor_Id] >= PWM_ISR_OCP_LIMIT_TICKS) {
                Context->Emergency_Ocp_Latched = true;
                Context->Emergency_Ocp_Motor_Id = (int8_t)Motor_Id;
                Context->Motor_Output_Active[MOTOR_ID_0] = false;
                Context->Motor_Output_Active[MOTOR_ID_1] = false;
                for (uint8_t M_Idx = 0; M_Idx < MOTOR_CHANNEL_COUNT; M_Idx++) {
                    mcpwm_dev_t *Dev_Ptr = (M_Idx == MOTOR_ID_0) ? &MCPWM0 : &MCPWM1;
                    for (int Oper_Idx = 0; Oper_Idx < 3; Oper_Idx++) {
                        mcpwm_ll_operator_set_compare_value(Dev_Ptr, Oper_Idx, 0, PWM_ZERO_CMP_TICKS);
                        mcpwm_ll_gen_set_continue_force_level(Dev_Ptr, Oper_Idx, 0, 0);
                    }
                }
            }
        } else {
            Context->Emergency_Ocp_Count[Motor_Id] = 0;
        }
    } else {
        Context->Emergency_Ocp_Count[Motor_Id] = 0;
    }

    uint32_t Exit_Cycle = esp_cpu_get_cycle_count();

    // Publish atomic ISR sample packet to Core 1 real-time task
    portENTER_CRITICAL_ISR(&Isr_Frame_Spinlock);
    Context->Latest_Frame.Sequence_Number = Next_Seq;
    Context->Latest_Frame.Entry_Cpu_Cycle = Entry_Cycle;
    Context->Latest_Frame.Exit_Cpu_Cycle = Exit_Cycle;
    Context->Latest_Frame.Motor_Id = Motor_Id;
    Context->Latest_Frame.Raw_Phase_A = (int16_t)Raw_A;
    Context->Latest_Frame.Raw_Phase_B = (int16_t)Raw_B;
    Context->Latest_Frame.Emergency_Ocp_Tripped = Context->Emergency_Ocp_Latched;
    Context->Latest_Frame.Emergency_Ocp_Motor_Id = Context->Emergency_Ocp_Motor_Id;
    portEXIT_CRITICAL_ISR(&Isr_Frame_Spinlock);

    BaseType_t Higher_Priority_Task_Woken = pdFALSE;
    if (Context->Target_Task_Handle != NULL) {
        vTaskNotifyGiveFromISR(Context->Target_Task_Handle, &Higher_Priority_Task_Woken);
    }
    return (Higher_Priority_Task_Woken == pdTRUE);
}

// Helper to create one 3-phase center-aligned MCPWM group and force all 3 outputs LOW
static void Init_Single_Mcpwm_Group(uint8_t Motor_Id, int Group_Id, const int Phase_Pins[3])
{
    mcpwm_timer_config_t Timer_Config = {
        .group_id = Group_Id,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_TIMER_RES_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN,
        .period_ticks = PWM_PERIOD_TICKS,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&Timer_Config, &Pwm_Timer_Handles[Motor_Id]));

    for (int Phase_Idx = 0; Phase_Idx < 3; Phase_Idx++) {
        mcpwm_oper_handle_t Operator_Handle = NULL;
        mcpwm_operator_config_t Operator_Config = {
            .group_id = Group_Id,
        };
        ESP_ERROR_CHECK(mcpwm_new_operator(&Operator_Config, &Operator_Handle));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(Operator_Handle, Pwm_Timer_Handles[Motor_Id]));

        mcpwm_comparator_config_t Comparator_Config = {
            .flags.update_cmp_on_tez = true,
        };
        ESP_ERROR_CHECK(mcpwm_new_comparator(Operator_Handle,
                                             &Comparator_Config,
                                             &Pwm_Comparator_Handles[Motor_Id][Phase_Idx]));
        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(Pwm_Comparator_Handles[Motor_Id][Phase_Idx],
                                                           PWM_ZERO_CMP_TICKS));

        mcpwm_generator_config_t Generator_Config = {
            .gen_gpio_num = Phase_Pins[Phase_Idx],
        };
        ESP_ERROR_CHECK(mcpwm_new_generator(Operator_Handle,
                                            &Generator_Config,
                                            &Pwm_Generator_Handles[Motor_Id][Phase_Idx]));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
            Pwm_Generator_Handles[Motor_Id][Phase_Idx],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                           Pwm_Comparator_Handles[Motor_Id][Phase_Idx],
                                           MCPWM_GEN_ACTION_HIGH)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
            Pwm_Generator_Handles[Motor_Id][Phase_Idx],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN,
                                           Pwm_Comparator_Handles[Motor_Id][Phase_Idx],
                                           MCPWM_GEN_ACTION_LOW)));

        // Force LOW immediately to precharge FD6287 bootstrap capacitors safely
        ESP_ERROR_CHECK(mcpwm_generator_set_force_level(Pwm_Generator_Handles[Motor_Id][Phase_Idx], 0, true));
    }
}

// Initialize MCPWM Group 0 (M0) and Group 1 (M1) on Core 1 with TEZ ISR bound to Group 0
void Hal_Mcpwm_Init_Dual_Force_Low(TaskHandle_t Target_Realtime_Task)
{
    Isr_Shared_Context.Target_Task_Handle = Target_Realtime_Task;
    Isr_Shared_Context.Motor_Output_Active[MOTOR_ID_0] = false;
    Isr_Shared_Context.Motor_Output_Active[MOTOR_ID_1] = false;
    Isr_Shared_Context.Emergency_Ocp_Latched = false;
    Isr_Shared_Context.Emergency_Ocp_Motor_Id = MOTOR_ID_NONE;
    Isr_Shared_Context.Emergency_Ocp_Count[MOTOR_ID_0] = 0;
    Isr_Shared_Context.Emergency_Ocp_Count[MOTOR_ID_1] = 0;
    Isr_Shared_Context.Isr_Sequence_Counter = 0;
    Dual_Timers_Running = false;

    const int M0_Pins[3] = {PIN_M0_IN1, PIN_M0_IN2, PIN_M0_IN3};
    const int M1_Pins[3] = {PIN_M1_IN1, PIN_M1_IN2, PIN_M1_IN3};

    Init_Single_Mcpwm_Group(MOTOR_ID_0, 0, M0_Pins);
    Init_Single_Mcpwm_Group(MOTOR_ID_1, 1, M1_Pins);

    mcpwm_timer_event_callbacks_t Timer_Callbacks = {
        .on_empty = Hal_Mcpwm_Timer_Empty_Isr,
    };
    ESP_ERROR_CHECK(mcpwm_timer_register_event_callbacks(Pwm_Timer_Handles[MOTOR_ID_0],
                                                         &Timer_Callbacks,
                                                         &Isr_Shared_Context));
    ESP_ERROR_CHECK(mcpwm_timer_enable(Pwm_Timer_Handles[MOTOR_ID_0]));
    ESP_ERROR_CHECK(mcpwm_timer_enable(Pwm_Timer_Handles[MOTOR_ID_1]));

    // Warm up force-release code path in I-cache while M_EN=0 (zero gate power) so first start has Overrun=0
    Hal_Mcpwm_Set_Motor_Output_Enable(MOTOR_ID_0, true);
    Hal_Mcpwm_Set_Motor_Output_Enable(MOTOR_ID_0, false);
}

// Start both Group 0 and Group 1 timers back-to-back to lock carrier phases closely
void Hal_Mcpwm_Start_Dual_Timers(void)
{
    if (!Dual_Timers_Running &&
        Pwm_Timer_Handles[MOTOR_ID_0] != NULL &&
        Pwm_Timer_Handles[MOTOR_ID_1] != NULL) {
        Isr_Shared_Context.Isr_Sequence_Counter = 0;
        ESP_ERROR_CHECK(mcpwm_timer_start_stop(Pwm_Timer_Handles[MOTOR_ID_1], MCPWM_TIMER_START_NO_STOP));
        ESP_ERROR_CHECK(mcpwm_timer_start_stop(Pwm_Timer_Handles[MOTOR_ID_0], MCPWM_TIMER_START_NO_STOP));
        Dual_Timers_Running = true;
    }
}

// Stop both MCPWM timers at the next TEZ zero crossing
void Hal_Mcpwm_Stop_Dual_Timers(void)
{
    if (Dual_Timers_Running) {
        if (Pwm_Timer_Handles[MOTOR_ID_0] != NULL) {
            (void)mcpwm_timer_start_stop(Pwm_Timer_Handles[MOTOR_ID_0], MCPWM_TIMER_STOP_EMPTY);
        }
        if (Pwm_Timer_Handles[MOTOR_ID_1] != NULL) {
            (void)mcpwm_timer_start_stop(Pwm_Timer_Handles[MOTOR_ID_1], MCPWM_TIMER_STOP_EMPTY);
        }
        Dual_Timers_Running = false;
    }
}

// Store integer zero-offset and overcurrent raw margin for ISR fast OCP
void Hal_Mcpwm_Config_Isr_Ocp_Raw(uint8_t Motor_Id, int32_t Zero_Raw_A, int32_t Zero_Raw_B, int32_t Limit_Delta_Raw)
{
    if (Motor_Id >= MOTOR_CHANNEL_COUNT) {
        return;
    }
    portENTER_CRITICAL(&Isr_Frame_Spinlock);
    Isr_Shared_Context.Zero_Raw_Int_A[Motor_Id] = Zero_Raw_A;
    Isr_Shared_Context.Zero_Raw_Int_B[Motor_Id] = Zero_Raw_B;
    Isr_Shared_Context.Ocp_Limit_Raw_Delta[Motor_Id] = Limit_Delta_Raw;
    Isr_Shared_Context.Emergency_Ocp_Count[Motor_Id] = 0;
    portEXIT_CRITICAL(&Isr_Frame_Spinlock);
}

// Clear latched ISR emergency OCP status when user explicitly resets after fault
void Hal_Mcpwm_Clear_Isr_Ocp_Latch(void)
{
    portENTER_CRITICAL(&Isr_Frame_Spinlock);
    Isr_Shared_Context.Emergency_Ocp_Latched = false;
    Isr_Shared_Context.Emergency_Ocp_Motor_Id = MOTOR_ID_NONE;
    Isr_Shared_Context.Emergency_Ocp_Count[MOTOR_ID_0] = 0;
    Isr_Shared_Context.Emergency_Ocp_Count[MOTOR_ID_1] = 0;
    portEXIT_CRITICAL(&Isr_Frame_Spinlock);
}

// Enable or force-LOW 3-phase PWM outputs directly via LL registers in IRAM (zero tick-1 overrun)
void IRAM_ATTR Hal_Mcpwm_Set_Motor_Output_Enable(uint8_t Motor_Id, bool Enable_Flag)
{
    if (Motor_Id >= MOTOR_CHANNEL_COUNT) {
        return;
    }
    mcpwm_dev_t *Dev_Ptr = (Motor_Id == MOTOR_ID_0) ? &MCPWM0 : &MCPWM1;
    if (Enable_Flag) {
        Isr_Shared_Context.Motor_Output_Active[Motor_Id] = true;
        for (int Oper_Idx = 0; Oper_Idx < 3; Oper_Idx++) {
            mcpwm_ll_gen_disable_continue_force_action(Dev_Ptr, Oper_Idx, 0);
        }
    } else {
        Isr_Shared_Context.Motor_Output_Active[Motor_Id] = false;
        for (int Oper_Idx = 0; Oper_Idx < 3; Oper_Idx++) {
            mcpwm_ll_gen_set_continue_force_level(Dev_Ptr, Oper_Idx, 0, 0);
        }
    }
}

// Write comparator shadow registers directly in IRAM (avoids Flash driver-call miss on tick 1)
void IRAM_ATTR Hal_Mcpwm_Set_Compare_Ticks(uint8_t Motor_Id, uint32_t Compare_A, uint32_t Compare_B, uint32_t Compare_C)
{
    if (Motor_Id >= MOTOR_CHANNEL_COUNT) {
        return;
    }
    mcpwm_dev_t *Dev_Ptr = (Motor_Id == MOTOR_ID_0) ? &MCPWM0 : &MCPWM1;
    mcpwm_ll_operator_set_compare_value(Dev_Ptr, 0, 0, Compare_A);
    mcpwm_ll_operator_set_compare_value(Dev_Ptr, 1, 0, Compare_B);
    mcpwm_ll_operator_set_compare_value(Dev_Ptr, 2, 0, Compare_C);
}

// Force all 6 half-bridges (M0 & M1) to 0 V low-side state immediately
void Hal_Mcpwm_Force_All_Shutdown_Low(void)
{
    Isr_Shared_Context.Motor_Output_Active[MOTOR_ID_0] = false;
    Isr_Shared_Context.Motor_Output_Active[MOTOR_ID_1] = false;
    for (uint8_t Motor_Id = 0; Motor_Id < MOTOR_CHANNEL_COUNT; Motor_Id++) {
        for (int Phase_Idx = 0; Phase_Idx < 3; Phase_Idx++) {
            if (Pwm_Comparator_Handles[Motor_Id][Phase_Idx] != NULL) {
                (void)mcpwm_comparator_set_compare_value(Pwm_Comparator_Handles[Motor_Id][Phase_Idx], PWM_ZERO_CMP_TICKS);
            }
            if (Pwm_Generator_Handles[Motor_Id][Phase_Idx] != NULL) {
                (void)mcpwm_generator_set_force_level(Pwm_Generator_Handles[Motor_Id][Phase_Idx], 0, true);
            }
        }
    }
}

// Atomically copy the latest ISR sample frame for Core 1 processing
void IRAM_ATTR Hal_Mcpwm_Read_Latest_Isr_Frame(Hal_Mcpwm_Isr_Frame_t *Out_Frame)
{
    portENTER_CRITICAL(&Isr_Frame_Spinlock);
    *Out_Frame = Isr_Shared_Context.Latest_Frame;
    portEXIT_CRITICAL(&Isr_Frame_Spinlock);
}
