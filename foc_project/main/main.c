#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "app_foc_controller.h"
#include "app_system_fsm.h"

// Core 0 application loop task: executes top-level FSM, serial commands, and telemetry
static void Core0_Application_Loop(void *Task_Arg)
{
    (void)Task_Arg;
    App_System_Fsm_Init();
    while (true) {
        App_System_Fsm_Step();
    }
}

// Core 1 real-time loop task: executes 16 kHz interleaved (8 kHz/motor) dual FOC control
static void Core1_Realtime_Loop(void *Task_Arg)
{
    (void)Task_Arg;
    App_Foc_Controller_Init();
    while (true) {
        App_Foc_Controller_Step();
    }
}

// ESP-IDF entry point: spawns pinned Core 1 real-time loop and Core 0 application loop
void app_main(void)
{
    xTaskCreatePinnedToCore(Core1_Realtime_Loop, "Core1_Foc_Loop", 4096, NULL, configMAX_PRIORITIES - 2, NULL, 1);
    xTaskCreatePinnedToCore(Core0_Application_Loop, "Core0_App_Loop", 4096, NULL, 5, NULL, 0);
}
