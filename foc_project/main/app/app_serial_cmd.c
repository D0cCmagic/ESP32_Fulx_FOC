#include "app_serial_cmd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "esp_log.h"
#include "app_foc_config.h"

// ESP_LOG tag for serial command parser messages
static const char *Cmd_Log_Tag = "FOC_CMD";

// Convert ASCII string in-place to lowercase for case-insensitive command parsing
static void Convert_String_Lowercase(char *Text_Buf)
{
    for (size_t Idx = 0; Text_Buf[Idx] != '\0'; Idx++) {
        Text_Buf[Idx] = (char)tolower((unsigned char)Text_Buf[Idx]);
    }
}

// Parse motor target token ("0", "m0", "1", "m1", "all") into target constant
static bool Parse_Motor_Target_Token(const char *Token_Text, int8_t *Out_Target)
{
    if (Token_Text == NULL || Out_Target == NULL) {
        return false;
    }
    if (strcmp(Token_Text, "0") == 0 || strcmp(Token_Text, "m0") == 0) {
        *Out_Target = CMD_TARGET_MOTOR_0;
        return true;
    }
    if (strcmp(Token_Text, "1") == 0 || strcmp(Token_Text, "m1") == 0) {
        *Out_Target = CMD_TARGET_MOTOR_1;
        return true;
    }
    if (strcmp(Token_Text, "all") == 0 || strcmp(Token_Text, "a") == 0) {
        *Out_Target = CMD_TARGET_MOTOR_ALL;
        return true;
    }
    return false;
}

// Parse one user serial command line into a structured App_Serial_Cmd_t
void App_Serial_Cmd_Parse_Line(const char *Input_Line, App_Serial_Cmd_t *Out_Cmd)
{
    if (Out_Cmd == NULL) {
        return;
    }
    Out_Cmd->Cmd_Type = Serial_Cmd_None;
    Out_Cmd->Target_Motor = CMD_TARGET_MOTOR_ALL;
    Out_Cmd->Speed_Rpm_Arg = 0.0f;
    Out_Cmd->Print_Mode_Arg = -1;
    Out_Cmd->Bode_Type_Arg = 0U;

    if (Input_Line == NULL || Input_Line[0] == '\0') {
        return;
    }

    char Work_Buffer[SERIAL_CMD_MAX_LEN];
    strncpy(Work_Buffer, Input_Line, sizeof(Work_Buffer) - 1U);
    Work_Buffer[sizeof(Work_Buffer) - 1U] = '\0';
    Convert_String_Lowercase(Work_Buffer);

    char *Save_Ptr = NULL;
    char *Token_0 = strtok_r(Work_Buffer, " \t", &Save_Ptr);
    if (Token_0 == NULL) {
        return;
    }
    char *Token_1 = strtok_r(NULL, " \t", &Save_Ptr);
    char *Token_2 = strtok_r(NULL, " \t", &Save_Ptr);

    if (strcmp(Token_0, "start") == 0) {
        Out_Cmd->Cmd_Type = Serial_Cmd_Start;
        if (Token_1 != NULL && !Parse_Motor_Target_Token(Token_1, &Out_Cmd->Target_Motor)) {
            Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
        }
        return;
    }

    if (strcmp(Token_0, "stop") == 0) {
        Out_Cmd->Cmd_Type = Serial_Cmd_Stop;
        if (Token_1 != NULL && !Parse_Motor_Target_Token(Token_1, &Out_Cmd->Target_Motor)) {
            Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
        }
        return;
    }

    if (strcmp(Token_0, "s") == 0 || strcmp(Token_0, "speed") == 0) {
        if (Token_1 != NULL && Token_2 != NULL) {
            // Form: s <0|1|all> <rpm>
            if (!Parse_Motor_Target_Token(Token_1, &Out_Cmd->Target_Motor)) {
                Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
                return;
            }
            char *End_Ptr = NULL;
            float Parsed_Rpm = strtof(Token_2, &End_Ptr);
            if (End_Ptr == Token_2) {
                Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
                return;
            }
            Out_Cmd->Cmd_Type = Serial_Cmd_Set_Speed;
            Out_Cmd->Speed_Rpm_Arg = Parsed_Rpm;
            return;
        } else if (Token_1 != NULL && Token_2 == NULL) {
            // Shorthand form: s <rpm> applies to BOTH M0 and M1
            char *End_Ptr = NULL;
            float Parsed_Rpm = strtof(Token_1, &End_Ptr);
            if (End_Ptr == Token_1) {
                Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
                return;
            }
            Out_Cmd->Cmd_Type = Serial_Cmd_Set_Speed;
            Out_Cmd->Target_Motor = CMD_TARGET_MOTOR_ALL;
            Out_Cmd->Speed_Rpm_Arg = Parsed_Rpm;
            return;
        }
        Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
        return;
    }

    if (strcmp(Token_0, "p") == 0 || strcmp(Token_0, "print") == 0) {
        Out_Cmd->Cmd_Type = Serial_Cmd_Toggle_Print;
        if (Token_1 != NULL) {
            if (strcmp(Token_1, "on") == 0 || strcmp(Token_1, "1") == 0) {
                Out_Cmd->Print_Mode_Arg = 1;
            } else if (strcmp(Token_1, "off") == 0 || strcmp(Token_1, "0") == 0) {
                Out_Cmd->Print_Mode_Arg = 0;
            } else {
                Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
            }
        }
        return;
    }

    if (strcmp(Token_0, "status") == 0 || strcmp(Token_0, "st") == 0) {
        Out_Cmd->Cmd_Type = Serial_Cmd_Status;
        return;
    }

    if (strcmp(Token_0, "reset") == 0 || strcmp(Token_0, "clear") == 0) {
        Out_Cmd->Cmd_Type = Serial_Cmd_Reset_Fault;
        return;
    }

    if (strcmp(Token_0, "bode") == 0) {
        if (Token_1 == NULL || strcmp(Token_1, "stop") == 0 || strcmp(Token_1, "off") == 0) {
            Out_Cmd->Cmd_Type = Serial_Cmd_Bode_Stop;
            return;
        }
        if (strcmp(Token_1, "cur") == 0 || strcmp(Token_1, "id") == 0 || strcmp(Token_1, "c") == 0) {
            Out_Cmd->Bode_Type_Arg = 1U;
        } else if (strcmp(Token_1, "spd") == 0 || strcmp(Token_1, "speed") == 0 || strcmp(Token_1, "v") == 0) {
            Out_Cmd->Bode_Type_Arg = 2U;
        } else {
            Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
            return;
        }
        Out_Cmd->Target_Motor = CMD_TARGET_MOTOR_0;
        if (Token_2 != NULL) {
            if (!Parse_Motor_Target_Token(Token_2, &Out_Cmd->Target_Motor) ||
                Out_Cmd->Target_Motor == CMD_TARGET_MOTOR_ALL) {
                Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
                return;
            }
        }
        Out_Cmd->Cmd_Type = Serial_Cmd_Bode_Start;
        return;
    }

    if (strcmp(Token_0, "help") == 0 || strcmp(Token_0, "?") == 0) {
        Out_Cmd->Cmd_Type = Serial_Cmd_Help;
        return;
    }

    Out_Cmd->Cmd_Type = Serial_Cmd_Invalid;
}

// Print user-friendly serial command menu
void App_Serial_Cmd_Print_Help(void)
{
    ESP_LOGI(Cmd_Log_Tag, "==================== 串口控制命令速查 ====================");
    ESP_LOGI(Cmd_Log_Tag, "  start [0|1|all]       : 方案 A 直接无感起动 (默认 %.0f RPM)", DEFAULT_START_SPEED_RPM);
    ESP_LOGI(Cmd_Log_Tag, "  s <0|1|all> <rpm>     : 独立或同步调速 (+/-%.0f 至 +/-%.0f RPM, 支持正反转)",
             SPEED_MIN_TARGET_RPM, SPEED_MAX_TARGET_RPM);
    ESP_LOGI(Cmd_Log_Tag, "  s <rpm>               : 快捷同步设置双电机转速 (0=停机)");
    ESP_LOGI(Cmd_Log_Tag, "  stop [0|1|all]        : 停止指定或全部电机 (双停时自动拉低 M_EN=0)");
    ESP_LOGI(Cmd_Log_Tag, "  p [on|off]            : 开关 2 Hz 实时遥测打印");
    ESP_LOGI(Cmd_Log_Tag, "  status                : 立即打印当前双电机状态、电流与耗时统计");
    ESP_LOGI(Cmd_Log_Tag, "  bode <cur|spd> [0|1]  : 闭环正弦扫频测伯德图 (电流环 10-1000Hz / 速度环 0.5-34Hz)");
    ESP_LOGI(Cmd_Log_Tag, "  bode stop             : 中止当前伯德图扫频并安全停机");
    ESP_LOGI(Cmd_Log_Tag, "  reset                 : 清除过流/堵转故障锁存并回到安全待机");
    ESP_LOGI(Cmd_Log_Tag, "  help                  : 显示本帮助");
    ESP_LOGI(Cmd_Log_Tag, "==========================================================");
}
