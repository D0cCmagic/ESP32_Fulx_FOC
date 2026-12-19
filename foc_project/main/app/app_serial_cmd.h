#pragma once

#include <stdint.h>
#include <stdbool.h>

// Serial target motor selector constants
#define CMD_TARGET_MOTOR_0      0
#define CMD_TARGET_MOTOR_1      1
#define CMD_TARGET_MOTOR_ALL    2

// Parsed serial command action enumeration
typedef enum {
    Serial_Cmd_None = 0,        // No valid command parsed
    Serial_Cmd_Start,           // Enable motor(s) at default or last speed
    Serial_Cmd_Stop,            // Stop motor(s) cleanly
    Serial_Cmd_Set_Speed,       // Set target speed in RPM (positive or negative)
    Serial_Cmd_Toggle_Print,    // Enable/disable or toggle periodic telemetry output
    Serial_Cmd_Status,          // Print immediate full system status snapshot
    Serial_Cmd_Reset_Fault,     // Clear latched fault state and return to standby
    Serial_Cmd_Bode_Start,      // Start closed-loop sine-sweep Bode measurement (cur|spd)
    Serial_Cmd_Bode_Stop,       // Abort active Bode sweep and stop safely
    Serial_Cmd_Help,            // Print serial command reference
    Serial_Cmd_Invalid,         // Unrecognized or malformed command line
} Serial_Cmd_Type_t;

// Parsed serial command payload returned by App_Serial_Cmd_Parse_Line
typedef struct {
    Serial_Cmd_Type_t Cmd_Type; // Decoded command action
    int8_t Target_Motor;        // CMD_TARGET_MOTOR_0, CMD_TARGET_MOTOR_1, or CMD_TARGET_MOTOR_ALL
    float Speed_Rpm_Arg;        // Parsed target speed in RPM (used by Serial_Cmd_Set_Speed)
    int8_t Print_Mode_Arg;      // -1 = toggle, 0 = off, 1 = on (used by Serial_Cmd_Toggle_Print)
    uint8_t Bode_Type_Arg;      // 1 = current loop Id, 2 = speed loop RPM (used by Serial_Cmd_Bode_Start)
} App_Serial_Cmd_t;

// Parse one ASCII command line into a structured App_Serial_Cmd_t
void App_Serial_Cmd_Parse_Line(const char *Input_Line, App_Serial_Cmd_t *Out_Cmd);

// Print concise serial command help table to console
void App_Serial_Cmd_Print_Help(void);
