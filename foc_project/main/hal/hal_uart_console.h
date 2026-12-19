#pragma once

#include <stddef.h>
#include <stdbool.h>

// UART0 console hardware configuration constants
#define HAL_UART_CONSOLE_PORT       0
#define HAL_UART_RX_BUFFER_BYTES    512
#define HAL_UART_TX_BUFFER_BYTES    2048

// Initialize UART0 interrupt-driven driver and bind VFS stdio to it
void Hal_Uart_Console_Init(void);

// Non-blocking line reader from UART0 RX FIFO; returns true when a complete line is received
bool Hal_Uart_Read_Line_Nonblocking(char *Out_Line_Buffer, size_t Max_Buffer_Len);
