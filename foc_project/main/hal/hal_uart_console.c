#include "hal_uart_console.h"
#include <stdint.h>
#include "esp_err.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"

// Persistent RX line accumulator for non-blocking serial command input
static char Uart_Rx_Accum_Buffer[128];
// Current number of valid characters stored in Uart_Rx_Accum_Buffer
static size_t Uart_Rx_Accum_Length = 0;

// Install interrupt-driven UART0 driver so Core 0 logging never spin-polls APB UART status
void Hal_Uart_Console_Init(void)
{
    if (!uart_is_driver_installed(HAL_UART_CONSOLE_PORT)) {
        ESP_ERROR_CHECK(uart_driver_install(HAL_UART_CONSOLE_PORT,
                                            HAL_UART_RX_BUFFER_BYTES,
                                            HAL_UART_TX_BUFFER_BYTES,
                                            0,
                                            NULL,
                                            0));
    }
    uart_vfs_dev_use_driver(HAL_UART_CONSOLE_PORT);
    Uart_Rx_Accum_Length = 0;
}

// Drain available UART0 RX bytes without blocking and emit one newline-terminated command string
bool Hal_Uart_Read_Line_Nonblocking(char *Out_Line_Buffer, size_t Max_Buffer_Len)
{
    if (Out_Line_Buffer == NULL || Max_Buffer_Len < 2U) {
        return false;
    }

    uint8_t Incoming_Byte = 0;
    while (uart_read_bytes(HAL_UART_CONSOLE_PORT, &Incoming_Byte, 1, 0) == 1) {
        if (Incoming_Byte == '\r' || Incoming_Byte == '\n') {
            if (Uart_Rx_Accum_Length > 0U) {
                size_t Copy_Len = (Uart_Rx_Accum_Length < (Max_Buffer_Len - 1U))
                                  ? Uart_Rx_Accum_Length
                                  : (Max_Buffer_Len - 1U);
                for (size_t Index = 0; Index < Copy_Len; Index++) {
                    Out_Line_Buffer[Index] = Uart_Rx_Accum_Buffer[Index];
                }
                Out_Line_Buffer[Copy_Len] = '\0';
                Uart_Rx_Accum_Length = 0;
                return true;
            }
        } else if (Incoming_Byte == '\b' || Incoming_Byte == 0x7FU) {
            if (Uart_Rx_Accum_Length > 0U) {
                Uart_Rx_Accum_Length--;
            }
        } else if (Incoming_Byte >= 0x20U && Incoming_Byte <= 0x7EU) {
            if (Uart_Rx_Accum_Length < (sizeof(Uart_Rx_Accum_Buffer) - 1U)) {
                Uart_Rx_Accum_Buffer[Uart_Rx_Accum_Length++] = (char)Incoming_Byte;
            }
        }
    }
    return false;
}
