#include "hal_board_gpio.h"
#include "esp_err.h"
#include "esp_flash.h"

// Configure M_EN GPIO as output LOW; M0/M1 PWM pins are exclusively owned by HAL MCPWM
void Hal_Board_Gpio_Init(void)
{
    gpio_config_t Io_Config = {
        .pin_bit_mask = (1ULL << PIN_M_EN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&Io_Config));
    gpio_set_level(PIN_M_EN, 0);
}

// Drive M_EN high to turn on 10 V driver rail (LED5 ON) or low to shut down power stage
void Hal_Board_Set_Driver_Enable(bool Enable_Flag)
{
    gpio_set_level(PIN_M_EN, Enable_Flag ? 1 : 0);
}

// Return detected SPI flash size in MB
uint32_t Hal_Board_Get_Flash_Size_Mb(void)
{
    uint32_t Flash_Size_Bytes = 0;
    if (esp_flash_get_size(NULL, &Flash_Size_Bytes) != ESP_OK) {
        return 0;
    }
    return Flash_Size_Bytes / (1024U * 1024U);
}
