#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "driver/gpio.h"

// Dengfoc-V4 dual-motor GPIO mapping verified against V4-原理图.pdf
#define PIN_M0_IN1          GPIO_NUM_32     // U9 FD6287 M0 Phase A (HIN1/LIN1#)
#define PIN_M0_IN2          GPIO_NUM_33     // U9 FD6287 M0 Phase B (HIN2/LIN2#)
#define PIN_M0_IN3          GPIO_NUM_25     // U9 FD6287 M0 Phase C (HIN3/LIN3#)
#define PIN_M1_IN1          GPIO_NUM_26     // U10 FD6287 M1 Phase A (HIN1/LIN1#)
#define PIN_M1_IN2          GPIO_NUM_27     // U10 FD6287 M1 Phase B (HIN2/LIN2#)
#define PIN_M1_IN3          GPIO_NUM_14     // U10 FD6287 M1 Phase C (HIN3/LIN3#)
#define PIN_M_EN            GPIO_NUM_12     // Shared U2 BL9342 (10V) enable & LED5

// Configure shared 10 V gate-driver enable pin (M_EN) and keep it LOW safely at boot
void Hal_Board_Gpio_Init(void);

// Enable or disable shared 10 V gate-driver rail (BL9342 + LED5)
void Hal_Board_Set_Driver_Enable(bool Enable_Flag);

// Query onboard SPI flash capacity in megabytes
uint32_t Hal_Board_Get_Flash_Size_Mb(void);
