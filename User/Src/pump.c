#include "pump.h"

// 吸：泵开，阀关
// 放：泵关，阀开

// 气泵 uart3_TX,对应电磁阀2口
void Pump_Init(void) {
    Pump_Off();
    HAL_Delay(50);
}

void fa_Init(void) {
    fa_On();
    HAL_Delay(50);
}

void Pump_On(void) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);
}

// 气阀 uart3的RX，PE15，对应电磁阀
void Pump_Off(void) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);
}

void fa_On(void) {
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15, GPIO_PIN_SET);
}

void fa_Off(void) {
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_15, GPIO_PIN_RESET);
}