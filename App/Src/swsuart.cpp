#include "swsuart.hpp"
#include "stm32g0b1xx.h"
#include "stm32g0xx_hal_gpio.h"
#include "stm32g0xx_hal_tim.h"
#include <cstdint>
#include "tim.h"

SWSUART::SWSUART(
    GPIO_TypeDef* uartPort, uint16_t uartPin
) {
    this->port_ = uartPort;
    this->pin_ = uartPin;
}

void SWSUART::init(GPIO_TypeDef* port, uint16_t pin) {
    port_ = port;
    pin_ = pin;

    GPIO_InitTypeDef g = {};
    g.Pin = pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port, &g);
    port->BSRR = pin; // Set pin high

    HAL_TIM_Base_Stop_IT(&htim6);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);

    busy_ = false;
    byteIdx_ = bitIdx_ = len_ = 0;
}

void SWSUART::sendByte(uint8_t data) {
    // TODO
}

uint8_t SWSUART::receiveByte() {
    // TODO
    return 0;
}

void SWSUART::setModeRX() {
    // TODO
}   

void SWSUART::setModeTX() {
    // TODO
}