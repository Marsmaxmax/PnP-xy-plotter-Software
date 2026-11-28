// Single-Wire Software UART
#pragma once

#include "main.h"
#include "stm32g0b1xx.h"
#include <cstdint>


class SWSUART {
public:
    SWSUART(GPIO_TypeDef* uartPort, uint16_t uartPin);

    void init();

    void sendByte(uint8_t data);
    uint8_t receiveByte();

private:

    GPIO_TypeDef* uartPort;
    uint16_t uartPin;

    void setModeRX();
    void setModeTX();
};