// Single-Wire Software UART
#pragma once

#include "main.h"
#include "stm32g0b1xx.h"
#include <cstdint>


class SWSUART {
public:
    SWSUART(GPIO_TypeDef* uartPort, uint16_t uartPin);

    void init(GPIO_TypeDef* port, uint16_t pin);

    void sendByte(uint8_t data);
    uint8_t receiveByte();

private:

    GPIO_TypeDef* port_;
    uint16_t pin_;
    bool busy_;
    uint8_t byteIdx_;
    uint8_t bitIdx_;
    uint8_t len_;

    void setModeRX();
    void setModeTX();
};