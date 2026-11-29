// Single-Wire Software UART
#pragma once

#include "main.h"
#include "stm32g0b1xx.h"
#include <cstdint>


class SWSUART {
public:
    SWSUART(GPIO_TypeDef* uartPort, uint16_t uartPin);

    void init();

    bool send(const uint8_t* data, uint8_t len );
    bool busy() const { return busy_; }

    static void onTick();

private:
    void tick();
    GPIO_TypeDef* port_;
    uint16_t pin_;
    uint8_t  pinNum_;
    volatile bool busy_;
    uint8_t byteIdx_, bitPos_, len_;
    uint8_t buf_[12];

    static SWSUART* active_;
};