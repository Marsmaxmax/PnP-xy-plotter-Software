#include "swsuart.hpp"
#include "stm32g0b1xx.h"
#include <cstdint>

SWSUART::SWSUART(
    GPIO_TypeDef* uartPort, uint16_t uartPin
) {
    this->uartPort = uartPort;
    this->uartPin = uartPin;
}

void SWSUART::init() {
    // TODO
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