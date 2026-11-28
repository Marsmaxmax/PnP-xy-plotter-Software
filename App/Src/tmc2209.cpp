#include "main.h"
#include "tmc2209.hpp"
#include "stm32g0b1xx.h"
#include "stm32g0xx_hal_gpio.h"
#include <cstdint>

TMC2209::TMC2209(
    GPIO_TypeDef* stepPort, uint16_t stepPin,    
    GPIO_TypeDef* dirPort, uint16_t dirPin,
    GPIO_TypeDef* enPort, uint16_t enPin,
    GPIO_TypeDef* diagPort, uint16_t diagPin,
    GPIO_TypeDef* uartPort, uint16_t uartPin
) : uart(uartPort, uartPin) {
    this->stepPort = stepPort;
    this->stepPin = stepPin;

    this->dirPort = dirPort;
    this->dirPin = dirPin;

    this->enPort = enPort;
    this->enPin = enPin;

    this->diagPort = diagPort;
    this->diagPin = diagPin;
}

void TMC2209::init() {
    // TODO
}

void TMC2209::enable() {
    // TODO
}

void TMC2209::disable() {
    // TODO
}

void TMC2209::setDir(bool dir) {
    // TODO
}

void TMC2209::setStep(bool step) {
    // TODO
}

bool TMC2209::getDiag() {
    return HAL_GPIO_ReadPin(diagPort, diagPin) == GPIO_PIN_SET;
}

bool TMC2209::writeRegister(uint8_t address, uint32_t value) {
    return false; // TODO
}

bool TMC2209::readRegister(uint8_t address, uint32_t* value) {
    return false; // TODO
}

bool TMC2209::setCurrent(uint16_t milliamps) {
    return false; // TODO
}

bool TMC2209::setMicrosteps(uint16_t microsteps) {
    return false; // TODO
}

bool TMC2209::stealthChop(bool enable) {
    return false; // TODO
}

bool TMC2209::setStallGuardThreshold(uint8_t threshold) {
    return false; // TODO
}

uint8_t TMC2209::calculateCRC(uint8_t* data, uint8_t length) {
    return 0; // TODO
}

uint8_t TMC2209::calculateIRUN(uint16_t milliamps) {
    return 0; // TODO
}

