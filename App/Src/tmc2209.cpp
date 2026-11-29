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
    uart.init();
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
    if(value == nullptr) return false;

    uint8_t req[4] = {0x05,0x00,address,0x00};
    calculateCRC(req, 4);

    bool s_ = uart.send(req, 4, 8);

    while(uart.busy()) {}
    
    const uint8_t* rx = uart.rxData();

    if (rx == nullptr) return false;

    uint8_t crcData[8];

    for (uint8_t i = 0; i < 8; i++) {
    crcData[i] = rx[i];
    }

    uint8_t receivedCRC = crcData[7];

    calculateCRC(crcData, 8);

    if (crcData[7] != receivedCRC) return false;

    *value = ((uint32_t)rx[3] << 24) |
             ((uint32_t)rx[4] << 16) |
             ((uint32_t)rx[5] << 8)  |
             ((uint32_t)rx[6]);

    
    return s_;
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

uint8_t TMC2209::calculateCRC(uint8_t* data, uint8_t length) { //CRC-8ATM
    uint8_t crc = 0;
    for(uint8_t i = 0; i < length - 1; i++){
        uint8_t byte = data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if((crc >> 7) ^ (byte & 0x01) != 0) {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
            byte >>= 1;
        }
    }
    data[length - 1] = crc;
    return crc;
}

uint8_t TMC2209::calculateIRUN(uint16_t milliamps) {
    return 0; // TODO
}

