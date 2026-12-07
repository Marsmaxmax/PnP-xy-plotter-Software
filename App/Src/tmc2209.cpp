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
    disable();
    setStep(false);
    uart.init();
    writeRegister(0x00, 0x0C0); // GCOFN 0x0C0 in binary 0b 00 1100 0000   CHECK TMC2209 datasheet for register 0x00, GCOFN value https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.09.pdf
    writeRegister(0x14, 0xc8); // 200 in decimal, 0xC8 in hex, 0b 1100 1000 in binary 200 internal clock cycles between two time events for stallguard to be activated
    writeRegister(0x13, 0b1011110); // 0x5E in hex, 0b 0101 1110 in binary, TPWMTHRS=94 threashold for spreadcycle and stealthchop  currently about 100mm/s
    writeCurrent();
    writeChopCONF();
}

void TMC2209::enable() {
    HAL_GPIO_WritePin(enPort, enPin, GPIO_PIN_RESET); // Active low
}

void TMC2209::disable() {
    HAL_GPIO_WritePin(enPort, enPin, GPIO_PIN_SET); // Passive High
}

bool TMC2209::getDiag() {
    return HAL_GPIO_ReadPin(diagPort, diagPin) == GPIO_PIN_SET;
}

bool TMC2209::writeRegister(uint8_t address, uint32_t value) {
    uint8_t dbytes[4] = {
        (uint8_t)(value >> 24),
        (uint8_t)(value >> 16),
        (uint8_t)(value >> 8),
        (uint8_t)(value)
    };
    uint8_t req[8] = {0x05, 0x00, (uint8_t)(address | 0x80), dbytes[0], dbytes[1], dbytes[2], dbytes[3], 0x00};
    calculateCRC(req, 8);
    bool s_ = uart.send(req, 8, 0);
    while(uart.busy()) {}
    return s_;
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



bool TMC2209::setRunCurrent(uint16_t milliamps) {
    uint8_t irun = calculateIRUN(milliamps);
    IRUN = irun;
    return writeCurrent();
}

bool TMC2209::setHoldCurrent(uint16_t milliamps) {
    uint8_t ihold = calculateIRUN(milliamps);
    IHOLD = ihold;
    return writeCurrent();
}


bool TMC2209::setMicrosteps(uint8_t mres) {
    if(mres > 8) {
        return false; // Invalid microsteps value
    }
    MRES = mres;
    return writeChopCONF();
}

bool TMC2209::setDedge(bool dedge) {
    DEDGE = dedge;
    return writeChopCONF();
}

bool TMC2209::setInterpolation(bool interpolation) {
    INTERPOLATION = interpolation;
    return writeChopCONF();
}


bool TMC2209::setStallGuardThreshold(uint8_t threshold) {
    return writeRegister(0x40, threshold);
}


bool TMC2209::writeCurrent() {
    return writeRegister(0x10, (IHOLD & 0x1F) | ((IRUN & 0x1F) << 8) | ((IHOLDDELAY & 0x0F) << 16));
}

bool TMC2209::writeChopCONF() {
    uint8_t REGISTER_CHOPCONF = 0x6C; // Default value for CHOPCONF register
    uint32_t DEFAULT_CHOPCONF = 0x10000053; // Default value for CHOPCONF register
    DEFAULT_CHOPCONF = (DEFAULT_CHOPCONF & ~(0x0FU << 24)) | ((uint32_t)(MRES & 0x0F) << 24);
    if(DEDGE){
        DEFAULT_CHOPCONF |= (1U << 29); // Set DEDGE bit
    } else {
        DEFAULT_CHOPCONF &= ~(1U << 29); // Clear DEDGE bit 
    }
    if(INTERPOLATION){
        DEFAULT_CHOPCONF |= (1U << 28); // Set INTERPOLATION bit
    } else {
        DEFAULT_CHOPCONF &= ~(1U << 28); // Clear INTERPOLATION bit 
    }

    return writeRegister(REGISTER_CHOPCONF, DEFAULT_CHOPCONF);
}


uint8_t TMC2209::calculateCRC(uint8_t* data, uint8_t length) { //CRC-8ATM
    uint8_t crc = 0;
    for(uint8_t i = 0; i < length - 1; i++){
        uint8_t byte = data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if(((crc >> 7) ^ (byte & 0x01)) != 0) {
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
    uint8_t RSENSE = 100;
    uint16_t VFS = 325;
    uint64_t cs1 = (uint64_t)(milliamps*32*14142*(RSENSE+20));
    uint64_t cs2 = (uint64_t)(VFS*RSENSE*1000);
    uint64_t cs = cs1 / cs2;
    if(cs == 0) return 0;
    if(cs >= 32) return 31;
    return (uint8_t)cs - 1;
}

