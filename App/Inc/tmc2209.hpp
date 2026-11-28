#pragma once

#include "swsuart.hpp"

#include "stm32g0b1xx.h"
#include <cstdint>

class TMC2209 {
public:
    TMC2209(
        GPIO_TypeDef* stepPort, uint16_t stepPin,
        GPIO_TypeDef* dirPort, uint16_t dirPin,
        GPIO_TypeDef* enPort, uint16_t enPin,
        GPIO_TypeDef* diagPort, uint16_t diagPin,
        GPIO_TypeDef* uartPort, uint16_t uartPin // single wire uart
    );
    void init();

    void enable();
    void disable();
    void setDir(bool dir);
    void setStep(bool step);

    bool getDiag();

    bool writeRegister(uint8_t address, uint32_t value);
    bool readRegister(uint8_t address, uint32_t* value);
    
    bool setCurrent(uint16_t milliamps);
    bool setMicrosteps(uint16_t microsteps);
    bool stealthChop(bool enable);
    bool setStallGuardThreshold(uint8_t threshold);

private:
    SWSUART uart;
    GPIO_TypeDef* stepPort;
    uint16_t stepPin;
    GPIO_TypeDef* dirPort;
    uint16_t dirPin;
    GPIO_TypeDef* enPort;
    uint16_t enPin;
    GPIO_TypeDef* diagPort;
    uint16_t diagPin;
    GPIO_TypeDef* uartPort;
    uint16_t uartPin;

    uint8_t calculateCRC(uint8_t* data, uint8_t length);
    uint8_t calculateIRUN(uint16_t milliamps);
};
