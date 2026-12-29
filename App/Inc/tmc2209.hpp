#pragma once

#include "swsuart.hpp"
#include "frame_crc.hpp"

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

    void setDir(bool state) {
        if (state) {
            dirPort->BSRR = dirPin;
        } else {
            dirPort->BSRR = (uint32_t)dirPin << 16;
        }
    }

    inline void setStep(bool state) {
        if (state) {
            STEP_HIGH = true;
            stepPort->BSRR = stepPin;
        } else {
            STEP_HIGH = false;
            stepPort->BSRR = (uint32_t)stepPin << 16;
        }
    }
    
    inline void toggleStep() {
        setStep(!STEP_HIGH);
    };


    inline bool getDiag() const {
        return (diagPort->IDR & diagPin) != 0;
    }

    bool writeRegister(uint8_t address, uint32_t value);
    bool readRegister(uint8_t address, uint32_t* value);

    bool setRunCurrent(uint16_t milliamps);
    bool setHoldCurrent(uint16_t milliamps);
    bool setMicrosteps(uint8_t microsteps);
    bool setDedge(bool dedge);
    bool setInterpolation(bool interpolation);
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

    uint8_t IRUN = 16; // 0-31, 0~=60mA, 31=1.94A
    uint8_t IHOLD = 8; // 0-31, 0~=60mA, 31=1.94A
    uint8_t IHOLDDELAY = 6; // 0-15, see datasheet for details 
    uint8_t MRES = 4; // 0x00-0x08, 0=256, 1=128, 2=64, 3=32, 4=16, 5=8, 6=4, 7=2, 8=1

    bool STEP_HIGH = false;
    bool INTERPOLATION = true;
    bool DEDGE = true;

    // Dünner Wrapper um die gemeinsame CRC-Implementierung (frame_crc.cpp).
    // Rechnet über die ersten length-1 Bytes und legt das CRC an Stelle [length-1].
    uint8_t calculateCRC(uint8_t* data, uint8_t length) {
        uint8_t c = crc8_atm(data, length - 1);
        data[length - 1] = c;
        return c;
    }
    uint8_t calculateIRUN(uint16_t milliamps);

    bool writeCurrent();
    bool writeChopCONF();
};
