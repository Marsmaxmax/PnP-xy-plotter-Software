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

SWSUART* SWSUART::active_ = nullptr;

void SWSUART::init() {

    GPIO_InitTypeDef g = {};
    g.Pin = pin_;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port_, &g);
    port_->BSRR = pin_; // Set pin high

    HAL_TIM_Base_Stop_IT(&htim6);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);

    busy_ = false;
    byteIdx_ = bitPos_ = len_ = 0;
}

bool SWSUART::send(const uint8_t* data, uint8_t len) {
    if(busy_ || len == 0 || len > sizeof(buf_)) return false;
    for (uint8_t i =  0; i< len; i++) buf_[i] = data[i];
    len_ = len;
    byteIdx_ = 0;
    bitPos_ = 1;

    busy_ = true;
    active_ = this;

    port_ -> BSRR = pin_;
    port_ -> MODER = (port_ -> MODER &  ~(3u << (2* pinNum_))) | (1u << (2* pinNum_)); 
    port_ -> BSRR = (uint32_t)pin_ << 16;

    __HAL_TIM_SET_COUNTER(&htim6, 0);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim6);
    return true;
}

void SWSUART::onTick() {
    if (active_) active_->tick();
}

void SWSUART::tick() {
    if(bitPos_ <= 8){
        bool bit = (buf_[byteIdx_] >> (bitPos_ - 1)) & 1;
        port_->BSRR = bit ? pin_ : (uint32_t)pin_ << 16;
        bitPos_++;
    } else if(bitPos_ ==9) {
        port_ -> BSRR = pin_;
        bitPos_++;
    } else {
        if(++byteIdx_ >= len_) {
            HAL_TIM_Base_Stop_IT(&htim6);
            port_ -> MODER &= ~(3u << (2* pinNum_));
            active_ = nullptr;
            busy_ = false;
        } else {
            port_ -> BSRR = (uint32_t)pin_ << 16;
            bitPos_ = 1;
        }
    }
}



extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
    if (htim->Instance == TIM6) SWSUART::onTick();
}