#include "app.h"
#include "main.h"
#include "stm32_hal_legacy.h"
#include "stm32g0xx_hal_gpio.h"

#include "tmc2209.hpp"
#include "swsuart.hpp"
#include <cstdint>

/*
fuckin hell, this shits hard
stepper   | uart | STEP | DIR | EN | DIAG
stepper 0 | PA0 *| PF0  | PF1 | PA5| PA4
stepper 1 | PB0 *| PA6  | PA7 | PB2| PB1
stepper 2 | PB12*| PB10 | PB11|PB14| PB13
stepper 3 | PC6 *| PB15 | PA8 |PA15| PC7
stepper 4 | PB3 *| PD2  | PD3 |PB5 | PB4
*/

TMC2209 stepper0(GPIOF, GPIO_PIN_0, GPIOF, GPIO_PIN_1, GPIOA, GPIO_PIN_5, GPIOA, GPIO_PIN_4, GPIOA, GPIO_PIN_0);

void app_init(void) {
    uint32_t value;
    stepper0.init();
    stepper0.readRegister(0x06, &value);

    // uart.init();   
    // uint8_t req[4] = {0x05, 0x00, 0x06, 0x6F};
    // uart.send(req, 4, 8);
    // while (uart.busy()) {}
}

void app_loop(void) {
    
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_6);
    HAL_Delay(500);
}