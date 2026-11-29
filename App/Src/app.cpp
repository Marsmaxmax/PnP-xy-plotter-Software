#include "app.h"
#include "main.h"
#include "stm32_hal_legacy.h"
#include "stm32g0xx_hal_gpio.h"

#include "tmc2209.hpp"
#include "swsuart.hpp"

/*
fuckin hell, this shits hard
stepper   | uart | STEP | DIR | EN | DIAG
stepper 0 | PA0  | PF0  | PF1 | PA5| PA4
stepper 1 | PB0  | PA6  | PA7 | PB2| PB1
stepper 2 | PB12 | PB10 | PB11|PB14| PB13
stepper 3 | PC6  | PB15 | PA8 |PA15| PC7
stepper 4 | PB3  | PD2  | PD3 |PB5 | PB4
*/

void app_init(void) {
    SWSUART uart(GPIOA, GPIO_PIN_0);
    uart.init();
    uint8_t d[8] = {0x05, 0, 0, 0, 0, 0, 0, 0};
    uint32_t t0 = HAL_GetTick();
    // for (int i = 0; i < 1000; i++) {
        // while (!uart.send(d, 8)) {}
        // while (uart.busy()) {}
    // }
    // uint32_t ms = HAL_GetTick() - t0;
}

void app_loop(void) {
    
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_6);
    HAL_Delay(500);
}