#include "app.h"
#include "main.h"
#include "stm32_hal_legacy.h"
#include "stm32g0xx_hal_gpio.h"

void app_init(void) {
    // eigener Init-Code
}

void app_loop(void) {
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_6);  // Pin-Namen an dein Projekt anpassen
    HAL_Delay(500);
}