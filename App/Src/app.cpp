#include "app.h"
#include "main.h"
#include "stm32_hal_legacy.h"
#include "stm32g0xx_hal_gpio.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"

#include "tmc2209.hpp"
#include "swsuart.hpp"
#include "motion.h"
#include "steppers.hpp"
#include "connect.hpp"

#include <cstdint>

void app_init(void) {
  connect::init();
  stepper_init();
}

void app_loop(void) {
  if (connect::available() && connect::tx_ready()) {
        uint8_t buf[64];
        uint16_t n = connect::read(buf, sizeof(buf));
        if (connect::write(buf, n)) {
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }
    }
}