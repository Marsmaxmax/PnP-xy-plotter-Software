#include "app.h"
#include "main.h"
#include "stm32_hal_legacy.h"
#include "stm32g0xx_hal_gpio.h"

#include "tmc2209.hpp"
#include "swsuart.hpp"
#include "motion.h"

#include <cstdint>

/*
fuckin hell, this shits hard
stepper   | STEP | DIR | EN | DIAG | uart 
stepper 0 | PF0  | PF1 | PA5| PA4  | PA0 *
stepper 1 | PA6  | PA7 | PB2| PB1  | PB0 *
stepper 2 | PB10 | PB11|PB14| PB13 | PB12*
stepper 3 | PB15 | PA8 |PA15| PC7  | PC6 *
stepper 4 | PD2  | PD3 |PB5 | PB4  | PB3 *
*/

TMC2209 stepper0(GPIOF, GPIO_PIN_0, GPIOF, GPIO_PIN_1, GPIOA, GPIO_PIN_5, GPIOA, GPIO_PIN_4, GPIOA, GPIO_PIN_0);
TMC2209 stepper1(GPIOA, GPIO_PIN_6, GPIOA, GPIO_PIN_7, GPIOB, GPIO_PIN_2, GPIOB, GPIO_PIN_1, GPIOB, GPIO_PIN_0);
TMC2209 stepper2(GPIOB, GPIO_PIN_10, GPIOB, GPIO_PIN_11, GPIOB, GPIO_PIN_14, GPIOB, GPIO_PIN_13, GPIOB, GPIO_PIN_12);
TMC2209 stepper3(GPIOB, GPIO_PIN_15, GPIOA, GPIO_PIN_8, GPIOA, GPIO_PIN_15, GPIOC, GPIO_PIN_7, GPIOC, GPIO_PIN_6);
TMC2209 stepper4(GPIOD, GPIO_PIN_2, GPIOD, GPIO_PIN_3, GPIOB, GPIO_PIN_5, GPIOB, GPIO_PIN_4, GPIOB, GPIO_PIN_3);


static Segment seg0 = {100000,4};

static Motor motor_a ={};
static Motor motor_b ={};
static Motor motor_z ={};
static Motor motor_p1 ={};
static Motor motor_p2 ={};

static Move test_move = {};

void test() {
    motor_a.driver = &stepper0;
    motor_a.seg[0] = &seg0;
    motor_a.seg[1] = nullptr;
    motor_a.jerk = 45;
    motor_a.dir=true;

    motor_b.driver = &stepper1;
    motor_b.seg[0] = &seg0;
    motor_b.seg[1] = nullptr;
    motor_b.jerk = 45;
    motor_b.dir=false;

    motor_z.driver = &stepper2;
    motor_z.seg[0] = &seg0;
    motor_z.seg[1] = nullptr;
    motor_z.jerk = 45;
    motor_z.dir=false;

    motor_p1.driver = &stepper3;
    motor_p1.seg[0] = &seg0;
    motor_p1.seg[1] = nullptr;
    motor_p1.jerk = 45;
    motor_p1.dir=false;

    motor_p2.driver = &stepper4;
    motor_p2.seg[0] = &seg0;
    motor_p2.seg[1] = nullptr;
    motor_p2.jerk = 45;
    motor_p2.dir=false;

    test_move.motors[0]=&motor_a;
    test_move.motors[1]=&motor_b;
    test_move.motors[2]=&motor_z;
    test_move.motors[3]=&motor_p1;
    test_move.motors[4]=&motor_p2;

    test_move.homing = false;

    movement_start(&test_move);
}

void app_init(void) {
    stepper0.init();
    stepper1.init();
    stepper2.init();
    stepper3.init();
    stepper4.init();

    stepper0.enable();
    stepper1.enable();
    stepper2.enable();
    stepper3.enable();
    stepper4.enable();
    test();
}

void app_loop(void) {
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_6);
    HAL_Delay(500);
}