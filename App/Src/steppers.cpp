#include "steppers.hpp"
#include "tmc2209.hpp"
#include "main.h"
#include <cstdint>

/*
fuckin hell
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


const uint32_t BASE_JERK = 3200; //timer ticks between steps. about 3mm/s jerk or scv
// Step 3: Motor-Instanzen + persistentes Segment-Storage liegen hier (siehe
// steppers.hpp). seg_storage muss persistent leben, weil Motor::seg[8] nur
// Pointer hält. Beim Start sind alle seg[] = nullptr (statische Nullinitialisierung),
// geladene Segmente werden per set_motor_segments() hereinkopiert.
static Segment seg_storage[5][8];
static Motor   motor_instances[5];

Motor* motor_at(uint8_t idx) {
    if (idx > 4) return nullptr;
    return &motor_instances[idx];
}

bool set_motor_segments(uint8_t idx, const Segment* src, uint8_t n_seg) {
    if (idx > 4 || n_seg > 8) return false;
    Motor& m = motor_instances[idx];
    for (uint8_t i = 0; i < 8; i++) {
        if (i < n_seg) seg_storage[idx][i] = src[i];   // Werte ins persistente Storage
        m.seg[i] = (i < n_seg) ? &seg_storage[idx][i] : nullptr;
    }
    return true;
}

void stepper_init() {
    TMC2209* drivers[5] = {&stepper0, &stepper1, &stepper2, &stepper3, &stepper4};
    for (int i = 0; i < 5; i++) {
        motor_instances[i].driver = drivers[i];
        motor_instances[i].done   = true;  // ohne geladene Segmente gilt der Motor als fertig
        motor_instances[i].jerk = BASE_JERK;
        drivers[i]->init();
    }
}

void stepper_loop() {

}