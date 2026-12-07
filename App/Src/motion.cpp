#include "motion.h"
#include "tmc2209.hpp"
#include <atomic>

constexpr int32_t MIN_STEP_TIME = 31; // Minimum step time in ticks. min_step_time = Timer speed (500khz)/(200mm/s(max speed)/ 40mm/r (40mm/per rotation))*200 (fullsteps per rotation) *16 (16 microsteps) 

Move* volatile current_move = nullptr;
uint32_t tick_count = 0;
uint8_t active_motors = 0;

volatile MoveResult last_result = MoveResult::Done;

static inline void abort_move(MoveResult r) {
    TIM7->CR1 &= ~TIM_CR1_CEN;     // Timer sofort aus
    last_result  = r;
    current_move = nullptr;
}

bool movement_start(Move* move) {
    if (current_move != nullptr) return false;
    tick_count = 0;
    active_motors = 0;
    for (int i = 0; i < 5; i++) {
        Motor* motor = move->motors[i];
        if (motor != nullptr && motor->seg[0] != nullptr) {
            motor->driver->enable();
            motor->driver->setDir(motor->dir);
            motor->step_time = motor->jerk; // Initialize step time to jerk
            motor->cur_seg = 0; // Start with the first segment
            motor->current_step = 0; // Reset current step
            motor->last_step_tick = 0; // Reset last step tick
            motor->done = false; // Reset done flag
            active_motors++;
        } else if (motor != nullptr) {
            motor->done = true;      // steht in diesem Move still, zählt nicht mit
        }
    }
    if (active_motors == 0) return false;
    std::atomic_signal_fence(std::memory_order_release);
    current_move = move;
    TIM7->CNT = 0;
    TIM7->SR  = 0;                 // evtl. altes Update-Flag löschen, sonst feuert er sofort
    TIM7->CR1 |= TIM_CR1_CEN;      // Timer starten
    return true;
}

void tick() {
    Move* move = current_move;
    if (move == nullptr) {
        return; // No movement in progress
    }
    
    for(int i = 0; i < 5; i++) {
        Motor* m = move->motors[i];
        if (m != nullptr && !m->done) {
            if (move->homing && m->driver->getDiag()) {
                abort_move(MoveResult::Homed);
                return;
            }
            Segment* s = m->seg[m->cur_seg];
            if(s!= nullptr){
                if(tick_count-m->last_step_tick >= (uint32_t)m->step_time){
                    m->driver->toggleStep();
                    m->step_time = m->step_time + s->delta;
                    if ((int32_t)m->step_time < MIN_STEP_TIME) m->step_time = MIN_STEP_TIME;
                    m->last_step_tick = tick_count;
                    m->current_step++;
                    
                    if(m->current_step >= s->count){ //check if seg or motormove is done
                        m->cur_seg++;
                        m->current_step=0;
                        if(m->cur_seg >= 8 || m->seg[m->cur_seg] == nullptr){
                            m->done = true;
                            if (--active_motors == 0) {
                                current_move = nullptr;
                                TIM7->CR1 &= ~TIM_CR1_CEN;   // Timer stoppen
                            }
                        }
                    }     
                }
            }
        }
    }
    tick_count++;
}