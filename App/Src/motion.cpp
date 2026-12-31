#include "motion.h"
#include "stm32g0b1xx.h"
#include "tmc2209.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>

constexpr uint32_t TIMER_HZ      = 1000000;               // TIM2: Prescaler 63 bei 64 MHz
constexpr uint32_t MAX_STEP_RATE = 22600;                  // Steps/s pro Motor (ca. 200 mm/s)
constexpr int32_t  MIN_STEP_TIME = TIMER_HZ / MAX_STEP_RATE;


Move* volatile current_move = nullptr;
uint8_t active_motors = 0;
volatile MoveResult last_result = MoveResult::Done;

static inline void timer_stop() {
    TIM2->DIER &= ~TIM_DIER_CC1IE;
    TIM2->CR1  &= ~TIM_CR1_CEN;
}

// Step 8: monotone Move-Ende-Zählung (DONE-Flankendetektion in app.cpp).
// last_result ist ein Level-Flag und bleibt auf Done/Homed stehen – daraus
// darf die Mainloop keinen "neuen DONE" ableiten. Die Generation hochzählen
// bei jedem end_move gibt dem Dispatcher eine saubere Flanke.
volatile uint32_t g_move_generation = 0;

uint32_t move_generation() { return g_move_generation; }

// Step 9: STOP-Anforderungs-Flag. Die Mainloop setzt es nur (request_stop());
// der TIM2-IRQ konsumiert es beim Eintritt in motion_irq und beendet den Move
// über end_move(). Damit gibt es genau EINEN Kontext, der current_move/timer_stop()
// beim Move-Ende aufruft (kein doppeltes end_move, kein Underwrite von
// active_motors).
volatile bool g_stop_requested = false;

void request_stop() {
    // Nur setzen, wenn wirklich ein Move läuft: sonst bliebe das Flag stale und
    // würde den NÄCHSTEN Move sofort abbrechen (erster IRQ nach movement_start).
    if (current_move != nullptr) g_stop_requested = true;
}

static void end_move(MoveResult r) {
    timer_stop();
    last_result  = r;
    current_move = nullptr;
    g_stop_requested = false; // Step 9: Stale-Flag-Schutz (natürliches Ende
// nach STOP-Wunsch -> Flag darf den nächsten Move nicht killen)
    g_move_generation++;   // Step 8: Flanke für die DONE-Detektion (zuletzt,
// damit last_result schon aktuell ist, wenn die Mainloop die Flanke sieht)
}

static uint32_t earliest_tick(Move* move) {
    bool found = false;
    uint32_t best = 0;
    for (int i = 0; i < 5; i++) {
        Motor* m = move->motors[i];
        if (m == nullptr || m->done) continue;
        if (!found || (int32_t)(m->next_tick - best) < 0) {
            best  = m->next_tick;
            found = true;
        }
    }
    return best;
}

bool move_busy() {
    return current_move != nullptr;
}

// Step 4: Zugang für den QUERY/STATUS-Handler (app.cpp) zum laufenden Move.
Move* active_move() {
    return current_move;
}

// Step 6: Persistierendes Homing-Flag (SET_HOMING, CMD 0x06). Designentscheidung:
// global + volatile in motion.cpp, weil ein Move-Objekt erst bei START existiert
// und das Flag laut Akzeptanz DONE/STOP überdauert. movement_start() kopiert es
// in Move::homing; der IRQ wertet move->homing && getDiag() aus.
volatile bool g_homing_enabled = false;

void set_homing_enabled(bool on) { g_homing_enabled = on; }
bool homing_enabled() { return g_homing_enabled; }

bool movement_start(Move* move) {
    if (current_move != nullptr) return false;

    // Step 6: globales Homing-Flag in den laufenden Move übernehmen.
    move->homing = homing_enabled();

    active_motors = 0;

    for (int i = 0; i < 5; i++) {
        Motor* motor = move->motors[i];
        if(motor==nullptr)  continue;
        if(motor->seg[0]==nullptr) {motor->done=true; continue;}
        motor->driver->setDir(motor->dir);
        motor->step_time = motor->jerk; // Initialize step time to jerk
        motor->next_tick = motor->jerk;
        motor->cur_seg = 0; // Start with the first segment
        motor->current_step = 0; // Reset current step
        motor->done = false; // Reset done flag
        active_motors++;
    }

    if (active_motors == 0) return false;

    last_result = MoveResult::Running;
    TIM2->CNT = 0;
    TIM2->CCR1 = earliest_tick(move);
    TIM2->SR  = 0;                 // evtl. altes Update-Flag löschen, sonst feuert er sofort

    std::atomic_signal_fence(std::memory_order_release);
    current_move = move;
    TIM2->DIER |= TIM_DIER_CC1IE;
    TIM2->CR1 |=TIM_CR1_CEN;
    return true;
}

extern "C" void motion_irq() {
    // Step 9: STOP-Anforderung der Mainloop? Move sofort beenden (Done).
    // end_move stoppt TIM2, setzt current_move=nullptr und zählt die
    // Generation hoch -> die Mainloop räumt die Segmente auf der Flanke ab.
    if (g_stop_requested) { g_stop_requested = false; end_move(MoveResult::Done); return; }
    Move* move = current_move;
    if(move==nullptr) {timer_stop(); return;}
    uint32_t now = TIM2->CNT;
    for(;;){
        for(int i =0; i<5; i++) {
            Motor* m = move->motors[i];
            if(m == nullptr || m->done) continue;
            if((int32_t)(now-m->next_tick)<0) continue;

            if (move->homing && m->driver->getDiag()) {          // Anschlag erreicht
                end_move(MoveResult::Homed);
                return;
            }

            Segment* s = m->seg[m->cur_seg];
            m->driver->toggleStep();
            m->step_time += s->delta;
            if (m->step_time < MIN_STEP_TIME) m->step_time = MIN_STEP_TIME;
            m->next_tick += m->step_time; 
            m->current_step++;

            if(m->current_step >= s->count) {
                m->cur_seg++;
                m->current_step = 0;
                if(m->cur_seg >= 8 || m->seg[m->cur_seg] == nullptr) {
                    m->done = true;
                    if( --active_motors == 0) {
                        end_move(MoveResult::Done);
                        return;
                    }
                }
            }
        }
        uint32_t next = earliest_tick(move);
        TIM2->CCR1 = next;

        now = TIM2->CNT;
        if((int32_t)(now-next)<0) return;
    }
}