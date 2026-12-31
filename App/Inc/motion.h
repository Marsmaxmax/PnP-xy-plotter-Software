#pragma once
#include <cstdint>
class TMC2209;

struct Segment {
    uint32_t count; //Number of steps in this seg
    int32_t delta; 
};

struct Motor { //no n_steps. if no movement segments will trigger no toggle step.
    TMC2209* driver;
    Segment* seg[8];
    uint8_t cur_seg; 
    uint32_t jerk; //in tick/step inital speed so starting value so the time betwween steps doesnt start at infinity. also time from 0 for first step
    int32_t step_time; //in tick/step time between steps. so the speed of the motor. this is the value that will be changed by the segments. set to jerk in movement_start
    uint32_t current_step; //Current step in this seg
    uint32_t next_tick;
    bool dir;
    bool done;
};

struct Move{
    Motor* motors[5];
    bool homing = false;
};


enum class MoveResult : uint8_t { Running, Done, Homed };
extern volatile MoveResult last_result;
uint32_t steps_done(const Motor* m);
bool movement_start(Move* move);
// Step 3: true während ein Move läuft (current_move != nullptr).
// Busy-Regeln aus NOTES.md; wird ab Step 7 (START) ebenfalls genutzt.
bool move_busy();

// Step 8: Monotone Zählung über alle Move-Enden (end_move in motion.cpp).
// DONE-Detektion im Dispatcher (app.cpp): ein neuer DONE wird nur gesendet,
// wenn sich die Generation seit dem START geändert hat -> kein Doppel-DONE
// durch das Level-Flag last_result (das auf Done/Homed stehen bleibt).
uint32_t move_generation();

// Step 4: Pointer auf den gerade laufenden Move (nullptr, wenn keiner läuft).
// Wird vom QUERY/STATUS-Handler gelesen.
Move* active_move();

// Step 9: STOP (CMD 0x08). Die Mainloop setzt damit nur ein volatile Flag;
// der TIM2-IRQ konsumiert es beim Eintritt und beendet den Move über end_move()
// (MoveResult::Done, Generation++ -> Flanke für die Mainloop). So gibt es keine
// parallelen timer_stop()/Zeiger-Cleanup-Aufrufe aus beiden Kontexten.
// request_stop() setzt das Flag NUR wenn ein Move läuft (kein Stale-Flag, das
// den nächsten Move sofort abbrechen würde).
void request_stop();

// Step 6: Persistierendes Homing-Flag (SET_HOMING, CMD 0x06). Lebt global in
// motion.cpp (volatile), weil es ein Move-Objekt nur ab START gibt. Überlebt
// DONE/STOP (Löschen bei DONE/STOP gilt laut NOTES.md nur für Segmente).
// movement_start() kopiert es beim Start in Move::homing; der Move-IRQ endet
// dann bei driver->getDiag() mit MoveResult::Homed.
void set_homing_enabled(bool on);
bool homing_enabled();


#ifdef __cplusplus
extern "C" {
#endif
void tick();
#ifdef __cplusplus
}
#endif