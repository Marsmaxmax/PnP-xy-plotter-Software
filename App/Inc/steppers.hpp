#pragma once
#include <cstdint>
#include "motion.h"  // Segment, Motor

void stepper_init(void);
void stepper_loop(void);

// Zugangsweg für den Command-Dispatcher (app.cpp) – Design Step 3:
// Die 5 Motor-Instanzen und ihr persistentes Segment-Storage liegen in
// steppers.cpp (dort werden auch die TMC2209-Driver erzeugt). motor_at(idx)
// liefert Motor 0..4, sonst nullptr. Geladene Segmente werden von app.cpp als
// Werte übergeben; set_motor_segments() kopiert sie in das persistente Storage
// und verdrahtet Motor::seg[8] darauf (nicht benutzte Einträge = nullptr).
Motor* motor_at(uint8_t idx);
bool  set_motor_segments(uint8_t idx, const Segment* src, uint8_t n_seg);