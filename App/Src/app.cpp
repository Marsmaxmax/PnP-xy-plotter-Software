#include "app.h"
#include "connect.hpp"
#include "steppers.hpp"

// Kommandos (Host-Seite definiert dieselben Werte in main.py)
constexpr uint8_t CMD_ECHO = 0x01;
constexpr uint8_t CMD_ECHO_REPLY = 0x81;   // Board -> Host

void app_init(void) {
  connect::init();
  stepper_init();
}

void app_loop(void) {
  // Test: Echo aller empfangenen Frames (Payload 1:1 zurück), kein weiteres Protokoll.
  static uint8_t payload[512];
  uint16_t n = connect::receive_frame(payload, sizeof(payload));
  if (n > 0) {
    connect::send_frame(CMD_ECHO_REPLY, payload, n);
  }
}