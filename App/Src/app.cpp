#include "app.h"
#include "connect.hpp"
#include "steppers.hpp"

void app_init(void) {
  connect::init();
  stepper_init();
}

void app_loop(void) {
  // Test: Echo aller empfangenen Bytes, kein Protokoll.
  uint8_t buf[64];
  uint16_t n = connect::receive(buf, sizeof(buf));
  if (n > 0) {
    connect::send(buf, n);
  }
}