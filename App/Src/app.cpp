#include "app.h"
#include "connect.hpp"
#include "steppers.hpp"

void app_init(void) {
  connect::init();
  stepper_init();
}

void app_loop(void) {
  // Test: Echo aller empfangenen Bytes, kein Protokoll.
  // Non-blocking: nur Bytes aus dem Ringpuffer ziehen, wenn TX frei ist.
  // Bei Dauer-TX-Busy staut sich der RX-Ringpuffer an (usb_rx_push verwirft bei Überlauf).
  if (connect::tx_ready()) {
    uint8_t buf[64];
    uint16_t n = connect::receive(buf, sizeof(buf));
    if (n > 0) {
      connect::send(buf, n);
    }
  }
}