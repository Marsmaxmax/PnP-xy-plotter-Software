#include "connect.hpp"
#include "config.hpp"
#include "usbd_cdc_if.h"
#include "usbd_def.h"

extern "C" USBD_HandleTypeDef hUsbDeviceFS;

// wird aus CDC_Receive_FS (usbd_cdc_if.c) aufgerufen
extern "C" void usb_rx_push(const uint8_t *d, uint32_t n)
{
    if constexpr (CONN_TYPE == ConnType::USB) connect::rx_push(d, n);
}

namespace backend_usb {

static uint8_t tx_buf[64];   // muss stabil bleiben, bis der Transfer fertig ist

bool tx_ready()
{
    auto *h = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return h != nullptr && h->TxState == 0;
}

bool tx(const uint8_t *d, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) tx_buf[i] = d[i];
    return CDC_Transmit_FS(tx_buf, len) == USBD_OK;
}

}