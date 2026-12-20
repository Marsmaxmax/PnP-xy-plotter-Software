#include "connect.hpp"
#include "config.hpp"
#include "main.h"

extern FDCAN_HandleTypeDef hfdcan1;

namespace {
    constexpr uint32_t ID_HOST_TO_BOARD = 0x100;   // Platzhalter, später sauber im ID-Plan festlegen
    constexpr uint32_t ID_BOARD_TO_HOST = 0x101;

    // FD erlaubt nur bestimmte Längen. Alles dazwischen wird mit Nullen aufgefüllt.
    uint32_t dlc_for(uint16_t len, uint8_t &padded)
    {
        static const struct { uint8_t bytes; uint32_t dlc; } t[] = {
            {0,FDCAN_DLC_BYTES_0},{1,FDCAN_DLC_BYTES_1},{2,FDCAN_DLC_BYTES_2},{3,FDCAN_DLC_BYTES_3},
            {4,FDCAN_DLC_BYTES_4},{5,FDCAN_DLC_BYTES_5},{6,FDCAN_DLC_BYTES_6},{7,FDCAN_DLC_BYTES_7},
            {8,FDCAN_DLC_BYTES_8},{12,FDCAN_DLC_BYTES_12},{16,FDCAN_DLC_BYTES_16},{20,FDCAN_DLC_BYTES_20},
            {24,FDCAN_DLC_BYTES_24},{32,FDCAN_DLC_BYTES_32},{48,FDCAN_DLC_BYTES_48},{64,FDCAN_DLC_BYTES_64},
        };
        for (auto &e : t) if (e.bytes >= len) { padded = e.bytes; return e.dlc; }
        padded = 64; return FDCAN_DLC_BYTES_64;
    }
}

namespace backend_can {

void init()
{
    FDCAN_FilterTypeDef f{};
    f.IdType       = FDCAN_STANDARD_ID;
    f.FilterIndex  = 0;
    f.FilterType   = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1    = ID_HOST_TO_BOARD;
    f.FilterID2    = 0x7FF;                        // exakter Treffer
    HAL_FDCAN_ConfigFilter(&hfdcan1, &f);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan1);
}

bool tx_ready() { return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0; }

bool tx(const uint8_t *d, uint16_t len)
{
    uint8_t buf[64] = {0};
    uint8_t padded = 0;
    for (uint16_t i = 0; i < len; i++) buf[i] = d[i];

    FDCAN_TxHeaderTypeDef h{};
    h.Identifier          = ID_BOARD_TO_HOST;
    h.IdType              = FDCAN_STANDARD_ID;
    h.TxFrameType         = FDCAN_DATA_FRAME;
    h.DataLength          = dlc_for(len, padded);
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch       = FDCAN_BRS_ON;          // an CubeMX-Einstellung anpassen
    h.FDFormat            = FDCAN_FD_CAN;
    h.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    h.MessageMarker       = 0;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, buf) == HAL_OK;
}

}

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (!(RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)) return;
    FDCAN_RxHeaderTypeDef h;
    uint8_t data[64];
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &h, data) != HAL_OK) break;
        if constexpr (CONN_TYPE == ConnType::CAN)
            connect::rx_push(data, h.DataLength >> 16);   // DLC-Code -> Byteanzahl: siehe Hinweis unten
    }
}