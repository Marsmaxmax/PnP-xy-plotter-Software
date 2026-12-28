# NOTES – USB/CDC & Transport-Lage

## USB-Library
- ST STM32_USB_Device_Library (CubeMX-Middleware), CDC-Klasse:
  - Core: `Middlewares/ST/STM32_USB_Device_Library/Core` (usbd_core, usbd_ctlreq, usbd_ioreq)
  - Klasse CDC: `.../Class/CDC` (usbd_cdc.c)
  - Board-Glue: `USB_Device/Target/usbd_conf.c` (HAL PCD -> USBD_LL_*), `USB_Device/App/usb_device.c`, `usbd_desc.c`, `usbd_cdc_if.c`
- Device-Handle: `hUsbDeviceFS`, IRQ: `USB_UCPD1_2_IRQn` (Priority 2), EPs: 0x00 CTRL, 0x01 OUT, 0x81 IN.

## Clocks / Pins
- USB-Clock: HSI48 als Periph-CLK (`RCC_USBCLKSOURCE_HSI48` in `HAL_PCD_MspInit`, usbd_conf.c).
- HSI48 wird über CRS auf USB-SOF synchronisiert (`SystemClock_Config` in main.c, HAL_RCCEx_CRSConfig, Source=USB).
- Pins: PA11 (DM) / PA12 (DP) – vom PCD-Peripheral verwaltet, keine GPIO-Konfiguration nötig/nüchzig.
- VddUSB: wird in `HAL_PCD_MspInit` (usbd_conf.c) via `HAL_PWREx_EnableVddUSB()` aktiviert (PWR-CLK davor ggf._enable).

## Transport (seit CAN-Entfernung)
- `connect::init/send/receive` in App/Src/connect.cpp: RX-Ringpuffer 1024 B (ISR->Loop), TX direkt via `CDC_Transmit_FS` (non-blocking, false wenn busy).
- RX-Hook: `CDC_Receive_FS` -> `usb_rx_push()` (extern "C", implementiert in connect.cpp).
- CAN komplett entfernt (can_backend.cpp, config.hpp, Core fdcan.c/h, Build-Einträge).
  ACHTUNG: CubeMX-Regenerieren aus test.ioc bringt FDCAN zurück – dann FDCAN in CubeMX deaktivieren oder diese Löschungen erneut vornehmen.