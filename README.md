# STM32 HID Gamepad Controller

A bare-metal USB HID gamepad implementation for the **STM32F746ZG** (Nucleo-144) board. The STM32 enumerates as a standard **Generic Gamepad** on the host PC — no drivers required — and streams real-time input from two analog joysticks and five digital buttons.

---

## Features

- **Zero-dependency USB HID stack** — custom implementation directly on top of the STM32 USB OTG FS peripheral registers, no STM32 USB middleware or HAL USB library
- **Dual analog joysticks** — 4-channel ADC with DMA in circular mode, 8-bit resolution
- **5 digital buttons** — A, B, X, Y and a user push-button mapped to the `+` button
- **D-Pad** — hat switch encoded in the HID report (neutral by default)
- **USB HID Report Descriptor** — compliant gamepad descriptor (axes, hat switch, 12 buttons)
- **216 MHz system clock** — full-speed PLL configuration from HSE (8 MHz bypass), including over-drive mode
- **Debug UART console** — USART3 at 115200 baud for real-time joystick values and USB enumeration traces
- **USB traffic analysis** — debugged using **Total Phase Data Center** USB protocol sniffer

---

## Hardware

| Component | Details |
|---|---|
| MCU | STM32F746ZG (Nucleo-144) |
| Joystick 1 | X → PC0 (ADC1 CH10) / Y → PC3 (ADC1 CH13) |
| Joystick 2 | X → PA5 (ADC1 CH5)  / Y → PA6 (ADC1 CH6)  |
| Button A | PC8 (active low, pull-up) |
| Button B | PC9 (active low, pull-up) |
| Button X | PC10 (active low, pull-up) |
| Button Y | PC11 (active low, pull-up) |
| Button `+` | PC13 (on-board user push-button) |
| LED Green | PB0 |
| LED Blue | PB7 — turns on after successful USB enumeration |
| LED Red | PB14 |
| Debug UART | USART3 TX→PD8 / RX→PD9 (AF7), 115200 baud |
| USB | USB OTG FS (CN13 micro-USB connector) |

---

## HID Report Format

Each USB interrupt transfer sends a **6-byte report** at 10 ms intervals (EP1 IN, interrupt mode):

| Byte | Bits | Field | Description |
|---|---|---|---|
| 0 | [7:0] | X  | Joystick 1 horizontal axis (0–255, center = 128) |
| 1 | [7:0] | Y  | Joystick 1 vertical axis (inverted, 0–255, center = 128) |
| 2 | [7:0] | Rx | Joystick 2 horizontal axis |
| 3 | [7:0] | Ry | Joystick 2 vertical axis (inverted) |
| 4 | [3:0] | D-Pad | Hat switch (neutral = `0x8`) |
| 4 | [4]   | B | Button B |
| 4 | [5]   | A | Button A |
| 4 | [7]   | X | Button X |
| 5 | [0]   | Y | Button Y |
| 5 | [6]   | − | Button Minus (unused) |
| 5 | [7]   | + | Button Plus (on-board user push-button) |

The Y axes are **inverted in software** (`4095 - raw_adc`) to match standard gamepad orientation where pushing up decreases the value.

---

## USB Enumeration Flow

The USB stack is implemented from scratch against the **USB OTG FS** peripheral. The enumeration sequence handled in the `USB_Setup_Packet_Handler` is:

```
USB Reset
  └─> GET_DESCRIPTOR (Device)
  └─> SET_ADDRESS
  └─> GET_DESCRIPTOR (Device)        ← repeated at new address
  └─> GET_DESCRIPTOR (Configuration)
  └─> GET_DESCRIPTOR (String × 3)    ← Manufacturer, Product, Serial
  └─> SET_CONFIGURATION
        └─> Configure EP1 IN (Interrupt, 64B, 10ms)
        └─> GET_DESCRIPTOR (Report)
        └─> SET_IDLE
        └─> SET_PROTOCOL
        └─> keyb_ready = 1           ← Blue LED turns on, reports start
```

The device presents itself with VID `0x1209` / PID `0x0001` (pid.codes open allocation) and the product string **"Generic Gamepad"**.

---

## Project Structure

```
STM32_HID_Controller/
├── app/
│   └── src/
│       ├── main.c          # System init, main loop, input polling
│       ├── usb.c           # Full USB HID stack (OTG FS bare-metal)
│       └── usb.h           # USB structs, descriptors, API
├── bsp/
│   └── src/
│       ├── bsp.c           # GPIO, ADC+DMA, USART3 init & drivers
│       └── bsp.h           # BSP API and pin definitions
├── cmsis/                  # CMSIS device headers
├── Debug_STM32F746ZG_FLASH.ld   # Linker script
└── .cproject / .project    # STM32CubeIDE project files
```

---

## Build & Flash

The project is configured for **STM32CubeIDE** (Eclipse-based).

1. Clone the repository:
   ```bash
   git clone https://github.com/lucasmusumeci/STM32_HID_Controller.git
   ```
2. Open STM32CubeIDE → **File > Import > Existing Projects into Workspace** → select the cloned folder.
3. Build with **Ctrl+B**.
4. Flash via the on-board ST-Link: **Run > Debug** or **Run > Run**.

> The debug UART (USART3, 115200 8N1) outputs joystick ADC values and USB enumeration events. Connect a serial terminal to the ST-Link VCP to observe them.

---

## Debugging

USB traffic was captured and analyzed with **[Total Phase Data Center](https://www.totalphase.com/products/data-center-software/)** using a Total Phase Beagle USB protocol analyzer. This was instrumental in:

- Verifying the correctness of the device/configuration/HID descriptors
- Inspecting the full enumeration sequence frame by frame
- Validating the HID interrupt report payload and timing

---

## Implementation Notes

- **No HAL, no USB middleware** — all peripheral registers are accessed directly via CMSIS structs (`USB_OTG_GlobalTypeDef`, `USB_OTG_DeviceTypeDef`, `USB_OTG_INEndpointTypeDef`).
- **ADC + DMA** — ADC1 runs in continuous scan mode on 4 channels, transferring results to `adc_dma_buffer[4]` via DMA2 Stream 0 in circular mode. The main loop reads the buffer directly without synchronization overhead.
- **Clock tree** — HSE bypass (8 MHz from ST-Link) → PLL (M=8, N=432, P=2, Q=9) → SYSCLK = 216 MHz, USB clock = 48 MHz (PLLQ).
- **TX busy flag** — `g_usb.tx_busy` prevents re-entrant FIFO writes; the flag is cleared in the EP1 transfer-complete interrupt.

---

## License

This project is provided as-is for educational purposes. STM32 CMSIS headers are subject to STMicroelectronics licensing terms.
