# DX-LR32 UART test mode

The test mode is selected by `DX_LR32_UART_TEST` in `Core/Src/main.c`.

- `1`: start the DX-LR32 radio console.
- `0`: start the existing measurement/network application.

The test build uses the two UARTs already present in this project:

| MCU UART | STM32 pins | Purpose | Format |
| --- | --- | --- | --- |
| USART1 | PB6 TX, PB7 RX | DX-LR32 module | 9600 baud, 8N1 |
| USART2 | PA2 TX, PA3 RX | PC terminal through ST-LINK VCP | 115200 baud, 8N1 |

USART1 is also used by the existing IKP RS-485 connection. Do not connect the IKP RS-485 transceiver while running this test firmware.

## Wiring

- MCU PB6 (USART1 TX) to module RX (pin 3).
- MCU PB7 (USART1 RX) to module TX (pin 4).
- Connect grounds.
- Power the radio within 3.3–5.5 V. Use a supply with enough current for transmission and place the recommended 100 uF and 0.1 uF capacitors near module VBAT.
- The module UART logic is 3.3 V. Do not drive its RX pin with 5 V logic.
- Connect a suitable 868 MHz antenna before transmitting.
- M0/M1 are not used by this firmware; the module's default `AT+SWITCH=0` mode selects operation through AT commands.

## Automatic link test

Both STM32 firmwares use the same test packet in transparent mode. The transmitter sends it immediately after boot and then every 10 seconds:

```text
N1D1V0.000P0.000E0I123456G300S42W55C3/9T1Z240517\r\n
```

The receiver checks the network ID, rank, zero potentials and presence of IKP fields. Accepted packets are printed in parsed form on its USART2 console; the receiver then sends `ACK,N1D1\r\n`. The transmitter prints the received ACK, or reports an ACK timeout after 3 seconds. Invalid lines are shown as rejected and do not receive an ACK.

Connect each board's USART2 to its own PC terminal at 115200 8N1. The radio UART on both boards is USART1 at 9600 8N1. Connect both radios on the same channel, air-rate level, transfer mode and key. Configure channel `12` (hexadecimal) for 868.15 MHz before running the firmware. The module defaults to 915.15 MHz, so its settings must be changed from an external USB-UART adapter or vendor configuration tool before the test. Keep the module in transparent mode.

The test mode no longer reads console commands. `DX_LR32_UART_TEST` in each `Core/Src/main.c` selects the test firmware; set it to `0` to build the existing application path.
