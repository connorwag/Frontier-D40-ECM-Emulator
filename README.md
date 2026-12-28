# Frontier D40 ECM emulator (M5Stack Dial)

Sends the CAN messages of a 2014 Nissan Frontier's engine computer (ECM), so the
factory dash and ABS/VDC keep working with the ECM unplugged. It is a test tool
for an EV conversion, used to find out which messages the truck needs.

Tested on one truck: 2014 Frontier D40, 2WD, 4.0 V6, 5-speed automatic. It was
parked with the engine off. Nothing has been tested while driving.

With the ECM unplugged and the emulator running, there are no ABS, VDC or airbag
warnings, and these work: tachometer, temperature gauge, check engine light,
radiator fan (low and high), and the P/R/N/D display with the gearbox computer
also unpowered.

The final controller for the conversion will be a ZombieVerter. Its Frontier
vehicle type is on the
[frontier-d40 branch](https://github.com/connorwag/Stm32-vcu/tree/frontier-d40).

## Safety

- **Only use this with the ECM unplugged and the engine not running.** Two
  devices sending the same messages will conflict.
- Transmitting is always off at power-up. If the emulator sees a real ECM on the
  bus, it stops and stays off until you press the button.
- The radiator fan can start at any time. Keep hands and tools clear.

## Hardware

- M5Stack Dial (ESP32-S3)
- CAN transceiver with 3.3 V logic, on Port B

| Dial pin | Transceiver |
|---|---|
| G2 | TX (CTX / TXD) |
| G1 | RX (CRX / RXD) |

To use other pins, change `CAN_TX_PIN` and `CAN_RX_PIN` at the top of
[src/main.cpp](src/main.cpp).

Connect CAN-H to OBD pin 6 and CAN-L to OBD pin 14. The bus runs at 500 kbps.

**Termination:** the ECM contains one of the bus's two 120 ohm resistors.
Unplugging it leaves 120 ohm between pins 6 and 14, so add a 120 ohm resistor
there, or use a transceiver board that has one. With the key off, it should
measure about 60 ohm.

## Build and flash

Install [PlatformIO](https://platformio.org/), connect the Dial by USB, then run:

```
pio run -t upload
pio device monitor
```

## Controls

| Action | Result |
|---|---|
| Short press | Start or stop transmitting |
| Turn | Set RPM, 0 to 3000 in steps of 50 |
| Hold about 1 s | Open or close the menu |

In the menu, turn to select and short press to change. Settings are not saved at
power-off.

| Item | Options | What it does |
|---|---|---|
| TX | ON / OFF | Start or stop transmitting |
| MODE | IDLE / KEY-ON | Warm idle, or key on with the engine off |
| CEL | AUTO / ON / OFF | Check engine light. AUTO follows MODE |
| FAN | OFF / 1 / 2 / 3 | Radiator fan: 1 low, 2 high. 3 seemed the same as 2 |
| TEMP | AUTO / 40 to 120 | Coolant temperature in degC. AUTO follows MODE |
| GEAR | OFF / P / R / N / D | Gear display, for use with the gearbox computer unpowered. BUSY means the real gearbox is on the bus, so nothing is sent |
| 160 ... 421 | ON / OFF | Turns each message on or off |

The screen shows the transmit state, RPM, VDC status, messages received per
second and CAN health. A status line goes to USB serial once a second at
115200 baud, plus a line for each change.

## Messages sent

B0 is the first byte.

| ID | Every | Main content | If it is missing |
|---|---|---|---|
| 0x160 | 10 ms | Engine load values | No VDC fault in 13 s |
| 0x180 | 10 ms | B0-B1 = rpm x 8, drives the tachometer | VDC fault after about 2 s, until the next key cycle |
| 0x182 | 10 ms | Probably an engine load value | No VDC fault in 14 s |
| 0x1F9 | 10 ms | B0 bits 7-6 = fan, B0 bit 5 = engine running | Radiator fan runs |
| 0x551 | 100 ms | B0 = degC + 40, B3 bit 5 = check engine light | Check engine light comes on |
| 0x580 | 100 ms | Follows RPM | No VDC fault in 20 s |
| 0x6E2 | 100 ms | Not decoded | No VDC fault in 14 s |
| 0x174 | 10 ms | Gearbox range. The gear display does not need it | - |
| 0x421 | 60 ms | B0 = gear display: 08 P, 10 R, 18 N, 20 D | Gear display goes blank |

The last two come from the gearbox computer and are only sent when a gear is
picked. Bytes that are not decoded are copied from logs of the stock truck.

The emulator also reads 0x354 B4, the VDC status from the ABS unit: `00` normal,
`2A` self-test for about 2 s after key-on, `A0` ECM missing.

[frontier_d40_2014.dbc](frontier_d40_2014.dbc) describes these and the other
messages decoded so far, and marks what is unconfirmed. Log files named in the
code and the DBC are not included here.

## License

[MIT](LICENSE)
