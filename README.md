# CAN-Driven Vehicle Monitoring and Driver Assistance System

## Overview
This project implements a three-node **CAN-Driven Vehicle Monitoring and Driver Assistance System** built on the **NXP LPC2129 (ARM7TDMI-S)** microcontroller and **MCP2551** high-speed CAN transceivers at **125 kbps**.

### System Nodes
1. **Main Node (`MainNode/`)**: Central dashboard controller. Continuously reads engine temperature via **DS18B20** (1-Wire), monitors **Mode Selection (EINT0)**, **Left Indicator (EINT1)**, and **Right Indicator (EINT2)** switches via external interrupts, displays real-time telemetry on a **20x4 HD44780 LCD**, and controls the dashboard buzzer.
2. **Indicator & Reverse Alert Node (`IndicatorReverseAlertNode/`)**: Dual-function peripheral node. In **Forward Mode**, drives 8 indicator LEDs (`P0.0–P0.7`) with directional scrolling (`P0.7 -> P0.0` for Left, `P0.0 -> P0.7` for Right) while disabling ultrasonic ranging. In **Reverse Mode**, measures obstacle distance using an **HC-SR05 / HC-SR04** ultrasonic sensor (`TRIG=P0.16`, `ECHO=P0.17`), drives local warning/stop alerts (buzzer on `P0.20`, STOP LED on `P0.19`), and transmits distance and status (`SAFE`, `WARNING`, `STOP`, `FAULT`) back to the Main Node.
3. **Fuel Node (`FuelNode/`)**: Sensor acquisition node. Reads the fuel level potentiometer via on-chip **ADC0 Channel 1 (`P0.28`)**, converts the 10-bit result into `0–100%`, transmits immediately whenever fuel changes by `>= 2%`, and sends a periodic keep-alive update every `1000 ms`.

---

## Summary of Bugs Identified & Fixed

1. **`can.c` Bitwise Precedence Bug (All 3 Nodes)**:
   - *Original*: `PINSEL1 &= (u32)~3 << ((25-16)*2);` — Due to C operator precedence, `~3` (`0xFFFFFFFC`) was shifted left by 18 bits, clearing bits `17:0` of `PINSEL1` instead of bits `19:18` (`P0.25`), corrupting other peripheral pin configurations.
   - *Fix*: Changed to `PINSEL1 &= ~((u32)3 << ((25 - 16) * 2));` so only bits `19:18` are masked before setting `RD1_PIN_0_25`.
2. **`MainNode/main.c` Blocking ISRs & CAN Transmission Inside Interrupts**:
   - *Original*: `eint0_isr`, `eint1_isr`, and `eint2_isr` executed `delay_ms(200)` and blocking `CAN1_Tx()` calls directly inside IRQ context, risking missed CAN frames, nested IRQ lockups, and race conditions on `C1TDA1`/`C1CMR`.
   - *Fix*: Replaced blocking ISR delays with non-blocking timestamp debounce (`sys_ms`) and deferred all `CAN1_Tx()` transmissions to the main loop via volatile flags (`mode_changed`, `ind_changed`).
3. **`MainNode/main.c` Single-Frame CAN RX Polling & 750ms Loop Stall**:
   - *Original*: Checked `if(READBIT(C1GSR, RBS_BIT))` once per 750ms DS18B20 conversion cycle, causing RX buffer overruns when both Fuel and Reverse status frames arrived back-to-back, and making LCD indicator blinking and switch response sluggish.
   - *Fix*: Changed to a `while(READBIT(C1GSR, RBS_BIT))` drain loop on a fast `100 ms` main loop cadence, scheduling DS18B20 temperature reads every `1.5 s` (`15` ticks) and validating `fuel_percent <= 100`.
4. **`MainNode/ds18b20.c` Signed 16-bit Temperature Sign-Extension**:
   - *Original*: `raw = (s32)((msb << 8) | lsb);` — On 32-bit ARM, shifting an `8-bit` `msb` left by 8 produces a positive `32-bit` integer (`0x0000FFxx`), turning sub-zero temperatures into `+4095°C` instead of negative values.
   - *Fix*: Cast through `s16` first (`raw = (s16)(((u16)msb << 8) | (u16)lsb);`) so negative Celsius readings sign-extend properly.
5. **`MainNode/main.c` Pin Map Comment vs Driver Mismatch**:
   - *Original*: `MainNode/main.c` header comments listed DS18B20 on `P0.11` (which conflicts with LCD `D3`), whereas `ds18b20.c` actually drives `P0.20`.
   - *Fix*: Synchronized the pin map documentation to `P0.20` across all files.
6. **`IndicatorReverseAlertNode/hcsr04.c` Echo Timeout Handling**:
   - *Original*: When `ECHO` stayed HIGH past `ECHO_END_TIMEOUT_LOOPS`, the loop exited with `break` and calculated a bogus distance from `end - start` instead of returning the `0xFFFF` out-of-range/fault sentinel.
   - *Fix*: Changed `break;` to `return 0xFFFF;` when the echo end timeout expires, and reset `pos_l`/`pos_r` animation indices whenever LEDs are turned off.
7. **`FuelNode/main.c` Double-Transmit & Missing Periodic Timer Logic**:
   - *Original*: Transmitted once on change, waited `500 ms`, and then unconditionally transmitted a second identical CAN frame every loop iteration regardless of whether fuel changed.
   - *Fix*: Implemented clean `100 ms` sampling with immediate CAN transmission when `|fuel - last_sent| >= 2%` and a `1000 ms` (`10`-tick) periodic keep-alive update, plus `can_ids.h` synchronization (`REV_STATUS_FAULT` added).

---

## CAN Bus Protocol Map (125 kbps, Standard 11-bit IDs)

| CAN ID | Direction | DLC | Payload (`Data1`) | Description |
| :--- | :--- | :---: | :--- | :--- |
| `0x100` | Fuel Node -> Main Node | `1` | `Bits[7:0]`: Fuel % (`0–100`) | Sent immediately on `>= 2%` change and every `1000 ms` |
| `0x200` | Main Node -> Indicator/Reverse Node | `1` | `Bits[7:0]`: Command Byte | `0x01`=FWD, `0x02`=REV, `0x10`=IND_OFF, `0x11`=LEFT, `0x12`=RIGHT |
| `0x300` | Indicator/Reverse Node -> Main Node | `3` | `Bits[7:0]`: Status<br>`Bits[23:8]`: Distance (cm) | Status: `0x01`=SAFE (`>100cm`), `0x02`=WARNING (`40–100cm`), `0x03`=STOP (`<40cm`), `0x04`=FAULT |

---

## Hardware Pin Connections (LPC2129)

### 1. Main Node
- **20x4 LCD (8-bit mode)**: `D0–D7` -> `P0.8–P0.15`, `RS` -> `P0.16`, `RW` -> `P0.17`, `EN` -> `P0.18`
- **DS18B20 Temperature Sensor**: `DQ` -> `P0.20` (with `4.7 kΩ` pull-up resistor to `3.3V/5V`)
- **Mode Selection Switch (`EINT0`)**: `P0.1` (Active LOW, falling-edge triggered)
- **Left Indicator Switch (`EINT1`)**: `P0.3` (Active LOW, falling-edge triggered)
- **Right Indicator Switch (`EINT2`)**: `P0.7` (Active LOW, falling-edge triggered)
- **Dashboard Buzzer**: `P0.19` (Active HIGH during `STOP` alert in Reverse Mode)
- **CAN1 Transceiver (MCP2551)**: `TD1` -> Dedicated `TD1` pin, `RD1` -> `P0.25`

### 2. Indicator & Reverse Alert Node
- **8 Indicator LEDs**: `P0.0–P0.7` (Active HIGH)
- **Reverse Alert (STOP) LED**: `P0.19` (Active HIGH)
- **Reverse Alert Buzzer**: `P0.20` (Intermittent in `WARNING`, Continuous in `STOP`)
- **HC-SR05 / HC-SR04 Ultrasonic Sensor**: `TRIG` -> `P0.16`, `ECHO` -> `P0.17`
- **CAN1 Transceiver (MCP2551)**: `TD1` -> Dedicated `TD1` pin, `RD1` -> `P0.25`

### 3. Fuel Node
- **Fuel Gauge Potentiometer**: Wiper -> `P0.28` (`AD0.1`, Channel `CH1`)
- **CAN1 Transceiver (MCP2551)**: `TD1` -> Dedicated `TD1` pin, `RD1` -> `P0.25`

---

## Build & Flashing Instructions (Keil uVision & Flash Magic)
1. Open the respective `.uvproj` project file in **Keil uVision** for each node (`MainNode`, `IndicatorReverseAlertNode`, `FuelNode`).
2. Verify all source files (`main.c`, `can.c`, `delay.c`, `pin_connect_block.c`, node-specific drivers, and `Startup.s`) are included in the target group and click **Rebuild All Target Files (`F7`)** to generate the `.hex` file.
3. Connect each LPC2129 board via USB-to-UART converter, open **Flash Magic**, select **LPC2129** (`12.000 MHz` crystal, `9600/38400 baud`), and flash each node's `.hex` binary.
4. Ensure `120 Ω` termination resistors (`RT`) are placed at both ends of the `CANH` / `CANL` bus before powering all three nodes.
