# 🚗 CAN-Driven Vehicle Monitoring and Driver Assistance System

An embedded systems project built on a three-node **NXP LPC2129 (ARM7TDMI-S)** microcontroller network interconnected via **MCP2551** high-speed CAN transceivers at **$125\text{ kbps}$**. The system continuously monitors **engine temperature** using a **DS18B20** 1-Wire digital sensor and **fuel level percentage** via an on-chip **10-bit ADC**, manages **directional turn-signal indicators** in Forward Mode, performs **HC-SR05 ultrasonic reverse obstacle detection** with tiered audio/visual alerts (`SAFE`, `WARNING`, `STOP`) in Reverse Mode, and displays real-time vehicle telemetry on a centralized **20×4 character LCD** dashboard.

---

## 📑 Table of Contents

1. [Project Overview / Purpose](#-project-overview--purpose)
2. [Features and Functionality](#-features-and-functionality)
3. [Repository Structure](#-repository-structure)
4. [System Architecture (Block Diagram)](#-system-architecture-block-diagram)
5. [Flow Chart & Execution Logic](#-flow-chart--execution-logic)
6. [CAN Bus Protocol Map](#-can-bus-protocol-map)
7. [Hardware Details](#-hardware-details)
8. [Pin Mapping (All Three Nodes)](#-pin-mapping-all-three-nodes)
9. [Software Setup & Build Instructions](#-software-setup--build-instructions)
10. [Driver Controls & Dashboard Usage Guide](#-driver-controls--dashboard-usage-guide)
11. [Testing Instructions](#-testing-instructions)
12. [Troubleshooting Guidelines](#-troubleshooting-guidelines)
13. [Real-Time Use Cases](#-real-time-use-cases)
14. [Application Screenshots / Output Results](#-application-screenshots--output-results)
15. [Project Submission Checklist](#-project-submission-checklist)
16. [Author](#-author)

---

## 🎯 Project Overview / Purpose

### Objective

Modern automotive electronics rely on deterministic, noise-immune serial buses to connect distributed Electronic Control Units (ECUs) for powertrain monitoring and driver assistance. This project implements a **three-node CAN-based automotive monitoring and reverse-aid prototype** on NXP LPC2129 ARM7 microcontrollers that acquires vehicle sensor data across separate ECUs, exchanges real-time status and command frames over a terminated differential CAN bus (`CANH` / `CANL`), and presents a unified dashboard interface to the driver.

### Problem Addressed

- Point-to-point wiring between dashboard displays, rear ultrasonic sensors, lighting controllers, and fuel tank senders increases harness complexity and susceptibility to electromagnetic interference.
- Polling-only switch interfaces miss brief driver inputs during sensor conversion windows.
- Ultrasonic echo timeouts must be distinguished from clear-road distances so a disconnected or obstructed rear sensor triggers a fault warning rather than a false `SAFE` indication.

### Scope

The system is a **distributed three-node CAN prototype** comprising:

- **Main Node (Central Dashboard ECU):**
  - Reads **Engine Temperature ($^\circ\text{C}$)** from a **DS18B20** digital thermometer over a bit-banged 1-Wire interface (`P0.20`).
  - Monitors **Mode Selection (`EINT0` on `P0.1`)**, **Left Indicator (`EINT1` on `P0.3`)**, and **Right Indicator (`EINT2` on `P0.7`)** switches via falling-edge external interrupts with non-blocking timestamp debounce.
  - Renders live telemetry, custom CGRAM fuel-gauge icons (5 levels), and blinking directional arrows on a **20×4 HD44780 LCD** (8-bit parallel mode), while mirroring critical `STOP` alerts on a local buzzer (`P0.19`).
- **Indicator & Reverse Alert Node (Rear / Lighting ECU):**
  - In **Forward Mode**, disables ultrasonic ranging and drives **8 indicator LEDs (`P0.0–P0.7`)** with one-by-one scrolling animations (**right-to-left `P0.7 -> P0.0`** for Left Indication; **left-to-right `P0.0 -> P0.7`** for Right Indication).
  - In **Reverse Mode**, disables indicator animations and measures rear obstacle distance using an **HC-SR05 / HC-SR04** ultrasonic sensor (`TRIG = P0.16`, `ECHO = P0.17`) timed via **Timer0** ($1\text{ }\mu\text{s}$ resolution).
  - Evaluates distance against `SAFE` ($> 100\text{ cm}$), `WARNING` ($40\text{–}100\text{ cm}$), and `STOP` ($< 40\text{ cm}$) limits, driving a local buzzer (`P0.20`) and Reverse Alert LED (`P0.19`), and transmits distance + status back to the Main Node over CAN (`0x300`).
- **Fuel Node (Fuel Tank Sender ECU):**
  - Samples the fuel-gauge potentiometer on **ADC0 Channel 1 (`P0.28`)**, scales the 10-bit digital reading to **$0\text{–}100\%$**, transmits an immediate CAN update (`0x100`) whenever fuel changes by $\ge 2\%$, and sends a periodic keep-alive update every **$1000\text{ ms}$**.

**Out of scope (by design, for this educational prototype):** OBD-II / J1939 higher-layer diagnostics, CAN error-passive bus-off recovery state machines, automotive 12 V load-dump protection, and multi-sensor ultrasonic arrays.

---

## ✨ Features and Functionality

| Feature | Description |
| :--- | :--- |
| **Three-Node Distributed CAN Network** | Operates at **$125\text{ kbps}$** (`BRP = 8`, $15\text{ TQ}$, $70\%$ sample point) using LPC2129 on-chip CAN1 controllers and MCP2551 transceivers over a $120\text{ }\Omega$ terminated twisted-pair bus. |
| **Engine Temperature Monitoring (1-Wire)** | Reads 12-bit signed temperature values from a DS18B20 sensor (`P0.20`) with presence detection and `-999` (`TEMP:ERR`) open-wire fault reporting. |
| **Event-Driven + Periodic Fuel Telemetry** | Converts 10-bit ADC0 readings (`P0.28`) into $0\text{–}100\%$, transmitting immediately on $\ge 2\%$ delta and periodically every $1.0\text{ s}$ as a heartbeat. |
| **External Interrupt Driver Controls** | Uses `EINT0`, `EINT1`, and `EINT2` with $200\text{ ms}$ non-blocking timestamp debounce and deferred `main()` CAN transmission for deterministic responsiveness. |
| **Directional Scrolling Turn Indicators** | Scrolls 8 LEDs right-to-left (`P0.7 -> P0.0`) for Left Indication and left-to-right (`P0.0 -> P0.7`) for Right Indication in Forward Mode, mirrored by blinking CGRAM arrows on the 20×4 LCD. |
| **Hardware-Timed Ultrasonic Reverse Aid** | Uses Timer0 at $1\text{ MHz}$ ($1\text{ }\mu\text{s}$ tick) to capture HC-SR05 echo pulse widths ($\text{cm} = \mu\text{s} / 58$) with start/end timeout detection (`REV_STATUS_FAULT`). |
| **Tiered Reverse Alert Thresholds** | Drives silent `SAFE` ($> 100\text{ cm}$), intermittent-buzzer `WARNING` ($40\text{–}100\text{ cm}$), and continuous-buzzer + STOP LED `STOP` ($< 40\text{ cm}$) states across both rear and dashboard nodes. |
| **20×4 LCD Dashboard with Custom Icons** | Displays Temperature, Fuel % with a 5-stage CGRAM fuel-tank bar icon, Vehicle Mode / Reverse Distance & Status, and blinking Left/Right arrows. |

---

## 📁 Repository Structure

```text
CAN_Vehicle_Monitoring_System/
├── README.md                               # Complete project documentation (this file)
├── CAN_Vehicle_Monitoring_System_Report.pdf # Engineering report, bug audit & pin reference
├── MainNode/                               # Central Dashboard ECU (LPC2129)
│   ├── main.uvproj                         # Keil µVision project file
│   ├── Startup.s                           # ARM7 startup, IRQ vector & PLL clock setup
│   ├── main.c                              # Dashboard scheduler, EINT0/1/2 ISRs & 20x4 LCD UI
│   ├── ds18b20.c / ds18b20.h               # Bit-banged 1-Wire DS18B20 temperature driver
│   ├── lcd.c / lcd.h / lcd_defines.h       # 20x4 HD44780 8-bit LCD & CGRAM icon driver
│   ├── can.c / can.h / can_defines.h       # CAN1 controller init, Tx & Rx driver (125 kbps)
│   ├── can_ids.h                           # Shared CAN standard IDs, commands & status codes
│   ├── pin_connect_block.c / .h            # PINSEL0/PINSEL1 peripheral pin multiplexer
│   ├── delay.c / delay.h                   # Microsecond/millisecond delay routines
│   └── defines.h / pin_func_defines.h / types.h
├── IndicatorReverseAlertNode/              # Indicator & Reverse Obstacle ECU (LPC2129)
│   ├── indicatorupdate.uvproj              # Keil µVision project file
│   ├── Startup.s                           # ARM7 startup & PLL clock setup
│   ├── main.c                              # Mode state machine, LED scroller & alert logic
│   ├── hcsr04.c / hcsr04.h                 # HC-SR05/04 ultrasonic driver using Timer0 (1us)
│   ├── can.c / can.h / can_defines.h       # CAN1 controller driver
│   ├── can_ids.h                           # Shared CAN standard IDs, commands & status codes
│   └── pin_connect_block.c / delay.c / defines.h / types.h
└── FuelNode/                               # Fuel Level Sender ECU (LPC2129)
    ├── fuel.uvproj                         # Keil µVision project file
    ├── Startup.s                           # ARM7 startup & PLL clock setup
    ├── main.c                              # ADC fuel % scaling, delta trigger & 1s keep-alive
    ├── ADC.c / ADC.h / ADC_defines.h       # On-chip 10-bit ADC0 driver (AD0.1 / P0.28)
    ├── can.c / can.h / can_defines.h       # CAN1 controller driver
    ├── can_ids.h                           # Shared CAN standard IDs, commands & status codes
    └── pin_connect_block.c / delay.c / defines.h / types.h
```

### Key Files at a Glance

| File | Node | Responsibility |
| :--- | :--- | :--- |
| `MainNode/main.c` | Main Node | Coordinates EINT0/1/2 switch interrupts, CAN message dispatch/drain, periodic DS18B20 polling, 20×4 LCD rendering, and dashboard buzzer control. |
| `MainNode/ds18b20.c` | Main Node | Implements 1-Wire reset, presence check, scratchpad read, and signed 16-bit Celsius conversion on `P0.20`. |
| `MainNode/lcd.c` | Main Node | Drives the 20×4 LCD (`0x80`, `0xC0`, `0x94`, `0xD4` DDRAM offsets) and loads custom CGRAM fuel-gauge and arrow icons. |
| `IndicatorReverseAlertNode/main.c` | Indicator & Reverse | Switches between Forward Mode (8-LED directional scrolling) and Reverse Mode (ultrasonic ranging, buzzer/STOP LED alerts, and CAN status reporting). |
| `IndicatorReverseAlertNode/hcsr04.c` | Indicator & Reverse | Generates a $10\text{ }\mu\text{s}$ `TRIG` pulse on `P0.16` and timestamps `ECHO` (`P0.17`) edges using Timer0 at $1\text{ }\mu\text{s}$ tick resolution. |
| `FuelNode/main.c` | Fuel Node | Reads `CH1` (`P0.28`), scales to $0\text{–}100\%$, and transmits `CAN_ID_FUEL_LEVEL` on $\ge 2\%$ change or every $1000\text{ ms}$. |
| `can.c` & `can_ids.h` | All 3 Nodes | Configures `RD1 (P0.25)`, acceptance filter bypass (`AFMR`), $125\text{ kbps}$ bit timing (`C1BTR`), and shared CAN message identifiers. |

---

## 🧩 System Architecture (Block Diagram)

```text
+---------------------------------------+         +-----------------------------------------------+
|               MAIN NODE               |         |     INDICATOR & REVERSE ALERT NODE            |
|          (NXP LPC2129 ECU)            |         |              (NXP LPC2129 ECU)                |
|                                       |         |                                               |
|  [20x4 LCD] <---- P0.8..P0.18         |         |  [8 Indicator LEDs] <--- P0.0..P0.7           |
|  [DS18B20]  ----> P0.20 (1-Wire)      |         |    - Left : Scroll Right -> Left (P0.7..P0.0) |
|  [Mode SW]  ----> P0.1  (EINT0)       |         |    - Right: Scroll Left -> Right (P0.0..P0.7) |
|  [L.I SW]   ----> P0.3  (EINT1)       |         |  [STOP Alert LED]   <--- P0.19                |
|  [R.I SW]   ----> P0.7  (EINT2)       |         |  [Alert Buzzer]     <--- P0.20                |
|  [Buzzer]   <---- P0.19               |         |  [HC-SR05 Sensor]   <--> P0.16(TRIG)/P0.17(ECHO)
|                                       |         |                                               |
|  [On-Chip CAN1 Controller]            |         |  [On-Chip CAN1 Controller]                    |
|     TD1 / RD1 (P0.25)                 |         |     TD1 / RD1 (P0.25)                         |
+-------------------+-------------------+         +-----------------------+-----------------------+
                    |                                                     |
             [MCP2551 Transceiver]                                 [MCP2551 Transceiver]
                    |                                                     |
   [RT 120Ω] =======+====================== CANH =========================+======= [RT 120Ω]
   [RT 120Ω] =======+====================== CANL =========================+======= [RT 120Ω]
                                              |
                                    [MCP2551 Transceiver]
                                              |
                              +---------------+---------------+
                              |   TD1 / RD1 (P0.25)           |
                              |  [On-Chip CAN1 Controller]    |
                              |                               |
                              |  [Fuel Gauge Pot] --> P0.28   |
                              |                     (AD0.1)   |
                              |                               |
                              |          FUEL NODE            |
                              |      (NXP LPC2129 ECU)        |
                              +-------------------------------+
```

**Signal & Data Flow:**

- **Fuel Node $\rightarrow$ Main Node (`ID 0x100`):** Continuously samples the analog fuel potentiometer (`AD0.1`), converts it to $0\text{–}100\%$, and broadcasts fuel percentage frames immediately on $\ge 2\%$ change or every $1\text{ s}$.
- **Main Node $\rightarrow$ Indicator & Reverse Alert Node (`ID 0x200`):** Captures Mode (`EINT0`), Left Indicator (`EINT1`), and Right Indicator (`EINT2`) switch presses and transmits mode/indicator commands over CAN.
- **Indicator & Reverse Alert Node $\rightarrow$ Main Node (`ID 0x300`):** While in Reverse Mode, measures obstacle distance with the HC-SR05 sensor, drives local buzzer/STOP LED alerts, and streams status (`SAFE`, `WARNING`, `STOP`, `FAULT`) plus 16-bit distance ($\text{cm}$) back to the Main Node.

---

## 🔄 Flow Chart & Execution Logic

```text
[Power-Up / Reset on All 3 LPC2129 Nodes]
                    │
                    ▼
[PLL0 Locks CCLK = 60 MHz, PCLK = 15 MHz]
[Init CAN1 @ 125 kbps (AFMR Bypass Enabled)]
                    │
     ┌──────────────┼──────────────────────────────┐
     ▼              ▼                              ▼
[MAIN NODE]   [INDICATOR/REV NODE]            [FUEL NODE]
Init LCD,     Init LEDs, Buzzer,              Init ADC0 (CH1)
DS18B20,      Timer0 & HC-SR05                     │
EINT0/1/2          │                               ▼
     │             ▼                          Read AD0.1 -> Fuel %
     │        Drain CAN RX (0x200)                 │
     │             │                          Delta >= 2% OR 1s?
     │        ┌────┴────┐                     ├── Yes -> CAN Tx (0x100)
     │        ▼         ▼                     └── No  -> Delay 100 ms
     │     [FWD]     [REV]
     │     Scroll    Measure HC-SR05
     │     L/R LEDs  SAFE / WARN / STOP
     │     (No Sonar) Drive Buzzer & LED
     │               CAN Tx Status (0x300)
     ▼
Drain CAN RX (0x100 Fuel %, 0x300 Rev Status)
Tx Pending Mode/Indicator Cmd (0x200)
Read DS18B20 Temp every 1.5 s
Update 20x4 LCD & Dashboard Buzzer
```

**Execution Summary:**

1. **Clock & CAN Synchronization:** All three nodes execute identical PLL initialization (`PLLCFG = 0x24`, $12\text{ MHz} \times 5 = 60\text{ MHz}$ $\text{CCLK}$, $\text{VPBDIV} = 0 \Rightarrow 15\text{ MHz}$ $\text{PCLK}$) and initialize CAN1 at $125\text{ kbps}$ with Acceptance Filter Bypass enabled.
2. **Interrupt-Driven Driver Inputs (`MainNode`):** Pressing `SW` (`EINT0`), `L.I SW` (`EINT1`), or `R.I SW` (`EINT2`) triggers a fast ISR with $200\text{ ms}$ timestamp debounce (`sys_ms`) that updates state flags; `main()` transmits the corresponding `0x200` CAN frame on the very next $100\text{ ms}$ loop tick.
3. **Mode-Dependent Peripheral Execution (`IndicatorReverseAlertNode`):** Receiving `MODE_FORWARD (0x01)` halts ultrasonic ranging and clears alert outputs; receiving `IND_LEFT_ON (0x11)` or `IND_RIGHT_ON (0x12)` steps the 8-LED scrolling sequence every $120\text{ ms}$. Receiving `MODE_REVERSE (0x02)` turns off indicator LEDs and runs continuous HC-SR05 ranging + CAN status reporting (`0x300`).
4. **Centralized Dashboard Rendering (`MainNode`):** Drains all pending frames from the CAN RX buffer (`while(READBIT(C1GSR, RBS_BIT))`), reads DS18B20 temperature every $1.5\text{ s}$, updates all 4 LCD rows, and energizes the dashboard buzzer (`P0.19`) whenever `REV_STATUS_STOP` is active.

---

## 📡 CAN Bus Protocol Map

All frames use **Standard 11-bit Identifiers** at **$125\text{ kbps}$** (`RTR = 0`, Data Frames):

| CAN ID | Frame Name | Transmitter $\rightarrow$ Receiver | DLC | Payload Layout (`Data1`) | Encoding Details |
| :--- | :--- | :--- | :---: | :--- | :--- |
| `0x100` | `CAN_ID_FUEL_LEVEL` | Fuel Node $\rightarrow$ Main Node | `1` | `Bits[7:0]`: Fuel % | Unsigned integer `0` to `100` ($\%$). |
| `0x200` | `CAN_ID_MODE_INDICATOR` | Main Node $\rightarrow$ Indicator/Reverse | `1` | `Bits[7:0]`: Command | `0x01` = `MODE_FORWARD`<br>`0x02` = `MODE_REVERSE`<br>`0x10` = `IND_OFF`<br>`0x11` = `IND_LEFT_ON`<br>`0x12` = `IND_RIGHT_ON` |
| `0x300` | `CAN_ID_REVERSE_STATUS` | Indicator/Reverse $\rightarrow$ Main Node | `3` | `Bits[7:0]`: Alert Status<br>`Bits[23:8]`: Distance ($\text{cm}$) | Status: `0x01` = `SAFE`, `0x02` = `WARNING`, `0x03` = `STOP`, `0x04` = `FAULT`.<br>Distance: 16-bit unsigned integer (`0`–`65534` $\text{cm}$). |

---

## 🔧 Hardware Details

| Component | Quantity | Role in the System | Notes |
| :--- | :---: | :--- | :--- |
| **LPC2129 (ARM7TDMI-S) Development Board** | 3 | Node microcontrollers (Main, Indicator/Reverse, Fuel) | $F_{\text{OSC}} = 12\text{ MHz}$, $\text{CCLK} = 60\text{ MHz}$, $\text{PCLK} = 15\text{ MHz}$, on-chip CAN1 |
| **MCP2551 High-Speed CAN Transceiver** | 3 | Converts LPC2129 `TD1`/`RD1` logic to differential `CANH`/`CANL` | 1 transceiver per node; requires $5\text{ V}$ supply and common `GND` |
| **$120\text{ }\Omega$ Termination Resistors ($R_T$)** | 2 | Prevents signal reflections at both physical ends of the CAN bus | Placed across `CANH` and `CANL` at the two farthest nodes |
| **20×4 Character LCD (HD44780)** | 1 | Centralized dashboard display on Main Node | 8-bit parallel interface (`D0–D7 = P0.8–P0.15`, `RS/RW/EN = P0.16–P0.18`) |
| **DS18B20 1-Wire Digital Thermometer** | 1 | Measures engine temperature on Main Node | Connected to `P0.20` with an external **$4.7\text{ k}\Omega$ pull-up** resistor |
| **Push-Button Switches** | 3 | Mode (`SW`), Left Indicator (`L.I SW`), Right Indicator (`R.I SW`) | Active-LOW with pull-ups, wired to `EINT0`, `EINT1`, `EINT2` on Main Node |
| **HC-SR05 / HC-SR04 Ultrasonic Sensor** | 1 | Rear obstacle distance measurement on Indicator/Reverse Node | `TRIG = P0.16`, `ECHO = P0.17` (use $5\text{ V}\rightarrow 3.3\text{ V}$ divider on `ECHO` if needed) |
| **Indicator LEDs + Reverse STOP LED** | 8 + 1 | 8-LED directional scrolling indicators + 1 Reverse Alert LED | `P0.0–P0.7` (indicators) and `P0.19` (STOP LED) on Indicator/Reverse Node |
| **Piezo Buzzers** | 2 | Local audible reverse alert + Main Node dashboard `STOP` mirror | `P0.20` on Indicator/Reverse Node; `P0.19` on Main Node |
| **Fuel Gauge Potentiometer ($10\text{ k}\Omega$)** | 1 | Simulates analog resistive fuel-level sender on Fuel Node | Wiper connected to `P0.28` (`AD0.1`), ends across $3.3\text{ V}$ and `GND` |
| **USB-to-UART Converter & Power Supplies** | 1 + 3 | ISP firmware flashing via Flash Magic and board power | Connects to `UART0` (`P0.0`/`P0.1`) during ISP programming |

---

## 🔌 Pin Mapping (All Three Nodes)

### 1. Main Node (`MainNode/`)

| Peripheral | Function | LPC2129 Pin(s) | Notes |
| :--- | :--- | :--- | :--- |
| **20×4 Character LCD** | Data Bus (`D0–D7`) | `P0.8` – `P0.15` | 8-bit parallel mode |
| **20×4 Character LCD** | `RS` / `RW` / `EN` | `P0.16` / `P0.17` / `P0.18` | Control lines (`RW` driven low for writes) |
| **DS18B20 Temp Sensor** | 1-Wire Data (`DQ`) | `P0.20` | Open-drain GPIO with $4.7\text{ k}\Omega$ pull-up to $V_{DD}$ |
| **Mode Select Switch (`SW`)** | External Interrupt (`EINT0`) | `P0.1` | `PINSEL0[3:2] = 11`, falling-edge triggered, VIC CH 14 |
| **Left Indicator Switch (`L.I SW`)** | External Interrupt (`EINT1`) | `P0.3` | `PINSEL0[7:6] = 11`, falling-edge triggered, VIC CH 15 |
| **Right Indicator Switch (`R.I SW`)** | External Interrupt (`EINT2`) | `P0.7` | `PINSEL0[15:14] = 11`, falling-edge triggered, VIC CH 16 |
| **Dashboard Buzzer** | Audible `STOP` Alert | `P0.19` | GPIO output, active HIGH when `REV_STATUS_STOP` received |
| **CAN1 Transceiver (MCP2551)** | `TD1` / `RD1` | Dedicated `TD1` / `P0.25` | `PINSEL1[19:18] = 01` (`RD1`), $125\text{ kbps}$ |

### 2. Indicator & Reverse Alert Node (`IndicatorReverseAlertNode/`)

| Peripheral | Function | LPC2129 Pin(s) | Notes |
| :--- | :--- | :--- | :--- |
| **8 Indicator LEDs** | Left / Right Scrolling Array | `P0.0` – `P0.7` | `P0.7 -> P0.0` (Left), `P0.0 -> P0.7` (Right) |
| **Reverse Alert (`STOP`) LED** | Critical Obstacle Indicator | `P0.19` | Active HIGH when distance $< 40\text{ cm}$ |
| **Reverse Alert Buzzer** | Tiered Audible Warning | `P0.20` | Intermittent in `WARNING` ($40\text{–}100\text{ cm}$), continuous in `STOP` |
| **HC-SR05 / HC-SR04 Sensor** | `TRIG` / `ECHO` | `P0.16` / `P0.17` | $10\text{ }\mu\text{s}$ trigger pulse; Timer0 measures `ECHO` high duration |
| **CAN1 Transceiver (MCP2551)** | `TD1` / `RD1` | Dedicated `TD1` / `P0.25` | `PINSEL1[19:18] = 01` (`RD1`), $125\text{ kbps}$ |

### 3. Fuel Node (`FuelNode/`)

| Peripheral | Function | LPC2129 Pin(s) | Notes |
| :--- | :--- | :--- | :--- |
| **Fuel Gauge Potentiometer** | Analog Input (`AD0.1` / `CH1`) | `P0.28` | `PINSEL1[25:24] = 01`, 10-bit ADC at $3\text{ MHz}$ `ADCLK` |
| **CAN1 Transceiver (MCP2551)** | `TD1` / `RD1` | Dedicated `TD1` / `P0.25` | `PINSEL1[19:18] = 01` (`RD1`), $125\text{ kbps}$ |

---

## 🛠️ Software Setup & Build Instructions

### Tools Required

- **MCU:** NXP LPC2129 (ARM7TDMI-S) $\times 3$
- **IDE / Compiler:** Keil µVision (ARM MDK)
- **Flash Utility:** Flash Magic (via USB-to-UART converter)
- **Language:** Embedded C

### Build & Flashing Steps

1. Clone or download this repository and keep the three project folders (`MainNode/`, `IndicatorReverseAlertNode/`, `FuelNode/`) separate.
2. Verify that `can_ids.h`, `can.c`, `can_defines.h`, `delay.c`, `pin_connect_block.c`, `defines.h`, and `types.h` are identical across all three node folders.
3. For each node:
   - Open the `.uvproj` file in **Keil µVision** (`MainNode/main.uvproj`, `IndicatorReverseAlertNode/indicatorupdate.uvproj`, `FuelNode/fuel.uvproj`).
   - Confirm **Target Options $\rightarrow$ Target $\rightarrow$ Xtal (MHz)** is set to **`12.0`**.
   - Click **Project $\rightarrow$ Rebuild all target files (`F7`)** to generate the `.hex` file with `0 Error(s), 0 Warning(s)`.
4. Connect each LPC2129 board to your PC via the USB-to-UART converter, place the board in **ISP mode**, select **`LPC2129`** and **`12.000 MHz`** in **Flash Magic**, and program the corresponding `.hex` file.
5. Connect `CANH` and `CANL` across all three MCP2551 transceivers with **$120\text{ }\Omega$ termination resistors** at both ends of the bus, verify a shared ground reference, switch all boards to **Run mode**, and press **Reset**.

---

## 🎮 Driver Controls & Dashboard Usage Guide

### 20×4 LCD Dashboard Layout (`MainNode`)

```text
+--------------------+
|TEMP:28° C          |  <- Row 1: Engine Temperature from DS18B20 (or TEMP:ERR)
|FUEL:75%  [███]     |  <- Row 2: Fuel % from Fuel Node + 5-level CGRAM gauge icon
|MODE:FWD            |  <- Row 3 (Forward): MODE:FWD | (Reverse): REV:65CM WARNING
|L:<     R:          |  <- Row 4: Blinking Left (<) or Right (>) arrow in Forward Mode
+--------------------+
```

### Switch Operations (External Interrupts on Main Node)

1. **Mode Selection Switch (`SW` — `P0.1` / `EINT0`):**
   - Toggles vehicle operating mode between **Forward Mode (`MODE_FORWARD`)** and **Reverse Mode (`MODE_REVERSE`)**.
   - Switching modes automatically cancels any active turn indicators and transmits the new mode (`0x01` or `0x02`) over CAN (`0x200`).
2. **Left Indicator Switch (`L.I SW` — `P0.3` / `EINT1`):**
   - Active only in **Forward Mode** (ignored in Reverse Mode).
   - Toggles the Left Indicator ON/OFF (`0x11` / `0x10`), cancels the Right Indicator if active, blinks the Row 4 left arrow on the LCD, and scrolls the 8 LEDs from **right to left (`P0.7 -> P0.0`)** on the Indicator Node.
3. **Right Indicator Switch (`R.I SW` — `P0.7` / `EINT2`):**
   - Active only in **Forward Mode**.
   - Toggles the Right Indicator ON/OFF (`0x12` / `0x10`), cancels the Left Indicator if active, blinks the Row 4 right arrow on the LCD, and scrolls the 8 LEDs from **left to right (`P0.0 -> P0.7`)** on the Indicator Node.

### Reverse Obstacle Alert Zones (`IndicatorReverseAlertNode`)

| Measured Distance | CAN Status Code | Rear Node Buzzer (`P0.20`) | Rear `STOP` LED (`P0.19`) | Main Node LCD Row 3 & Buzzer (`P0.19`) |
| :--- | :--- | :--- | :--- | :--- |
| **`> 100 cm`** | `REV_STATUS_SAFE` (`0x01`) | OFF | OFF | `REV:xxxCM SAFE` (Dashboard buzzer OFF) |
| **`40 cm – 100 cm`** | `REV_STATUS_WARNING` (`0x02`) | Intermittent beep | OFF | `REV:xxxCM WARNING` (Dashboard buzzer OFF) |
| **`< 40 cm`** | `REV_STATUS_STOP` (`0x03`) | Continuous tone | **ON** | `REV:xxxCM STOP!` (**Dashboard buzzer ON**) |
| **No Echo / Timeout** | `REV_STATUS_FAULT` (`0x04`) | Intermittent fault beep | OFF | `REV: SENSOR FAULT` (Dashboard buzzer OFF) |

---

## 🧪 Testing Instructions

### Test Setup

1. Power up all three LPC2129 boards connected to the terminated CAN bus (`CANH`, `CANL`, and common `GND`).
2. Verify the Main Node LCD displays `Vehicle Monitor` on boot and then transitions to the 4-row live dashboard.

### Test Case Matrix

| \# | Test Case | Steps | Expected Result |
| :--- | :--- | :--- | :--- |
| 1 | Engine Temperature Readout | Warm the DS18B20 sensor gently or disconnect `P0.20` | Row 1 updates temperature in $^\circ\text{C}$; disconnecting displays `TEMP:ERR` (`-999` fault) |
| 2 | Fuel Level Telemetry | Rotate the Fuel Node potentiometer (`P0.28`) slowly and rapidly | Row 2 updates `FUEL:xx%` and the 5-level CGRAM battery/tank icon immediately on $\ge 2\%$ change and every $1\text{ s}$ |
| 3 | Left Turn Indicator (Forward) | In `MODE:FWD`, press `L.I SW` (`EINT1`); press again to cancel | Row 4 left arrow blinks; Indicator Node LEDs scroll one by one from right to left (`P0.7 -> P0.0`); second press turns all LEDs OFF |
| 4 | Right Turn Indicator (Forward) | In `MODE:FWD`, press `R.I SW` (`EINT2`); press again to cancel | Row 4 right arrow blinks; Indicator Node LEDs scroll one by one from left to right (`P0.0 -> P0.7`); second press turns all LEDs OFF |
| 5 | Reverse Mode Switch | Press Mode Switch `SW` (`EINT0`) while an indicator is active | Indicators turn OFF immediately; Row 3 switches to `REV:xxxCM ...`; ultrasonic sensor activates |
| 6 | Reverse `SAFE` Zone | Place obstacle $> 100\text{ cm}$ from HC-SR05 in Reverse Mode | Row 3 shows `REV:xxxCM SAFE`; both buzzers and `STOP` LED remain OFF |
| 7 | Reverse `WARNING` Zone | Move obstacle to $40\text{–}100\text{ cm}$ in Reverse Mode | Row 3 shows `REV:xxxCM WARNING`; Indicator Node buzzer beeps intermittently |
| 8 | Reverse `STOP` Zone | Move obstacle closer than $40\text{ cm}$ in Reverse Mode | Row 3 shows `REV:xxxCM STOP!`; Indicator Node `STOP` LED (`P0.19`) turns ON, and both buzzers sound continuously |
| 9 | Ultrasonic Sensor Fault | Disconnect `ECHO` (`P0.17`) while in Reverse Mode | Row 3 displays `REV: SENSOR FAULT` instead of a false `SAFE` distance |

---

## 🩹 Troubleshooting Guidelines

| Symptom | Likely Root Cause | Resolution |
| :--- | :--- | :--- |
| No CAN frames received between any nodes | Bit-rate mismatch, missing $120\text{ }\Omega$ termination, or swapped `CANH`/`CANL` | Verify $12\text{ MHz}$ crystal on all 3 boards (`BIT_RATE = 125000`), check $120\text{ }\Omega$ resistors across `CANH`–`CANL`, and ensure common `GND` across boards |
| `TEMP:ERR` on LCD Row 1 | Missing $4.7\text{ k}\Omega$ pull-up on DS18B20 `DQ` (`P0.20`) or loose data pin | Connect a $4.7\text{ k}\Omega$ pull-up resistor between `P0.20` and $3.3\text{ V}/5\text{ V}$ and verify DS18B20 polarity |
| `FUEL:0%` never updates | Potentiometer wiper not on `P0.28` (`AD0.1`) or Fuel Node CAN bus disconnected | Verify analog voltage ($0\text{–}3.3\text{ V}$) at `P0.28` and confirm `CAN_ID_FUEL_LEVEL` (`0x100`) wiring |
| `REV: SENSOR FAULT` in Reverse Mode | HC-SR05 `TRIG`/`ECHO` swapped or sensor powered below $5\text{ V}$ | Verify `TRIG` $\rightarrow$ `P0.16`, `ECHO` $\rightarrow$ `P0.17`, and ensure HC-SR05 $V_{CC}$ is supplied with $5\text{ V}$ |
| External interrupt switches trigger multiple times or not at all | Missing external pull-up resistor on `P0.1`/`P0.3`/`P0.7` or pin conflict | Ensure switches pull pins LOW when pressed with $10\text{ k}\Omega$ pull-ups to $3.3\text{ V}$; note `P0.1` is also `RXD0` during ISP flashing |
| LCD shows blank blocks or garbled Row 3/Row 4 text | Contrast pot (`V0`) misadjusted or 16×4 vs 20×4 DDRAM offset | Adjust the LCD contrast potentiometer and keep `GOTO_LINE3_POS0 = 0x94` and `GOTO_LINE4_POS0 = 0xD4` in `lcd_defines.h` |

---

## 🌍 Real-Time Use Cases

1. **Automotive Body & Powertrain CAN Network** — Mirrors real-world ECU partitioning where instrument clusters, rear parking-aid modules, and fuel senders communicate over a shared CAN bus.
2. **Rear Parking & Blind-Spot Collision Assistance** — Provides graduated audio-visual proximity feedback (`SAFE`, `WARNING`, `STOP`) to assist drivers during reverse maneuvers.
3. **Engine Thermal & Fuel Range Telemetry** — Continuously tracks engine coolant/block temperature and tank level to prevent overheating and unexpected fuel depletion.
4. **Embedded Automotive Protocol Lab Platform** — Demonstrates deterministic ARM7 external interrupts, 1-Wire bit-banging, hardware timer pulse capture, ADC conversion, and CAN bus arbitration in a multi-MCU setup.

---

## 📸 Application Screenshots / Output Results

### 14.1 Step-by-Step Hardware Execution Output

> **[PASTE YOUR STEP-BY-STEP DASHBOARD & NODE OUTPUT COLLAGE IMAGE HERE IN GITHUB EDIT MODE]**

#### 🗺️ Visual Validation Reference

| Stage | Node / LCD Display State |
| :--- | :--- |
| **1. Boot Splash** | `Vehicle Monitor` — PLL clock lock & CAN1 initialization across all 3 nodes |
| **2. Forward Mode Dashboard** | `TEMP:28° C` / `FUEL:75%` / `MODE:FWD` / `L:  R:` |
| **3. Left Turn Indication** | LCD Row 4 left arrow blinks; Indicator Node LEDs scroll right-to-left (`P0.7 -> P0.0`) |
| **4. Right Turn Indication** | LCD Row 4 right arrow blinks; Indicator Node LEDs scroll left-to-right (`P0.0 -> P0.7`) |
| **5. Reverse Mode (`SAFE`)** | `REV:125CM SAFE` — Ultrasonic ranging active; buzzers OFF |
| **6. Reverse Mode (`WARNING`)** | `REV:65CM WARNING` — Intermittent buzzer alert on Indicator/Reverse Node |
| **7. Reverse Mode (`STOP`)** | `REV:22CM STOP!` — `STOP` LED (`P0.19`) ON; continuous buzzer on both nodes |

### 14.2 Three-Node Hardware Prototype Setup Photo

> **[PASTE YOUR FULL THREE-NODE LPC2129 + MCP2551 CAN BUS HARDWARE SETUP PHOTO HERE IN GITHUB EDIT MODE]**

---

## ✅ Project Submission Checklist

- [x] Three-node CAN system (`MainNode`, `IndicatorReverseAlertNode`, `FuelNode`) implemented and debugged on NXP LPC2129 hardware.
- [x] Shared CAN identifier map (`can_ids.h`) and bit-timing configuration (`can_defines.h`, $125\text{ kbps}$) unified across all nodes.
- [x] External interrupts (`EINT0`, `EINT1`, `EINT2`) implemented with non-blocking debounce and deferred CAN transmission.
- [x] Engineering documentation report (`CAN_Vehicle_Monitoring_System_Report.pdf`) and `README.md` included in the repository.
- [ ] Hardware setup photo and step-by-step LCD/LED output screenshots added to Section 14 before final submission.
- [ ] GitHub repository link submitted and ready for three-node hardware demonstration & viva.

---

## 👤 Author

- **Student Name:** Bandla Rohith Kumar
- **Programme:** Embedded Systems — Vector India, Hyderabad
- **Microcontroller Platform:** NXP LPC2129 (ARM7TDMI-S) with MCP2551 CAN Transceivers

---

## 📄 License

This project is developed as an educational embedded-systems prototype. It is **not** certified for road-going automotive deployment.
