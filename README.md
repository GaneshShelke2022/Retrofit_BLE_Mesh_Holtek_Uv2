# Holtek BS86D12C Co-Processor Firmware — 4-Switch Relay Node

[![MCU: Holtek BS86D12C](https://img.shields.io/badge/MCU-Holtek%20BS86D12C-blue.svg)](https://www.holtek.com)
[![Clock: 8 MHz](https://img.shields.io/badge/Clock-8%20MHz%20Internal%20RC-green.svg)](#)
[![UART: 9600 8N1](https://img.shields.io/badge/UART-9600%20Baud%208N1-orange.svg)](#)
[![Toolchain: HT8 GCC / HT-IDE3000](https://img.shields.io/badge/Compiler-HT8%20GCC-red.svg)](#)

This directory contains the firmware for the **Holtek BS86D12C co-processor** utilized in the Lumflux dual-MCU smart switch node architecture.

The Holtek microcontroller functions as a dedicated real-time hardware controller, isolating physical wall-switch scanning (with 30 ms contact debounce) and high-current relay coil driving from the ESP32-C3 host controller running the BLE Mesh stack.

---

## Table of Contents

- [1. Overview & Architecture Role](#1-overview--architecture-role)
- [2. Hardware Specifications](#2-hardware-specifications)
- [3. Pin Mapping & Inter-MCU Interconnect](#3-pin-mapping--inter-mcu-interconnect)
- [4. UART 4-Byte Wire Protocol](#4-uart-4-byte-wire-protocol)
  - [Packet Structure & CRC](#packet-structure--crc)
  - [Frame Examples](#frame-examples)
  - [Boot Handshake Protocol](#boot-handshake-protocol)
  - [Feedback Loop Prevention](#feedback-loop-prevention)
- [5. Switch Scanning & Universal Switch Type Support](#5-switch-scanning--universal-switch-type-support)
  - [30 ms Software Debounce](#30-ms-software-debounce)
  - [Maintained Rocker vs. Momentary Bell Push Switches](#maintained-rocker-vs-momentary-bell-push-switches)
  - [Mechanical Switch Desynchronization Fix](#mechanical-switch-desynchronization-fix)
- [6. Development, Build & Flashing](#6-development-build--flashing)
  - [IDE & Compiler Prerequisites](#ide--compiler-prerequisites)
  - [Project Configuration & Files](#project-configuration--files)
  - [Flashing via e-Link Programmer](#flashing-via-e-link-programmer)
- [7. Watchdog & Operational Safety](#7-watchdog--operational-safety)
- [8. Troubleshooting & Diagnostics](#8-troubleshooting--diagnostics)
- [9. Version Compatibility](#9-version-compatibility)

---

## 1. Overview & Architecture Role

In a connected smart switchboard, the main wireless controller (ESP32-C3) performs intensive cryptographic operations, BLE Mesh radio scheduling, Wi-Fi provisioning, and NVS flash writes. Under heavy radio traffic, executing blocking debounce loops or GPIO interrupts on the primary MCU can introduce switch lag or missed clicks.

The **Holtek BS86D12C** solves this by operating as an independent, deterministic front-end:
1. **Real-Time Input Debounce:** Continuously scans 4 physical wall switches every 1 ms, filtering contact bounce over a 30 ms stable window.
2. **Direct Relay Drive:** Drives 4 output transistors (PB4–PB7) controlling external relay coils.
3. **Bi-Directional UART Link:** Exchanges 4-byte status and command frames with the ESP32-C3 host controller at 9600 baud.
4. **Autonomous Fallback:** If the ESP32-C3 is unprovisioned, rebooting, or disconnected, local wall switches continue toggling relays reliably with zero latency.

```
       +-----------------------+              +----------------------+
       |                       |   BLE Mesh   |                      |
       |  Lumflux Mobile App   | <~~~~~~~~~~> |  ESP32-C3 Host MCU   |
       |                       |   (Wireless) |  (ble_mesh_node)     |
       +-----------------------+              +----------------------+
                                                         ^
                                                         | UART Link
                                                         | (9600 Baud, 8N1)
                                                         v
       +-----------------------+              +----------------------+
       |                       |  Relay Drive |                      |
       |    Relay Switches     | <----------- |   Holtek BS86D12C    |
       |     (Channels 1-4)    |  (PB4-PB7)   |     Co-Processor     |
       +-----------------------+              +----------------------+
                                                         ^
                                                         | 30ms Debounce Scan
                                                         | (PB0-PB3, Active LOW)
                                              +----------------------+
                                              |                      |
                                              |  Local Wall Switches |
                                              |     (Channels 1-4)   |
                                              +----------------------+
```

---

## 2. Hardware Specifications

- **MCU Device:** Holtek BS86D12C (Touch / Flash 8-bit Microcontroller).
- **Core Architecture:** Holtek RISC 8-bit core.
- **Operating Voltage:** 2.2V to 5.5V DC (typically 3.3V or 5V rail).
- **System Frequency:** 8 MHz internal RC oscillator (`_fsys = 8000000UL`).
- **UART Peripheral:** On-chip UART0 configured in high-speed mode (`BRGH=1`).
- **Operating Temperature:** -40°C to +85°C.

---

## 3. Pin Mapping & Inter-MCU Interconnect

### Pin Assignment Table

| MCU Port Pin | Direction | Internal Pull-Up | Connected Hardware / Function |
| :---: | :---: | :---: | :--- |
| **PB0** | Input | Enabled (`_pbpu0 = 1`) | Physical Switch #1 (Active LOW to GND) |
| **PB1** | Input | Enabled (`_pbpu1 = 1`) | Physical Switch #2 (Active LOW to GND) |
| **PB2** | Input | Enabled (`_pbpu2 = 1`) | Physical Switch #3 (Active LOW to GND) |
| **PB3** | Input | Enabled (`_pbpu3 = 1`) | Physical Switch #4 (Active LOW to GND) |
| **PB4** | Output | None | Relay Channel 1 Drive (Active HIGH = Relay ON) |
| **PB5** | Output | None | Relay Channel 2 Drive (Active HIGH = Relay ON) |
| **PB6** | Output | None | Relay Channel 3 Drive (Active HIGH = Relay ON) |
| **PB7** | Output | None | Relay Channel 4 Drive (Active HIGH = Relay ON) |
| **UART TX** | Output | — | Holtek TX $\to$ Connects to **ESP32-C3 GPIO 20** (RX) |
| **UART RX** | Input | — | Holtek RX $\leftarrow$ Connects to **ESP32-C3 GPIO 21** (TX) |
| **VSS / GND** | Power | — | **Common Ground** (Mandatory between both MCUs) |

---

## 4. UART 4-Byte Wire Protocol

### Packet Structure & CRC
Communication between the ESP32-C3 and Holtek BS86D12C is strictly standardized as a **fixed 4-byte binary frame**:

```
Byte 0: Header (0xAA)
Byte 1: Relay Index (0x01 to 0x04, or 0xFF for BOOT)
Byte 2: Desired State (0x00 = OFF, 0x01 = ON)
Byte 3: Checksum Modulo-256 = (Byte0 + Byte1 + Byte2) & 0xFF
```

| Offset | Field | Format / Value | Description |
| :---: | :--- | :---: | :--- |
| **0** | `Header` | `0xAA` | Fixed frame start synchronization byte. Stray bytes are dropped. |
| **1** | `Relay Index` | `0x01`–`0x04`, `0xFF` | 1-based relay channel number. `0xFF` indicates a system BOOT frame. |
| **2** | `State` | `0x00` / `0x01` | Channel level: `0x00` = OFF (PBx LOW), `0x01` = ON (PBx HIGH). |
| **3** | `Checksum` | `0x00`–`0xFF` | Modulo-256 8-bit sum of the preceding 3 bytes. |

### Frame Examples

| Command / Event | Byte Sequence (Hex) | Mathematical Checksum Calculation |
| :--- | :--- | :--- |
| **Relay 1 ON** | `AA 01 01 AC` | `(0xAA + 0x01 + 0x01) = 0xAC` |
| **Relay 1 OFF** | `AA 01 00 AB` | `(0xAA + 0x01 + 0x00) = 0xAB` |
| **Relay 2 ON** | `AA 02 01 AD` | `(0xAA + 0x02 + 0x01) = 0xAD` |
| **Relay 2 OFF** | `AA 02 00 AC` | `(0xAA + 0x02 + 0x00) = 0xAC` |
| **Relay 3 ON** | `AA 03 01 AE` | `(0xAA + 0x03 + 0x01) = 0xAE` |
| **Relay 3 OFF** | `AA 03 00 AD` | `(0xAA + 0x03 + 0x00) = 0xAD` |
| **Relay 4 ON** | `AA 04 01 AF` | `(0xAA + 0x04 + 0x01) = 0xAF` |
| **Relay 4 OFF** | `AA 04 00 AE` | `(0xAA + 0x04 + 0x00) = 0xAE` |
| **BOOT Handshake**| `AA FF 00 A9` | `(0xAA + 0xFF + 0x00) = 0x01A9 & 0xFF = 0xA9` |

### Boot Handshake Protocol
When the Holtek co-processor powers on:
1. It seeds its initial relay state from the physical switch positions.
2. It pauses for **400 ms** (`STARTUP_MS`) to allow power supplies and the ESP32-C3 UART line to stabilize.
3. It transmits the **BOOT frame**: `AA FF 00 A9`.
4. The ESP32-C3 host responds by loading the last saved NVS states (or configured `OnPowerUp` states) and transmitting sequential frames for Relays 1 through 4 to synchronise outputs.

### Feedback Loop Prevention
To eliminate infinite UART echoing (`ESP32 -> Holtek -> ESP32 -> Holtek...`):
- **Physical Switch Transition:** Holtek changes the relay, transmits the 4-byte status frame to ESP32. ESP32 updates its internal state and publishes to BLE Mesh, but **does not** echo back to Holtek.
- **ESP32 / BLE Mesh Command:** Holtek receives the command, updates the physical relay pin, and transmits an **ACK only**. The ESP32's `relay_rx_task` consumes the ACK to complete its state machine and does not re-broadcast.

---

## 5. Switch Scanning & Universal Switch Type Support

### 30 ms Software Debounce
- Switch inputs are scanned every **1 ms** inside the main event loop.
- Contact bounce filter threshold is set to **30 ms** (`DEBOUNCE_MS = 30U`).
- The transition is only registered when the pin level remains steady across 30 consecutive 1 ms samples.

### Maintained Rocker vs. Momentary Bell Push Switches
The firmware handles both switch types on the same physical terminals without any DIP switches or firmware recompilation:

1. **Momentary Push Button (Bell Switch):**
   - Pressing the button pulls PBx LOW $\to$ Relay turns **ON**.
   - Releasing the button pulls PBx HIGH $\to$ Relay turns **OFF**.
   - Relay follows the button press duration.
2. **Maintained Mechanical Rocker Switch:**
   - Flipping the wall switch to ON pulls PBx LOW $\to$ Relay turns **ON**.
   - Flipping the wall switch to OFF pulls PBx HIGH $\to$ Relay turns **OFF**.

### Mechanical Switch Desynchronization Fix
*Problem:* In earlier revisions, each debounced transition inverted (`toggled`) `relay_state[i]`. If a user turned a lamp ON via the mobile app, the physical rocker switch remained in the down position. When the user later flipped the wall switch UP, the naive toggle turned the light **OFF**, confusing the user.

*Solution (`retrofit_V2.c` L-407..415):*
The debounced transition now **explicitly sets** `relay_state[i]` directly from the pin level:
$$\text{relay\_state}[i] = (\text{raw\_pin}[i] == 0) \ ? \ 1 : 0$$
- If the switch is physically in the ON position, the relay is forced ON.
- If the switch is physically in the OFF position, the relay is forced OFF.
- The physical switch position always takes authoritative control without inverted state desynchronization.

---

## 6. Development, Build & Flashing

### IDE & Compiler Prerequisites
- **Integrated Development Environment:** Holtek **HT-IDE3000** or **WICE IDE**.
- **C Compiler:** **HT8 GCC** (`holtek-gcc` v3.23 or later).
- **Hardware Programmer:** Holtek **e-Link** or **e-Writer** USB In-Circuit Programmer.

### Project Configuration & Files

```
retrofit_V2/
├── retrofit_V2.c          <-- Primary C source code (switch scanning, UART, relay control)
├── retrofit_V2.pjt        <-- HT-IDE3000 project configuration file
├── retrofit_V2.pjtx       <-- Project workspace configuration
├── startup1_l.asm         <-- Compiler C Runtime startup assembly (do not modify)
├── retrofit_V2.bin        <-- Compiled production binary file
├── retrofit_V2.ASM        <-- Disassembled assembly output
└── retrofit_V2.list / .MAP<-- Symbol and memory allocation map files
```

### Flashing via e-Link Programmer
1. Connect the Holtek e-Link programmer header to the board:
   - `VDD` (3.3V or 5V)
   - `GND`
   - `ICPDA` (Data pin)
   - `ICPCK` (Clock pin)
   - `VPP / RES` (Reset pin)
2. Open `retrofit_V2.pjt` in **HT-IDE3000**.
3. Select `Project` $\to$ `Build` (`F7`) to generate `retrofit_V2.bin`.
4. Select `Tools` $\to$ `Holtek Hope3000 / e-Link Programmer`.
5. Verify configuration options:
   - **Oscillator Type:** HIRC (High Internal RC Oscillator).
   - **System Frequency:** 8 MHz.
   - **Watchdog Timer:** Enabled.
6. Click **Program** to flash the microcontroller.

---

## 7. Watchdog & Operational Safety

The Holtek microcontroller runs in harsh AC electrical environments alongside inductive motor and relay switching spikes:
- The internal **Watchdog Timer (WDT)** is enabled in hardware configuration.
- `_clrwdt()` is executed inside every iteration of the main event loop and during byte-by-byte UART TX waits.
- If an electrostatic discharge (ESD) or power fluctuation stalls the core, the WDT automatically resets the MCU within ~15–30 ms.
- At boot, `main()` reads the physical switch pins immediately, restoring relay states without waiting for the ESP32.

---

## 8. Troubleshooting & Diagnostics

### 1. Relays Do Not Respond to Mobile App (ESP32 Logs Show "Relay OUT_OF_SYNC")
- **Cause:** Broken UART link or missing common ground between ESP32 and Holtek.
- **Check:**
  - Verify common GND between both MCUs with a multimeter.
  - Verify TX/RX continuity: Holtek TX $\to$ ESP32 GPIO 20, Holtek RX $\leftarrow$ ESP32 GPIO 21.
  - Ensure Holtek is configured for **8 MHz** clock. If running at 4 MHz or 12 MHz, UART baud rate will deviate from 9600 baud, causing CRC dropouts.

### 2. Wall Switches Do Not Respond
- **Cause:** Switch input pins (PB0–PB3) missing pull-up or shorted to ground.
- **Check:** Measure voltage on PB0–PB3 when switch is open; should read 3.3V/5V. When closed/pressed, should pull cleanly to 0V.

### 3. Relay Clicks Twice When Pressed
- **Cause:** Noisy switch wiring exceeding the 30 ms debounce threshold.
- **Check:** Inspect switch wire runs for capacitive coupling to AC mains cables. Add a 100 nF ceramic capacitor between PBx and GND if necessary.

---

## 9. Version Compatibility

| Component | Associated Repository / Module | Compatible Version |
| :--- | :--- | :--- |
| **Holtek Firmware** | *This Directory* (`retrofit_V2`) | **BS86D12C v2 (8 MHz)** |
| **ESP32-C3 Firmware** | `Ble_Mesh_project/ble_mesh_node` | **v0.1 / v1.0** (ESP-IDF v6.0.1) |
| **ESP32 Driver** | `components/uart_driver` | UART1 on GPIO 20/21 @ 9600 Baud |
| **ESP32 Protocol** | `components/holtek_protocol` | 4-Byte Modulo-256 Checksum Frame |
