# Embedded IoT-Based Distribution Feeder Protection and Control RTU

A dual-core ESP32-based Remote Terminal Unit (RTU) for a 230 V distribution feeder pillar. It implements 3-cycle (60 ms) DFT metering, IEC 60255-151 IDMT overcurrent protection, time-graded incomer backup, FLISR bus-tie restoration, a 576-sample (360 ms) disturbance recorder, rolling Z-score anomaly detection, and a 24-hour (48 half-hour slot) load and solar forecaster for supply–demand balancing — integrated with TLS-encrypted MQTT telemetry to a HiveMQ Cloud browser dashboard.

**Why This Exists:** Most distribution feeder pillars rely on mechanical fuses or MCBs. While fast, they are blind, ungraded, and lack observability, selectivity, automated restoration for critical loads, and load forecasting.

---

## System Architecture

To prevent Wi-Fi reconnects or TLS handshakes from delaying protection deadlines, tasks are pinned across the ESP32's two cores under FreeRTOS:

| Core | Priority | Role | Key Operations |
| :--- | :--- | :--- | :--- |
| Core 1 | Priority 3 (High) | Real-Time Protection & Hardware I/O | AC sensor sampling (ZMPT101B, ACS712, INA219), 60 ms single-bin 50 Hz DFT, IDMT accumulator, instantaneous trip (INST), inrush blocking, GPIO relay control (R1–R4), and 576-sample disturbance capture |
| Core 0 | Priority 1 (Low) | Communications & Background Tasks | Wi-Fi management, TLS encryption, HiveMQ Cloud MQTT pub/sub (including chunked waveform transfer), dashboard command parsing via FreeRTOS queues, and day-ahead load/solar forecasting |

---

## Hardware & Pinout

| Component | ESP32 Pin / Channel | Function |
| :--- | :--- | :--- |
| R1 (Relay 1) | GPIO26 | Feeder 1 breaker control |
| R2 (Relay 2) | GPIO27 | Feeder 2 breaker control |
| R3 (Relay 3) | GPIO14 | Solar load control |
| R4 (Relay 4) | GPIO13 | Reserve bus-tie changeover (moves critical load to healthy feeder) |
| ZMPT101B | ADC | AC voltage sensor |
| ACS712 (×3) | ADC | Incomer, Feeder 1, and Feeder 2 current sensors (20 A) |
| INA219 | I²C | DC solar power monitor |
| Primary Fuse | Hardware (10 A) | Physical last-resort upstream disconnect |

---

## Protection Algorithms & Settings

Every 60 ms (`WIN_US = 60000 µs`, 3 full cycles at 50 Hz), the firmware executes a two-stage pipeline: DFT measurement followed by IDMT protection evaluation.

| Protection Layer | Pickup (Is) | Time Multiplier (TMS) | Role |
| :--- | :--- | :--- | :--- |
| Feeder 1 / 2 (`prot[0]`, `prot[1]`) | 0.80 A | 0.10 | Primary: Trips fast to isolate only the faulty feeder (selective clearing) |
| Incomer (`prot[2]`) | 1.20 A | 0.25 | Backup: Graded slower; calls `tripAll()` if a feeder fails to clear (`BKR_FAIL`) |
| Instantaneous (`INST`) | 8 × Is | 2 windows (~120 ms) | High-set safeguard bypassing IDMT for severe short circuits (6.4 A feeder / 9.6 A incomer) |
| Inrush Blocking (`INRUSH_MS`) | — | 500 ms | Suppresses protection immediately after closing a relay to ignore cold-filament startup surges |
| Linear Reset (`RESET_S`) | ≤ Is | 2.0 s | Drains `p.acc` linearly back to 0 so intermittent/arcing faults remain captured |

**Grading margin:** Measured 1.17–1.64 s over the tested fault range (1.04 A to 3.00 A).

### IEC 60255-151 Standard Inverse Curve

When I > Is, the trip time t (in seconds) is computed each 60 ms window (dt = 0.06 s) and accumulated as a fraction:

    t = TMS × 0.14 / ((I / Is)^0.02 − 1)        acc += dt / t

A trip occurs when acc >= 1.0.

---

## Key Features

- **576-Sample Disturbance Recorder (360 ms, 32 samples/cycle):** Stores 6 consecutive windows in a ring buffer and transmits them over HiveMQ Cloud MQTT using chunked payloads with QoS 1 acknowledgments, preventing buffer truncation and reassembling the complete waveform on the dashboard.
- **Rolling Z-Score Anomaly Detection:** Computes Z = (x − μ) / σ against recent baseline current to flag unusual spikes or early deviations before current crosses the 0.80 A IDMT pickup threshold.
- **Day-Ahead Load & Solar Forecaster (`forecaster.h`):** Generates a 48 half-hour slot (24-hour) demand, scaled solar, and required generation (+10% reserve) schedule combining rolling weekday/weekend slot averages (80/20 exponential moving average) with a 5 → 16 → 16 → 1 MLP architecture trained in PyTorch (`train_forecaster.py`) on the UCI household electric power dataset.

---

## Key Design Decisions & Known Limitations

- **4-Channel Relay Constraint (No Dedicated Incomer Relay):** Because all four relays are allocated (R1: Feeder 1, R2: Feeder 2, R3: Solar, R4: Bus-tie changeover), there is no separate physical incomer relay. When incomer backup (`prot[2]`) times out, `tripAll()` opens both R1 and R2 simultaneously to represent upstream bus isolation. In a physical deployment, `tripAll()` drives a dedicated upstream breaker coil; on this prototype, the 10 A primary fuse acts as the physical last-resort disconnect.
- **Software Fault Injection (`INJECT`):** Testing a physical 20× fault (16 A on a 0.80 A pickup) exceeds the 10 A primary fuse and risks welding relay contacts. The firmware provides `INJECT <feeder> <mult>` and `INJECT <feeder> <mult> STUCK` commands to validate IDMT, INST, and `BKR_FAIL` coordination safely.
- **Neural Network Not Deployed (`NN_BLEND = 0.0f`):** In `forecaster.h`, `NN_BLEND` defaults to `0.0f`, meaning the live schedule uses the rolling weekday/weekend slot-average baseline until the trained PyTorch MLP outperforms the baseline on held-out validation data (verified via `train_forecaster.py`).

---

## Measured Validation Results

### 1. Selective Clearing & IDMT Trip Timing (Sequence of Events)

Captured during an injected ×10.0 fault test on Feeder 1 (F1):

| Timestamp | Event | Source | Value | Detail |
| :--- | :--- | :--- | :--- | :--- |
| 09:30:04.311 | INJECT | F1 | 10.00 | x10.0 TEST fault on F1 |
| 09:30:04.372 | PICKUP | F1 | 4.97 A | current above pickup, timer started |
| 09:30:04.373 | PICKUP | INC | 5.24 A | current above pickup, timer started |
| 09:30:04.692 | TRIP | F1 | 4.98 A | IDMT trip at 4.98 A |
| 09:30:04.816 | TRANSFER | F2 | 0.124 A | critical load switched to feeder 2 |
| 09:30:05.187 | RESTORED | F2 | 0.495 A | supply restored to critical load |

- **Measured Trip Time:** Fault injected 04.311, trip 04.692 — 381 ms from injection. The formula gives 0.10 × 0.14 / ((4.98/0.80)^0.02 − 1) = 376 ms. The PICKUP event is logged at the end of the first 60 ms window, so pickup-to-trip reads 320 ms; injection-to-trip is the figure to compare with the curve.
- **Selective Clearing Verified:** Both F1 and INC entered PICKUP, yet only F1 tripped while F2 stayed energized and accepted the critical load via R4 changeover.

### 2. Disturbance Recorder Waveform (576 Samples / 360 ms)

![Disturbance Waveform](assets/Disturbance_recorder.png)

---

## Repository Structure

```text
smart-substation-rtu-esp32/
├── .gitignore
├── README.md
├── assets/
│   ├── Disturbance_recorder.png
│   ├── Live_metering_with_control.png
│   └── Load_forecasting.png
├── Dashboard/
│   └── dashboard.html
├── docs/
│   ├── Blockdiag.png
│   ├── dualcore.png
│   ├── IDMT_flowchart.png
│   └── Ina219.png
├── Firmware/
│   └── Substation_forecast/
│       └── smartsubstationfirmware_forecast/
│           ├── config.example.h
│           ├── forecaster.h
│           └── smartsubstationfirmware_forecast.ino
└── ml/
    ├── README.md
    └── train_forecaster.py
```
