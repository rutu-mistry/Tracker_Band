# Tracker Band — UWB Distance Alert System

A two-device **Ultra-Wideband (UWB)** proximity tracker. A **receiver band** continuously measures its distance to a paired **sender tag**. When the tag moves beyond a range the user picks, the band **vibrates** to warn the wearer. Both units are battery-powered, USB-C rechargeable, and built on **ESP32-C3 + Qorvo DWM3000** on custom PCBs.

---

## How It Works

```mermaid
flowchart LR
    subgraph RX["Receiver band (initiator)"]
        R1[ESP32-C3] -- SPI --> R2[DWM3000 UWB]
        R1 -- I2C --> R3[PCF8574 I/O expander]
        R3 --> R4[4 range LEDs]
        R3 --> R5[Vibration motor]
        R3 --> R6[Battery LED]
        R7[Button] --> R1
    end
    subgraph TX["Sender tag (responder)"]
        T1[ESP32-C3] -- SPI --> T2[DWM3000 UWB]
        T3[Button] --> T1
        T4[Battery LED] --- T1
    end
    R2 -- "1. Poll" --> T2
    T2 -- "2. Response + timestamps" --> R2
```

Distance is measured with **Single-Sided Two-Way Ranging (SS-TWR)**:

1. The receiver sends a **poll** frame and records the time it was transmitted.
2. The sender records when the poll arrived, replies after a fixed delay, and puts both of its timestamps in the response.
3. The receiver computes the time of flight from the round-trip time minus the sender's reply delay:
   `ToF = ((T_round − T_reply) / 2)`, and then `distance = ToF × c`.

A new measurement is taken every **300 ms**.

### Signal Filtering
Raw UWB readings can jump because of reflections and the human body blocking the signal. The receiver smooths them in two stages:
- a **5-sample median filter**, which rejects outlier spikes;
- a **5-sample moving average**, which smooths the remaining jitter.

---

## Features

### Receiver band
- **Four selectable alert ranges: 3 m, 7.5 m, 10 m and 30 m.** Each press of the button moves to the next range, and an LED shows which one is active.
- The **vibration motor** runs while the tag is beyond the selected range and stops when it comes back within range.
- **Power off:** pressing again after the last range puts the band into deep sleep. Pressing the button wakes it up.
- **Low-battery indicator** at a threshold of 3.5 V. The battery voltage is read through the ESP32 ADC with factory calibration (curve fitting) and averaged over 16 samples.
- The button is handled by an interrupt with a 200 ms debounce.
- A 20 ms timeout on each ranging attempt means a missing tag can never freeze the band.

### Sender tag
- Replies to ranging polls with precisely timed, delayed responses.
- **Hold the button for 2 seconds** to enter deep sleep; press it to wake.
- Low-battery LED indicator.

---

## Hardware

| Component | Part |
|---|---|
| MCU | ESP32-C3-MINI-1U |
| UWB transceiver | Qorvo DWM3000 module (channel 5, 6.8 Mbps) |
| I/O expander (receiver) | PCF8574 (I2C) |
| Battery charger | TP4054 Li-ion charger, USB-C input |
| Feedback (receiver) | Vibration motor, 4 range LEDs, battery LED |
| Battery sensing | Resistor divider into the ESP32 ADC |

Schematics for both boards are in [`Hardware/`](Hardware/).

---

## Repository Structure

```
Tracker_Band/
├── Firmware/
│   ├── range_rx_v4.ino      # Receiver band: initiator, filtering, alerts, UI
│   └── range_tx.ino         # Sender tag: responder
└── Hardware/
    ├── new tracker receiver.pdf
    └── new trakcer sender.pdf
```

---

## Building & Flashing

1. Install the **Arduino IDE 2.x** and the **ESP32 board package** by Espressif.
2. Install the libraries:
   - a **DW3000 Arduino driver** that provides `dw3000.h`, `spiBegin()` and `spiSelect()`;
   - **PCF8574**, which the receiver needs.
3. Select the board **ESP32C3 Dev Module**.
4. Flash `range_tx.ino` to the sender board and `range_rx_v4.ino` to the receiver board.
5. Open the Serial Monitor at **115200 baud** to see live distance readings.

> Both units must use the same antenna delay values (`TX_ANT_DLY` / `RX_ANT_DLY`). Calibrate these per board for the best accuracy.

---

## Tech Stack
`ESP32-C3` · `UWB / IEEE 802.15.4z` · `Qorvo DW3000` · `Two-Way Ranging` · `SPI` · `I2C` · `Deep sleep` · `Embedded C++ (Arduino)`
