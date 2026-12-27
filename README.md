# PPG
Bare-metal PPG, heart rate (BPM), SpO2, and respiration rate (RPM) monitor on ATmega32 using a MAX30100 sensor over I2C. Originally prototyped on Arduino, then ported to AVR C (MPLAB XC8).

## Hardware
- **MCU:** ATmega32 with external **11.0592 MHz** crystal
- **Sensor:** MAX30100 pulse oximeter / heart-rate sensor
- **Programmer:** AVR ISP programmer (e.g., USBasp) for flashing the ATmega32
- **USB-to-UART Bridge:** Silicon Labs CP210x (CP2102) USB-to-TTL serial adapter
- **Enclosure:** Sensor module mounted inside a plastic ring using double-sided tape for stable finger contact

### Wiring
#### MAX30100 → ATmega32
| MAX30100 Pin | ATmega32 Pin | Notes |
|---|---|---|
| SCL | `PC0` | TWI (I2C) clock (~307 kHz) |
| SDA | `PC1` | TWI (I2C) data |
| GND | `GND` | Common ground |

#### Silicon Labs CP210x (USB-to-UART) → ATmega32
| CP210x Pin | ATmega32 Pin | Notes |
|---|---|---|
| RXD | `PD1` (TXD) | Serial output (`115200 8N1`) |
| TXD | `PD0` (RXD) | Optional (not used by firmware) |
| GND | `GND` | Common ground |

#### MAX30100 → Silicon Labs CP210x (USB-to-UART)
| MAX30100 Pin | CP210x Pin | Notes |
|---|---|---|
| VIN | `3.3V` | Power for MAX30100 module |

## Build & Firmware Details
- **Compiler:** MPLAB XC8 (AVR)
- **System Tick:** Timer1 in CTC mode (`clk/64`, 200 Hz → 5 ms tick)
- **I2C (TWI):** Custom polling driver with timeout/bus-reset protection

## Signal Processing
1. **PPG Waveform:** Exponential DC removal filter on the raw IR signal to isolate the pulsatile (AC) component.
2. **Heart Rate (BPM):** Adaptive peak threshold with beat-to-beat interval validation (350–1400 ms) and a 4-beat history buffer for smoothing.
3. **Respiration Rate (RPM):** Combines Respiratory-Induced Intensity Variation (RIIV from dual-speed baseline filters) and Respiratory Sinus Arrhythmia (RSA from beat-interval variation). Resets to `0` if no breath is detected for 10 seconds.
4. **SpO2 Estimation:** Ratio-of-ratios calculation from Red and IR AC/DC components using the linear approximation `104.0 - 17.0 * R` with smoothing.

## Notes
- **Arduino Prototype (`sketch_nov20a.ino`):** Included for reference as the initial test stage before porting to ATmega32. *Disclaimer: The original Arduino base code is not mine, I edited and adapted it to fit this project.*

## Output / Signal Plot

### Raw PPG Signal

<img width="872" height="442" alt="image" src="https://github.com/user-attachments/assets/c795d229-93b5-4ab2-b292-0ef82344d685" />


