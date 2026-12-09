# AIreka-Tinymaix

**Sipeed M0sense (Bouffalo Lab BL702) TinyMaix + MaixHub Edge AI Firmware & Toolchain**

All-in-one multi-sensor TinyML firmware, persistent **MaixHub `.tmdl` XIP Flash hot-loader**, and **Termux / Desktop USB-CDC & UF2** toolkit for the **Sipeed M0sense** (`BL702` 32-bit RISC-V `RV32IMAFC` @ 144 MHz with hardware single-precision FPU, 132 KB SRAM, 512 KB XIP Flash, BLE 5.0, onboard analog microphone, QMI8658A 6-axis IMU, RGB LED, and optional 0.96" `160×80` ST7735S IPS LCD).

---

## Key Features

- **TinyMaix `TM_OPT1` RV32F Engine (`< 20 KB` static SRAM workspace, zero heap fragmentation)**:
  - Hardware microsecond layer/model profiler wired to BL702 CLINT `mtimer` (`TM_GET_US()`).
  - Supports **MaixHub Classification** (`TMPP_UINT2INT` & custom `(x - mean) / std` quantization) and **MaixHub FOMO Object Detection** (`fomo_decode`).
- **4 Live On-Device TinyMaix Modes** (cycle with short press on **`BTN` (`GPIO 2`)** or `ai_mode` over USB-CDC / BLE):
  1. **`KWS-Audio` (`kws_xiaowen.tmdl`, `64×40×1` INT8)**: Continuous 16 kHz DMA audio capture from the onboard analog microphone (`GPIO 17`, 24.576 MHz Audio PLL, 14-bit 16× oversampling) → real-time 512-point radix-2 FPU FFT + `0.97` pre-emphasis + 40-bin Log-Mel spectrogram → Keyword Spotting (`"Hi Xiaowen"`, `"Nihao Wenwen"`, `"Background"`).
  2. **`IMU-Gesture` (`imu_gesture_q.tmdl`, `32×6×1` INT8, 1.5 KB Flash / 584 B RAM)**: 50 Hz 6-axis accelerometer + gyroscope capture (`QMI8658A` @ `0x6A`/`0x6B` with automatic `MSA301` @ `0x26` fallback on `I2C0` `GPIO 26/27`) classifying **`Idle`**, **`Wave`**, **`Tilt`**, **`Rotate`**, and **`Tap`**.
  3. **`MNIST-Digit` (`mnist_valid_q.tmdl`, `28×28×1` INT8)**: Built-in TinyMaix benchmark & digit classifier.
  4. **`MaixHub-TMDL` (Zero-Copy XIP Flash User Model Slot @ `0x00070000`)**: Upload any custom **MaixHub** or `tflite2tmdl.py` `.tmdl` model (up to 63 KB, CRC32-verified) over USB-CDC **without recompiling firmware** — persists across reboots and executes directly out of BL702 XIP Flash (`0` bytes of RAM used for weights!).
- **Dual-Mode 0.96" `160×80` ST7735S LCD & RGB LED UI** (`GPIO 23/24/25`, `CS=GPIO 1`):
  - Live `160×80` dashboard with active model, top class, confidence bar, latency (`ms`), and live sensor telemetry; long-press `BTN` (`~1s`) or run `lcd_mode 0|1` to switch between the 0.96" LCD and color-coded onboard RGB LED.
- **Two Firmware Builds (`dist/`)**:
  - `aireka_tinymaix.{uf2,bin}` — Standard build (Sensors + TinyMaix + MaixHub XIP Loader + LCD/LED + USB-CDC Shell).
  - `aireka_tinymaix_ble.{uf2,bin}` — Adds **BL702 BLE 5.0 Peripheral (`AIreka-M0sense`)** GATT service `0xFFF0` (`0xFFF1` JSON inference notifications + `0xFFF2` remote mode/display control).
- **Standalone Battery-Safe USB-CDC**: Non-blocking USB enumeration timeout (`1.2s`) so M0sense boots cleanly both on a PC/phone USB port and standalone on a 5V battery pack.

---

## Hardware Pinout (Sipeed M0sense)

| Function | BL702 Pin | Details |
| :--- | :--- | :--- |
| **Analog Microphone** | `GPIO 17` (`ADC0_CH2`) | 16 kHz continuous DMA via 24.576 MHz Audio PLL |
| **IMU I2C0 (`SCL` / `SDA` / `INT`)** | `GPIO 26` / `GPIO 27` / `GPIO 0` | Onboard QMI8658A (`0x6A`) / MSA301 (`0x26`) |
| **User Button (`BTN`)** | `GPIO 2` | Short press: next AI mode · Long press: LCD ↔ RGB LED |
| **0.96" LCD (`SCK`/`MOSI`/`DC`/`CS`)** | `GPIO 23` / `24` / `25` / `1` | ST7735S `160×80` SPI (shared with active-low RGB LED `B/G/R`) |
| **USB 2.0 Full-Speed** | Native `USB_DP` / `USB_DM` | UF2 drag-and-drop bootloader + interactive USB-CDC shell |

---

## Building (Termux + Debian Proot or Linux)

```bash
chmod +x build.sh tools/*.sh tools/*.py

# Build both standard and BLE 5.0 firmwares (.bin + .uf2 in dist/):
./build.sh all
```

Outputs in `dist/`:
- `dist/aireka_tinymaix.uf2` & `dist/aireka_tinymaix_bl702.bin`
- `dist/aireka_tinymaix_ble.uf2` & `dist/aireka_tinymaix_ble_bl702.bin`

---

## Flashing to Sipeed M0sense

### Drag-and-Drop UF2 (No drivers needed)
1. Hold **`BOOT`** on the M0sense, tap **`RESET`** (or plug in USB-C while holding `BOOT`), then release `BOOT`.
2. Copy `dist/aireka_tinymaix.uf2` (or `dist/aireka_tinymaix_ble.uf2`) onto the **`M0SENSE`** removable USB drive:
   ```bash
   python3 tools/m0sense_tool.py flash-uf2 dist/aireka_tinymaix.uf2
   ```
   The board automatically flashes and reboots into **AIreka-Tinymaix**.

---

## Hot-Uploading MaixHub `.tmdl` Models & USB-CDC CLI

### From Termux (Android USB-OTG) or Linux/macOS
```bash
# Hot-upload any MaixHub .tmdl model into M0sense XIP Flash (0x00070000) without recompiling:
# (On Termux:)
DEV=$(termux-usb -l | python3 -c "import sys,json; print(json.load(sys.stdin)[0])")
termux-usb -r -E -e "python3 ~/AIreka-Tinymaix/tools/m0sense_tool.py upload-model ~/AIreka-Tinymaix/models/kws_xiaowen.tmdl --name KWS --labels Hi_Xiaowen,Nihao_Wenwen,Background" "$DEV"

# (On Linux/macOS with /dev/ttyACM0:)
python3 tools/m0sense_tool.py --port /dev/ttyACM0 upload-model models/imu_gesture_q.tmdl --name Gesture --labels Idle,Wave,Tilt,Rotate,Tap

# Inspect any .tmdl or convert .tmdl <-> C header:
python3 tools/inspect_tmdl.py models/kws_xiaowen.tmdl

# Record a 6-axis IMU CSV dataset from M0sense:
python3 tools/m0sense_tool.py record-imu gesture_capture.csv --samples 200
```

### Interactive USB-CDC Shell Commands (`2000000` / any CDC baud)
- `ai_status` — Show active TinyMaix model, tensor shape, Flash/RAM footprint, prediction, latency (`µs`), IMU, Mic, and BLE status
- `ai_mode <kws|imu|mnist|maixhub>` — Switch active TinyMaix model
- `ai_bench` — Run full accuracy & microsecond latency self-test across all models
- `ai_stream <0|1>` — Stream live JSON inference & sensor telemetry over USB-CDC
- `imu_read [count]` — Capture `count` 50 Hz 6-axis IMU CSV rows
- `mic_spec` — Display live 40-bin ASCII Log-Mel audio spectrum from `GPIO 17`
- `tmdl_info` — Inspect persistent MaixHub `.tmdl` model in XIP Flash (`0x00070000`) + `tm_stat` layer breakdown
- `lcd_mode <0|1>` — Toggle between 0.96" `160×80` ST7735S LCD (`1`) and onboard RGB LED (`0`)
