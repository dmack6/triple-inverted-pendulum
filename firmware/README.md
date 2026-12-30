# Firmware (ESP32-S3)

Open `triple_pendulum/triple_pendulum.ino` in the Arduino IDE. The other four files open as tabs. The original sketch was compiled with **esp32 by Espressif Systems 3.3.12**.

## Board settings

| Setting | Value |
|---|---|
| Board | ESP32S3 Dev Module |
| Flash Size | 16MB (128Mb) |
| Flash Mode | QIO 80MHz |
| PSRAM | OPI PSRAM |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |
| USB Mode | Hardware CDC and JTAG |
| Upload Mode | UART0 / Hardware CDC |
| USB CDC On Boot | Disabled for the COM/UART port, enabled for native USB |

## First upload

1. Keep the 24 V motor supply disconnected and upload over USB.
2. Open the Serial Monitor at **230400 baud** with **Newline** and send `INPUTS`. A reply containing `bench=1` means the sketch is running.
3. With one joint hanging still, send `RESET`, then `CAL_DOWN`, then `LOG` to stream readings. `STOP` ends logging.

The sketch starts in single-sensor bench mode. Set `BENCH_J1_ONLY` to 0 in `hardware_config.h` for the three-sensor build.

## Motion is locked by default

The motor will not move until all three of these are true:

- **Measured model:** the tables were generated from real measurements (`TIP_PARAMETERS_MEASURED`, written by the tools in `control/`). Don't edit it by hand.
- **`MOUNT_PULL_TEST_PASSED`:** each rail end has been pushed with at least 20 N along and across the rail, with no sliding, rocking or cracking.
- **`HARDWARE_COMMISSIONED`:** with the belt off, you have checked supply polarity, wiring, stop button, alarm, limit switches, motor direction, and that the drive is disabled when the ESP32 is reset or unpowered.

These checks are a minimum, not a full commissioning procedure. Keep a hand on the stop button and stay clear of the links and rail ends whenever the motor is powered.

## Commands

The full list is at the top of `triple_pendulum.ino`. The main ones:

| Command | What it does |
|---|---|
| `CAL_DOWN` | Zero the encoders with the links hanging still |
| `HOME` | Find the left limit switch, then centre the cart |
| `SWING 1` | One swing-up and balance attempt |
| `STOP` | Stop |

`SEQ` and `NEXT` run an experimental pose sequence. They stay locked each session until you send `UNLOCK` with the code word from `hardware_config.h`. In simulation the sequence fails on a large share of randomized builds, and a failure can twist the sensor wires or hit the rail end.
