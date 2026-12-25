<h1 align="center">ESP32 Line Follower Robot</h1>

<p align="center">A line follower with 8 sensors, PID steering, Bluetooth tuning and its own PCB design.</p>

<p align="center">
  <a href="https://github.com/SujailXD"><img alt="Made by SujailXD" src="https://img.shields.io/badge/Made%20by-SujailXD-6e8bff?style=for-the-badge&logo=github&logoColor=white"></a>
</p>

<p align="center">
  <img alt="board ESP32" src="https://img.shields.io/badge/board-ESP32-E7352C?logo=espressif&logoColor=white">
  <img alt="control PID 500 Hz" src="https://img.shields.io/badge/control-PID%20500%20Hz-6e8bff">
  <img alt="PCB KiCad" src="https://img.shields.io/badge/PCB-KiCad-314CB0?logo=kicad&logoColor=white">
  <img alt="license MIT" src="https://img.shields.io/badge/license-MIT-1c2230">
</p>

<p align="center"><img src="hardware/LFR_preview.png" alt="PCB layout preview, not routed yet" width="420"></p>

## Simulation

<p align="center"><a href="https://sujailxd.github.io/esp32-line-follower-robot/simulation/"><img src="media/simulation.gif" alt="ESP32 Line Follower Robot simulation" width="760"></a></p>

<p align="center"><b><a href="https://sujailxd.github.io/esp32-line-follower-robot/simulation/">Open the live simulation</a></b> | <b><a href="media/simulation.mp4">Watch the simulation video</a></b></p>

You can also download this repository and open [`simulation/index.html`](simulation/index.html) in a browser. The simulation follows the project's logic in a simplified way.

## Features

- Eight TCRT5000 sensors read through a 74HC4051 multiplexer
- PID control loop running 500 times a second
- Tune it live over Bluetooth or USB and save the values in flash
- One-button calibration
- Keeps turning towards the last known side when it loses the line
- Stops when a 2S LiPo drops below 6.4 V
- Works with black or white lines (`LINE_IS_BLACK`)

## Hardware

ESP32 DevKit V1 (30-pin), TB6612FNG motor driver, two 6 V N20 motors, 8 x TCRT5000, 74HC4051, MP1584 5 V buck converter and a 2S LiPo. The encoder and OLED connectors are for later; the current code doesn't use them.

| ESP32 | Goes to |
|---|---|
| GPIO36 | 74HC4051 output (Z) |
| GPIO16 / 17 / 18 | 74HC4051 S0 / S1 / S2 |
| GPIO25 / 26 / 27 | TB6612 PWMA / AIN1 / AIN2 (left motor) |
| GPIO13 / 14 / 4 | TB6612 PWMB / BIN1 / BIN2 (right motor) |
| GPIO12 | TB6612 STBY, with a 10k pull-down to GND |
| GPIO39 | Battery voltage divider (100k / 33k) |
| GPIO5 / GPIO15 | START / CAL button to GND |

The 10k pull-down on GPIO12 is required. It keeps the motors off while the ESP32 starts.

## PCB

> **The PCB is not finished.** The parts are placed and the connections are defined, but the tracks still need routing. Don't order it yet.

The [`hardware`](hardware) folder has the [KiCad](https://www.kicad.org/) files, the [netlist](hardware/LFR_netlist.txt) and the Python script that generates the board.

## Getting started

1. In the Arduino IDE, install [**esp32 by Espressif**](https://github.com/espressif/arduino-esp32) (version 3.x) from the Boards Manager.
2. Open [`firmware/LFR_ESP32/LFR_ESP32.ino`](firmware/LFR_ESP32/LFR_ESP32.ino), choose **ESP32 Dev Module** and upload.
3. Put the robot on the line and press **CAL**. It sweeps over the line for 3 seconds.
4. Press **START**. It moves after 1 second. Press again to stop.

## Tuning

Connect to Bluetooth device **LFR**, or use the Serial Monitor at **115200**. End each command with a new line.

| Command | Action |
|---|---|
| `p0.07` / `i0` / `d1.2` | Set Kp / Ki / Kd |
| `s450` | Set the base speed (0 to 767) |
| `go` / `stop` / `cal` | Start / stop / calibrate |
| `save` | Save the tuning |
| `show` / `raw` / `bat` | Show settings / raw sensor values / battery voltage |

Start slow with Ki at 0. Raise Kp until the robot follows the line but wobbles, then raise Kd until the wobble settles.

## More projects by SujailXD

- [MuseBot](https://github.com/nebucoders/MuseBot), a robot museum guide
- [ESP32 Microbot](https://github.com/SujailXD/esp32-microbot)
- [ESP32 Driver Guide](https://github.com/SujailXD/esp32-driver-guide)
- [ESP32 Bluetooth Car Controller](https://github.com/SujailXD/esp32-bluetooth-car-controller)

## Author

Made by **[SujailXD](https://github.com/SujailXD)** (Sujail Bin Abdullah).

- Email: [sujail.info@gmail.com](mailto:sujail.info@gmail.com)
- Instagram: [@sujail_abdullah](https://www.instagram.com/sujail_abdullah/)
- GitHub: [@SujailXD](https://github.com/SujailXD)

<a href="https://github.com/SujailXD"><img src="assets/nebucoders-logo.png" alt="NebuCoders" height="28"></a>

## License

[MIT](LICENSE)
