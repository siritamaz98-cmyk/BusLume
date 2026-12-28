# BusLume

**BusLume** is an Android application for monitoring, transmitting, recording and analyzing automotive CAN bus traffic.

The project is focused on practical CAN research: finding vehicle signals, checking hypotheses against recorded traces, working with DBC data, and building a community-driven library of verified CAN signals.

[⬇️ Download the latest BusLume release](https://github.com/siritamaz98-cmyk/BusLume/releases/latest)

## Video overview

[![Watch the BusLume overview](https://img.youtube.com/vi/s3H_9ZLg0uA/hqdefault.jpg)](https://youtu.be/s3H_9ZLg0uA)

- 🇺🇦 [BusLume — мобільний CAN-аналізатор для Android](https://youtu.be/zmAvGqz666c)
- 🇬🇧 [BusLume — Mobile CAN Analyzer for Android](https://youtu.be/s3H_9ZLg0uA)
- 🇺🇦 [Автоматичний пошук CAN-сигналів — гальма, акселератор, двері та оберти двигуна](https://youtu.be/RBn4Ba7d7vU)

> 🚧 BusLume is under active development and real-world testing.

## 🇺🇦 Українською

**BusLume** — це Android-застосунок для моніторингу, передавання, запису та аналізу даних автомобільної CAN-шини.

Проєкт орієнтований на практичне дослідження автомобільних CAN-мереж: пошук сигналів автомобіля, перевірку гіпотез за записаними трасами, роботу з DBC-даними та створення спільної бібліотеки перевірених CAN-сигналів.

Основні можливості BusLume:

- моніторинг CAN-трафіку в реальному часі;
- передавання CAN-кадрів з налаштуванням ID, DLC, DATA та періоду;
- запис, відтворення, фільтрація та порівняння CAN-трас;
- статистика ID, байтів і бітів, графіки та Bit View;
- GPS-пошук ID швидкості автомобіля;
- автоматичний пошук кандидатів сигналів і контрольоване тестування;
- інструменти для роботи з DBC;
- локальна та спільна бібліотека CAN-сигналів;
- збереження фрагментів трас як доказу для перевірених сигналів;
- підключення через Bluetooth та USB;
- український та англійський інтерфейс.

BusLume активно розробляється та перевіряється на реальних автомобілях. Відгуки, тестування, знайдені CAN-сигнали та приклади трас допомагають розвитку проєкту.

[⬇️ Завантажити останню версію BusLume](https://github.com/siritamaz98-cmyk/BusLume/releases/latest)

## What BusLume can do

- Real-time CAN monitoring
- CAN frame transmission with configurable ID, DLC, DATA and period
- Multiple CAN ID filtering and search
- CAN trace recording and playback
- Trace filtering and comparison
- ID / byte / bit statistics
- Selected-byte graphs and Bit View
- GPS-assisted vehicle-speed signal search
- Automatic signal candidate search
- Controlled signal testing
- DBC tools
- Local CAN signal library
- Shared community CAN library
- Verification trace fragments for saved signals
- Bluetooth and USB connectivity
- Ukrainian and English interface

## Screenshots

### CAN Monitor
Real-time CAN traffic monitoring with ID filtering, full frame data and tools for working with captured frames.

<img src="monitor.jpg" width="330" alt="BusLume CAN Monitor">

### Transmitter
Create and transmit CAN frames with configurable ID, DLC, data bytes and transmission period. Multiple frames can be prepared for independent transmission.

<img src="transmitter.jpg" width="330" alt="BusLume CAN Transmitter">

### CAN Trace Recording
Record CAN traffic for later playback and analysis. GPS can be used as a reference while researching vehicle-speed signals.

<img src="trace-record.jpg" width="330" alt="BusLume CAN Trace Recording">

### Trace Analysis
Open recorded traces, filter CAN IDs and DATA, play frames back, select ranges and launch analysis tools.

<img src="trace-analysis.jpg" width="330" alt="BusLume CAN Trace Analysis">

### Analysis Tools
BusLume includes tools for ID/byte/bit statistics, byte graphs, Bit View, trace comparison, GPS speed-ID search, automatic signal search, controlled testing, filtered trace export and DBC work.

<img src="analysis-tools.jpg" width="330" alt="BusLume Analysis Tools">

### CAN Library
Save discovered signals locally and work with the shared CAN library. Vehicle profiles help organize known IDs and verification data.

<img src="library.jpg" width="330" alt="BusLume CAN Library">

## Community CAN Library

One of BusLume's main goals is to make CAN research reusable. A discovered signal can be associated with a vehicle and saved together with supporting information. Verification trace fragments can be attached as evidence so that signals can be checked instead of being treated as unexplained raw IDs.

## Hardware

Dedicated **BusLume hardware** is also under development. The current direction is an ESP32-based automotive CAN interface with USB and wireless connectivity, protected automotive power input and switchable CAN termination.

BusLume can also be developed and tested with compatible CAN interfaces during the project's hardware development phase.

### ESP32 + MCP2518FD standalone CAN prototype

The current working standalone controller uses an **ESP32 DevKit V1 (30-pin)**, an **MCP2518FD** module, a 128x64 I²C OLED, a PS2 joystick and two buttons. It supports autonomous monitoring/transmission plus USB and Bluetooth SLCAN operation. It starts in listen-only mode and transmits only when you send a frame, supports 5 kbit/s to 1 Mbit/s including 800 kbit/s, and shows live frames on the OLED Monitor.

The complete tested firmware, illustrated wiring guide, EasyEDA schematic and exact net-label tables are published here:

[⚡ ESP32 + MCP2518FD hardware, firmware and wiring](hardware/esp32-mcp2518fd/README.md)

### Arduino + MCP2515 prototype

The early BusLume development interface based on **Arduino Nano + MCP2515 + HC-05** is documented separately, including wiring, CAN termination, power notes and EasyEDA/Gerber file information.

[🔧 Arduino + MCP2515 hardware documentation](hardware/arduino-mcp2515/README.md)

### ESP32 + MCP2515 standalone prototype

The current standalone ESP32 test unit with TXS0108E level shifting, MCP2515 (8 MHz crystal), OLED and joystick is documented here:

[🔌 ESP32 + MCP2515 hardware documentation](hardware/esp32-mcp2515/README.md)

## Project status

BusLume is currently in active development. Interfaces, analysis tools and data structures may change as testing continues.

Public BusLume releases use their own release numbering independently from internal development, beta and fix builds.

## Feedback and contributions

Real-world testing is especially useful. Bug reports, feature suggestions, CAN research, verified signals, trace examples, hardware testing and UI/UX feedback are welcome.

Use **GitHub Issues** for reproducible bugs and feature requests, and **GitHub Discussions** for questions, ideas and CAN research.

## Support BusLume

BusLume is developed as an independent project. If you find the project useful and would like to support its continued development, testing and hardware prototyping, you can support BusLume on Ko-fi.

[☕ Support BusLume on Ko-fi](https://ko-fi.com/buslume)

## Safety

> **BusLume is experimental software. Use it at your own risk.**

Automotive CAN networks may control safety-critical vehicle systems. Transmitting incorrect CAN frames can cause unexpected vehicle behavior, faults or damage. Do not transmit frames to a vehicle unless you understand their function and possible consequences.

For initial experiments, a bench setup or dedicated test hardware is strongly recommended.

---

**BusLume — illuminate the CAN bus.**
