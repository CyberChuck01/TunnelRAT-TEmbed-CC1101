# Tunnel R.A.T. — LilyGO T-Embed CC1101

<p align="center"><img src="rat_bg.png" width="150" alt="Tunnel R.A.T."></p>

<p align="center">
  <a href="https://cyberchuck01.github.io/TunnelRAT-TEmbed-CC1101/"><img src="https://img.shields.io/badge/%E2%9A%A1_Web_Flasher-Flash_in_browser-ff3b3b?style=for-the-badge" alt="Web Flasher"></a>
  <img src="https://img.shields.io/badge/MCU-ESP32--S3-333?style=for-the-badge" alt="ESP32-S3">
</p>

Custom ESP32-S3 firmware turning the **LilyGO T-Embed CC1101** into a branded RF / pentest multitool — part of the CyberChuck **Tunnel R.A.T.** family.

## ⚡ Flash it in your browser

**→ [Open the web flasher](https://cyberchuck01.github.io/TunnelRAT-TEmbed-CC1101/)**

Desktop **Chrome** or **Edge**, plug the T-Embed in over USB-C, click **Flash**, pick the serial port. No Arduino IDE needed. (If no port shows, hold **BOOT** while plugging in.)

## Features

- **Radios:** Wi-Fi, BLE, Sub-GHz (CC1101), 2.4 GHz nRF24, NFC (PN532), IR
- **Radar** with selectable real targets + Geiger-style audio lock-on
- **Prowl** — airspace counter-surveillance (trackers, 2.4 GHz, deauth-in-air)
- **Net Guard** — LAN intrusion monitor on a joined network (new-device alerts)
- **Sub-GHz:** scan, spectrum/waterfall, OOK analyze, record/replay RAW, fixed-code decode, **rolling-code analyzer** (educational), SD **signal library**, jam
- **NFC:** scan, dump, write-clone, **UID emulation (beta)**, NDEF read/write
- **IR:** capture, replay, **universal remote**, TV-B-Gone, **IR code library**
- **BadUSB** HID keystroke injection (USB-OTG mode)
- **WebUI** — themed phone/laptop control panel + SD file manager (download/delete)
- **On-device file manager**, capture browser, themes, wheel/grid UI, battery + clock
- **Captive-portal lab** (educational, your own AP, stores nothing)

## Hardware

LilyGO T-Embed CC1101 — ESP32-S3-WROOM-1 (16 MB flash / 8 MB PSRAM), ST7789 170×320, CC1101 sub-GHz, PN532 NFC, WS2812 ring, MAX98357 speaker, BQ27220 fuel gauge, rotary encoder. Add-on nRF24 optional.

## Building from source

Arduino IDE, **ESP32 core 3.3.13**, board **ESP32S3 Dev Module**. Libraries: TFT_eSPI, RadioLib, RF24, Adafruit_PN532, NimBLE-Arduino, IRremoteESP8266, Adafruit_NeoPixel, mathertel RotaryEncoder.

1. Copy `src/Setup901_TunnelRAT_TEmbed_CC1101.h` into `TFT_eSPI/User_Setups/` and select it in `User_Setup_Select.h`.
2. Keep `TunnelRAT_TEmbed_CC1101.ino`, `rat_logo.h`, `rat_bg.h` in the sketch folder.
3. Compile and upload.

### Optional: enable Wi-Fi deauth

Deauth is gated off because core 3.3.13 blocks raw management frames. To enable it, drop `platform.local.txt` into your ESP32 core folder (`…/packages/esp32/hardware/esp32/3.3.13/`) and **restart the Arduino IDE**. It adds `-zmuldefs` so the sketch's frame-sanity override links, plus `-DTRAT_DEAUTH`.

## Responsible use

All transmit/attack features are behind an on-device ARM/consent screen. The rolling-code analyzer and captive-portal lab are **study tools** — they reveal how the protocols work and do not execute attacks against third parties. Use this only on networks, devices, and signals you own or are explicitly authorized to test. You are responsible for complying with the laws in your area.
