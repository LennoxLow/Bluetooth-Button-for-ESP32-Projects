# Coin-Cell Bluetooth Button 🔘📡
A button that sleeps on a coin cell until you press it, then wakes up and snitches to an ESP32.
Built using an ATtiny85, a Reyax Bluetooth module, one transistor and a frankly unreasonable number of evenings.

---

## 🛠️ As Seen In

This project has a full build guide on [Instructables](INSTRUCTABLES_LINK_HERE), with photos.

---

## ⚠️ What Is This?

Press the button. About 1.7 seconds later, an ESP32 finds out. What it does next is up to you:

- "Turn the lights off."
- "Someone is at the door."
- "I have pressed the button."

There's no app and no phone. Why not just put an ESP32 in the button? Because a coin cell can't feed one. The Bluetooth module draws about 2.4 mA just sitting there and has no sleep mode at all. So the ATtiny keeps it switched off, completely, and only powers it for the few seconds it takes to send one line of text.

The same ESP32 does every job in this build, one at a time: it programs the ATtiny, sets up the Bluetooth module, then becomes the hub. No USBasp, no Arduino Uno.

---

## 🧠 Features

- Sleeps on a CR2032 until pressed
- Short press and long press, so one button gives you two actions
- Reports its own battery voltage with every press
- One LED that tells you everything, if you learn its language
- Hub hangs up straight away and is ready for the next press

---

## 📁 What's In Here

| Folder | Runs on | What it does |
|---|---|---|
| [`esp32-isp/`](esp32-isp/) | ESP32 | Turns the ESP32 into an ATtiny85 programmer |
| [`attiny-blink-test/`](attiny-blink-test/) | ATtiny85 | Blinks an LED, to prove the programmer works |
| [`module-config/`](module-config/) | ESP32 | Names the Bluetooth module and slows it to 9600 baud, then prints PASS or FAIL |
| [`fob/`](fob/) | ATtiny85 | The button firmware, plus the wiring diagram |
| [`hub/`](hub/) | ESP32 | Listens for presses and runs your code |

Every folder opens in Arduino IDE 2, and has a `platformio.ini` if you're that way inclined.

---

## 🧰 Parts List

**The button (fob)**

| Part | Notes |
|---|---|
| ATtiny85 (DIP-8) + 8-pin socket | Socket it. You'll thank me. |
| Reyax RYB2340_Lite | The Bluetooth bit |
| CR2032 + PCB holder | Use a fresh one. A tired cell reads 3 V on a meter and then faints the moment the radio turns on. |
| BC327 transistor | **PNP.** Not a BC337: that one's NPN and won't work. Ask me how I know. |
| Resistors | 100 kΩ (×2), 4.7 kΩ, 10 kΩ, 1 kΩ |
| 100 nF ceramic capacitor (104) | A 10 nF (103) worked fine on mine |
| 47 µF electrolytic | Optional. Mine doesn't have one. |
| LED | Your only feedback. Don't skip it. |
| Tactile button | Or a reed switch and a magnet |
| Perfboard | |

**Everything else:** ESP32 DevKit V1, a USB *data* cable, breadboard, jumpers, a spare LED and 1 kΩ for the blink test, a multimeter.

---

## 🔧 Setup Instructions

### 1. Make the ESP32 a programmer

1. In Arduino IDE 2, install **esp32 by Espressif Systems** (3.x).
2. Flash `esp32-isp/esp32-isp.ino` as **ESP32 Dev Module**.
3. The blue LED double-blinks every 1.5 s. It's ready.

Wire the ATtiny85 on a breadboard:

| ESP32 | ATtiny85 pin |
|---|---|
| 3V3 | 8 |
| GND | 4 |
| GPIO4 | 1 (RESET) |
| GPIO23 | 5 (MOSI) |
| GPIO19 | 6 (MISO) |
| GPIO18 | 7 (SCK) |

Plus a 100 nF cap across pins 8 and 4, and a test LED: pin 3 → 1 kΩ → LED → GND.

> ⚠️ **3V3 only**, never VIN or 5V. The ESP32's pins aren't 5 V tolerant.

If the blue LED fast-blinks, the ATtiny didn't answer. It's almost always MOSI and MISO swapped.

### 2. Program the ATtiny85

1. Add `http://drazzy.com/package_drazzy.com_index.json` to **File > Preferences > Additional boards manager URLs**, then install **ATTinyCore by Spence Konde**.
2. Settings: **ATtiny25/45/85 (No bootloader)**, chip **ATtiny85**, clock **8 MHz (internal)**, **B.O.D. Disabled**, programmer **Arduino as ISP**, port = the ESP32.
3. **Tools > Burn Bootloader. Once per chip. Not optional.** It doesn't install a bootloader, it just sets the fuses (`E2 DF FF`). A new ATtiny85 runs at 1 MHz, and without this everything runs 8× slow. The hub connects, receives pure garbage, and you spend an evening blaming Bluetooth. I did.
4. **Blink test:** open `attiny-blink-test`, then **Sketch > Upload Using Programmer** (Ctrl+Shift+U). One blink a second = good. One blink every 8 seconds = go back to step 3.
5. **The real firmware:** upload `fob/fob.ino` the same way. Nothing happens. It's asleep. That's the point.

PlatformIO people: `cd fob`, set `upload_port`, then `pio run -t fuses` and `pio run -t upload`.

### 3. Set up the Bluetooth module (once)

| Module pin | ESP32 |
|---|---|
| 1 VDD | 3V3 |
| 2 RESET_N | 3V3 |
| 3 RXD | GPIO17 |
| 4 TXD | GPIO16 |
| 5 STATUS | GPIO4 |
| 6 GND | GND |

TX and RX cross over. 3V3 only: the module tops out at 3.8 V.

Flash `module-config/module-config.ino` and open the Serial Monitor at 115200 with **Both NL & CR**. It finds the module, names it `LLSEND-01`, sets it to 9600 baud, and prints PASS or FAIL.

Prefer doing it by hand? Send `AT+NAME=LLSEND-01`, `AT+IPR=9600`, `AT+RESET` at 115200. The reset replies with a burst of zero bytes instead of an OK. Don't panic, that's just how it is.

**Write down the address** from the report (or `AT+ADDR?`). You'll want it for the hub.

### 4. Build the fob

![Fob wiring diagram](fob/wiring.svg)

Each wire colour is one connection. Tick them off as you solder.

Things I learned the hard way, so you don't have to:

- **STATUS is module pin 5. Pin 4 is TXD.** They're right next to each other. Mine went to pin 4 and the fob never sent a thing.
- **R5 (100 kΩ) on STATUS.** Without it the line floats and the fob sees connections that aren't there.
- **If you fit the 47 µF, put it across the battery. Never at the module.** On the module side it has to charge all at once at switch-on, and that resets the ATtiny.
- **C2 right across ATtiny pins 8 and 4**, legs as short as you can.
- **RESET_N goes to the transistor's collector**, not the battery, or the module never fully turns off.
- **BC327 legs**, flat face toward you: Collector, Base, Emitter.
- **Keep the antenna end clear** of the coin cell and anything metal. That's the end opposite the pins.

### 5. Flash the hub

1. Open `hub/hub.ino`.
2. Set `FOB_ADDRESS` to your module's address, or to `""` to match by name only. It ships with mine, and yours isn't mine.
3. Flash it as **ESP32 Dev Module**, open the Serial Monitor at 115200.
4. Press the button.

A real press, start to finish:

```
[48.117 s] found LLSEND-01 (7c:72:e7:a0:97:49), connecting...
[48.236 s] connected (119 ms after it was seen)
[48.843 s] notifications on (characteristic f000c0c2-0451-4000-b000-000000000000), 607 ms after connecting

[49.815 s] >>> FOB EVENT: short press   seq 8   battery 2858 mV
      1698 ms after the hub first saw the fob, 1579 ms after connecting

[50.009 s]   (repeat of seq 8)
[50.031 s] event received, hanging up
[50.037 s] disconnected, scanning again
```

The whole protocol is one line of text, sent three times:

```
B,<event>,<seq>,<battery mV>        e.g.  B,1,42,2987
```

`event` is 1 for a short press, 2 for a hold of 1 s or more. `seq` counts up each press so the hub can ignore the copies. Swap the cell when the battery drops below about 2700 mV; the hub will nag you.

---

## 🧪 Testing

Before you go anywhere near the hub:

1. **No short:** battery out, continuity across + and −. No beep.
2. **It wakes:** press. One quick blip (two if you hold it).
3. **The module powers up:** press, scan with nRF Connect on your phone. `LLSEND-01` shows up for about 15 s.
4. **It gives up politely:** don't connect. Three flashes about 15 s later.

| The LED says | It means |
|---|---|
| 1 quick blip / 2 quick blips | Short / long press seen |
| 1 flash, ~2 s after the press | The hub got it |
| 3 flashes, ~15 s after the press | Nobody was listening |

If it doesn't work:

- **Blip, then nothing at all:** the ATtiny reset when the module switched on. Fresh coin cell.
- **Hub connects, no `FOB EVENT`, and the blips look long:** the ATtiny is at 1 MHz. Burn Bootloader.
- **Hub connects, no `FOB EVENT`, module stays on ~15 s:** STATUS is on pin 4, or R5 is missing.
- **Quick repeat presses get lost (the hub receives just `B,`):** the coin cell sags under back-to-back radio bursts. Give it a few seconds between presses. The 47 µF across the battery *should* help, but I haven't tested that yet.
- **Nothing on the hub at all:** set `VERBOSE = true` in `hub.ino` and check `LLSEND-01` shows up in the scan list.
- **avrdude says `not in sync`:** try again. The ESP32 was still booting.

**See exactly what the fob sends:** set `WIRE_SNIFF_RX_PIN = 16` in `hub.ino`, connect ATtiny pin 6 to ESP32 GPIO16 and GND to GND (not battery +). A healthy fob shows `[wire] B,1,4,3011<0A>`. A fob stuck at 1 MHz shows only `<00>` and `<80>`. That's how I found the clock problem.

---

## 🎛️ Make It Do Something

Right now a press blinks the ESP32's blue LED. That's a placeholder. Everything happens in one function in `hub.ino`:

```cpp
static void onFobEvent(unsigned event, unsigned seq, unsigned batteryMv)
```

A relay, an MQTT message, a web request, a doorbell, a very small and unconvincing panic button. Keep it short, or hand slow work to its own task, so the hub gets back to scanning.

Fob tweaks live at the top of `fob.ino`: `BANDGAP_MV` calibrates the battery reading, `OSCCAL_TRIM` fixes garbled text if the fuses are already right, and `ACK_FLASH = false` turns off the blips.

---

## 💡 Improvement Ideas

Here's what's left for v2 if you're up to the task:

- **Measure the sleep current.** The target is under 1 µA, but I haven't actually measured it, so "the battery lasts years" is a hope, not a fact. Meter in series with the cell on µA, ESP32 disconnected, a few seconds after the last press. Don't press the button while the meter's on µA or the ATtiny will reset.
- **Test the 47 µF fix** for quick repeat presses.
- **Broadcast instead of connect.** Faster and kinder to the battery, but this module can't set its own advertising data, so it needs a different radio.
- **ATtiny1616 / 3216 port** for a smaller board (needs UPDI programming, not the ESP32 ISP).
- **A case.** Mine is currently a perfboard and optimism.

---

## 📮 Build One?

If you build one, I'd love to see it. If you think of something better for the button to do, open an issue or drop a comment on the Instructable.

---

## 🖤 License

Just attribute me and do whatever. Just don't blame me when it summons the ESP32 at 3 am.

`esp32-isp` is a port of the ArduinoISP example (Copyright (c) 2008-2011 Randall Bohn, BSD license), so keep its notice in that file. ATTinyCore is by Spence Konde.
