# FallWatch: breadboard prototype

FallWatch is a wrist-watch prototype that detects falls and shows you the way home over the roads, offline, using OpenStreetMap data stored on a micro SD card.

```
FallWatch/
├── HardwareTest/HardwareTest.ino   flash this first: checks every module
├── FallWatch/                      the watch firmware (open FallWatch.ino)
│   ├── FallWatch.ino   main loop, screens, alarm, logging
│   ├── config.h        pins and every tunable number
│   ├── fall_detector.h MPU-6050 driver and fall-detection algorithm
│   ├── osm_map.h       map.bin loader and "way home" routing
│   └── helpers.h       button, vibration motor, breadcrumbs, line clipping
└── tools/make_map.py   PC script: OpenStreetMap to map.bin
```

---

## 1. Parts list

| Part | Qty | Notes |
|---|---|---|
| Seeed XIAO ESP32-S3 | 1 | with the U.FL Wi-Fi antenna attached |
| GY-NEO6MV2 GPS (u-blox NEO-6M) | 1 | with the ceramic patch antenna plugged into the U.FL connector |
| GY-521 MPU-6050 | 1 | |
| 0.96" SSD1306 OLED, I2C, 4-pin | 1 | |
| Micro SD SPI module (AMS1117 + 74LVC125A) | 1 | plus a micro SD card of 32 GB or less, formatted FAT32 |
| 10 mm coin vibration motor | 1 | the second one is a spare |
| 3.7 V 400 mAh LiPo | 1 | |
| NPN transistor: 2N2222, BC547 or S8050 | 1 | drives the motor |
| 1 kΩ resistor | 1 | transistor base |
| 1N4148 or 1N4007 diode | 1 | flyback protection for the motor |
| Tactile push button | 1 | |
| 100 µF electrolytic capacitor | 1 | supply buffer (the GPS and motor draw current in bursts) |
| 0.1 µF ceramic capacitor | 1 | across the motor (optional) |

---

## 2. Wiring chart

### Pin map of the XIAO ESP32-S3

| XIAO pin | GPIO | Goes to | Function |
|---|---|---|---|
| D0 | 1 | SD **CS** | SPI chip select |
| D1 | 2 | 1 kΩ, then transistor **base** | vibration motor |
| D2 | 3 | push button (other leg to GND) | input with internal pull-up |
| D3 | 4 | MPU-6050 **INT** | motion interrupt (reserved) |
| D4 | 5 | OLED **SDA** and MPU-6050 **SDA** | I2C data |
| D5 | 6 | OLED **SCL** and MPU-6050 **SCL** | I2C clock |
| D6 | 43 | GPS **RX** | UART TX out of the XIAO |
| D7 | 44 | GPS **TX** | UART RX into the XIAO |
| D8 | 7 | SD **SCK** | SPI clock |
| D9 | 8 | SD **MISO** | SPI data in |
| D10 | 9 | SD **MOSI** | SPI data out |
| 3V3 | – | **+ rail** of the breadboard | powers every module |
| GND | – | **– rail** of the breadboard | common ground |
| 5V | – | SD **VCC** (USB prototype only, see the SD note) | |
| BAT+ / BAT− pads (underside) | – | LiPo red / black | battery and charging |

All 11 pins are in use.

### Module by module

**GPS (GY-NEO6MV2)**
| GPS pin | Connect to |
|---|---|
| VCC | 3V3 rail |
| RX | D6 |
| TX | D7 |
| GND | GND rail |

TX and RX cross over: the GPS TX goes to the XIAO RX (D7).

**MPU-6050 (GY-521)**
| MPU pin | Connect to |
|---|---|
| VCC | 3V3 rail |
| GND | GND rail |
| SCL | D5 |
| SDA | D4 |
| XDA | not connected |
| XCL | not connected |
| AD0 | GND (sets I2C address 0x68) |
| INT | D3 |

**OLED (SSD1306)**
| OLED pin | Connect to |
|---|---|
| GND | GND rail |
| VCC | 3V3 rail |
| SCL | D5 |
| SDA | D4 |

**Micro SD module**
| SD pin | Connect to |
|---|---|
| CS | D0 |
| SCK | D8 |
| MOSI | D10 |
| MISO | D9 |
| VCC | see the note below |
| GND | GND rail |

> **SD power note.** The module's AMS1117 regulator needs 4.5–5.5 V at VCC.
> * **On the breadboard over USB:** connect VCC to the XIAO's **5V** pin. This is the simplest option.
> * **On battery:** the 5V pin has no 5 V when running from the battery. Leave VCC unconnected and solder a wire from the 3V3 rail to the AMS1117's **output**, which is the large metal tab (the same net as its middle pin). This bypasses the regulator. The 74LVC125A level shifter is then powered from 3.3 V, which it supports.

**Vibration motor driver (NPN transistor)**
```
 3V3 rail ──────────┬───────────────┐
                    │               │
              motor (+) red     diode cathode (stripe)
                    │               │
              motor (−) blue    diode anode
                    │               │
                    └──────┬────────┘
                           │
                       Collector
 D1 ──[ 1 kΩ ]──────── Base        NPN (2N2222 / BC547 / S8050)
                       Emitter
                           │
 GND rail ─────────────────┘
```
* Put the diode **across the motor**, with the stripe to 3V3. It absorbs the voltage spike when the motor switches off.
* The 0.1 µF ceramic capacitor (optional) also goes across the motor. It reduces electrical noise.
* Check the transistor's pin order (E-B-C) in its datasheet. 2N2222, BC547 and S8050 differ.

**Push button**: one leg to D2 and the diagonally opposite leg to GND. No resistor is needed. Don't hold the button while plugging in USB, because D2 is a boot strapping pin.

**Supply buffer**: put the 100 µF capacitor across the 3V3 and GND rails, close to the GPS. The longer leg (+) goes to 3V3.

**Battery**: solder the LiPo to the BAT+ and BAT− pads on the underside of the XIAO. **BAT− is the pad nearest the USB-C connector.** Check the cell's wire polarity with a multimeter before soldering, because wire colours are not always reliable. Leave the battery off until the hardware test passes on USB.

### Current budget on the 3V3 pin
| Module | Current |
|---|---|
| GPS | ~40 mA |
| OLED | ~20 mA |
| SD card | up to ~100 mA while writing |
| Motor | ~90 mA |
| MPU-6050 | ~4 mA |
| **Total** | **~250 mA peak** |

The XIAO's regulator supplies up to 700 mA, so this is within its limit.

---

## 3. Arduino IDE setup

1. Open **File > Preferences > Additional Boards Manager URLs** and add
   `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
2. In **Tools > Board > Boards Manager**, install **esp32 by Espressif Systems**.
3. Set **Tools > Board > esp32 > XIAO_ESP32S3**.
4. Set **Tools > PSRAM > OPI PSRAM**. This is needed to load bigger maps.
5. Set **Tools > USB CDC On Boot > Enabled**, so Serial Monitor works over USB.
6. In **Library Manager**, install:
   * **Adafruit SSD1306**; accept the prompt to install Adafruit GFX and BusIO too
   * **TinyGPSPlus** by Mikal Hart
7. If an upload fails, hold the **B** (BOOT) button, plug in USB, release the button, and upload again.

---

## 4. Bring-up order

1. Wire the **OLED and MPU-6050** first, then flash **HardwareTest**. The I2C line on the screen should show `3C 68`.
2. Add the **GPS**. "GPS bytes" should keep counting up. Put the antenna near a window or outdoors: the first fix can take one to several minutes.
3. Add the **SD module** and a FAT32 card. The screen should show `SD ... MB`.
4. Add the **motor driver and button**. Pressing the button should buzz the motor.
5. Build `map.bin` (next section), copy it to the card, and flash **FallWatch**.

---

## 5. Making the map (on your PC)

Find your home's latitude and longitude. On openstreetmap.org, right-click and choose "Show address"; on Google Maps, right-click and copy the coordinates. Then run:

```
python tools/make_map.py --home 12.971599 77.594566 --radius 3000
```

The script downloads the roads and footpaths within the radius from the Overpass API, converts them to the watch's format, and works out the shortest walking route home from every road point. Copy **map.bin** to the root of the SD card.

* **"HTTP 502 / 503 / 504" errors** mean the free Overpass server is busy. The script retries other servers on its own; if all fail, wait a few minutes or try `--radius 2000`.
* No internet on that PC, or Overpass keeps failing? Run the query on https://overpass-turbo.eu (Export > raw OSM data) or use openstreetmap.org **Export** for a small area, then run `--osm yourfile.osm`.
* A 3 km radius in a city is typically 1–3 MB. If the watch shows "out of memory", lower `--radius` or check that PSRAM is enabled.
* Map data © OpenStreetMap contributors (ODbL).

---

## 6. Using the watch

The watch has three screens. A short press moves to the next one.

| Screen | Shows | Button |
|---|---|---|
| **Home arrow** (default) | A big arrow toward home along the roads, distance left, "by road", "direct" or "go to road" | |
| **Map** | Roads, your trail, the highlighted route home, a house icon for home | hold 0.8 s to change zoom (2–32 m per pixel) |
| **Status** | Local time, satellites, IMU reading, map info | hold 3 s to set home to where you are |

* **Arrow direction:** while you are moving faster than 2 km/h, the GPS course is used and "up = ahead". When standing still the screen switches to "up = north". The MPU-6050 has no compass, so the watch can't know which way you face while stationary.
* **Fall alarm:** after a fall the watch vibrates and counts down 30 s, showing "FALL? Press button". Pressing cancels it. With no press, it switches to **HELP!**: it vibrates continuously and shows the GPS coordinates. Hold the button 3 s to clear.
* **Logs on the SD card:**
  * `falls.csv`: every detection, cancel and alarm, with position and sensor values
  * `track.csv`: your position every 10 s
* **Home without a map:** create `home.txt` containing `lat,lon`, or use the 3-second hold. The watch then shows a straight-line arrow. Road routing only works for the home that map.bin was built for.

---

## 7. How fall detection works and how to tune it

The detector samples at 100 Hz and checks for this sequence:

1. **Free-fall:** |a| drops below 0.55 g for at least 40 ms.
2. **Impact:** within 1 s, |a| spikes above 2.5 g. A spike above 3.5 g counts even without the free-fall.
3. **Settle:** the next 1 s is ignored.
4. **Lying still:** for 2.5 s, at least 70 % of samples must show no motion.
5. **Orientation change:** the wrist ends up at least 35° from its angle before the fall.

In a simulation of these patterns, a fall was confirmed, while slamming a hand on a table, walking and stumbling then getting up were all rejected.

To tune it with real movements:
1. Set `DEBUG_IMU true` in `config.h` and open **Tools > Serial Plotter**.
2. Simulate falls onto a mattress while wearing the prototype.
3. Adjust the thresholds in `config.h`. `falls.csv` also logs the peak g, the share of still samples and the angle of every candidate fall.

**Limitations of this prototype:**
* It is not a medical device.
* The alarm only alerts people nearby. Sending an SMS or phone notification needs Wi-Fi or BLE; the place to add it is marked `TODO` in `updateAlert()`.
* There is no free pin for a battery-voltage divider.

---

## License

Copyright (C) 2026 TECHBUDDY-1270

FallWatch is free software, licensed under the **GNU General Public License, version 2 or (at your option) any later version** (GPL-2.0-or-later). See [LICENSE](LICENSE).

* Third-party Arduino libraries it uses (Adafruit SSD1306 / GFX, TinyGPSPlus) keep their own licenses.
* Map data made with `make_map.py` comes from OpenStreetMap and is © OpenStreetMap contributors, available under the [ODbL](https://opendatacommons.org/licenses/odbl/). It is not covered by the GPL.
