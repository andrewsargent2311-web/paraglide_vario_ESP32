# Paraglide Vario / Flight Computer (ESP32-S3)

A DIY flight computer for paragliding and paramotoring that costs about **$60 USD** in parts. It has a sunlight-readable screen, a climb/sink beeper (vario), GPS, a barometer, airspace warnings, live ADS-B traffic with spoken voice alerts, weather stations, FANET radio and IGC flight logging. Note the RLCD screen does not work well with polarized glasses (found that out on my first paragliding flight, use ski goggles on the paramotor).

![The finished flight computer](Photos/20260919_101505.jpg)

**You do not need any electronics or programming experience.** This guide walks through every step. If you can follow a recipe and are willing to learn to solder a few small parts (or find a friend who can), you can build this.

> ⚠️ **Safety:** This is a hobby project, not a certified flight instrument. Never rely on it as your only source of airspace, altitude or traffic information. Test everything on the ground before you fly with it.

---

## Contents

1. [What it does](#1-what-it-does)
2. [What you need to buy](#2-what-you-need-to-buy)
3. [Tools you need](#3-tools-you-need)
4. [Step 1: Order the circuit board](#step-1-order-the-circuit-board)
5. [Step 2: 3D print the case](#step-2-3d-print-the-case)
6. [Step 3: Solder the circuit board](#step-3-solder-the-circuit-board)
7. [Step 4: Install VS Code and PlatformIO](#step-4-install-vs-code-and-platformio)
8. [Step 5: Add your WiFi details](#step-5-add-your-wifi-details)
9. [Step 6: Build and upload the code](#step-6-build-and-upload-the-code)
10. [Step 7: Prepare the SD card](#step-7-prepare-the-sd-card)
11. [Step 8: Assemble everything](#step-8-assemble-everything)
12. [Step 9: First power-on check](#step-9-first-power-on-check)
13. [How to use it](#how-to-use-it)
14. [Voice traffic alerts](#voice-traffic-alerts)
15. [Cloud base estimate](#cloud-base-estimate)
16. [Optional extras](#optional-extras)
17. [Troubleshooting](#troubleshooting)
18. [Using it outside New Zealand](#using-it-outside-new-zealand)
19. [Code layout](#code-layout)
20. [Credits](#credits)

---

## 1. What it does

- **Vario:** beeps faster and higher as you climb, lower tones when you sink
- **Main flight screen:** altitude, height above ground (AGL), ground speed, heading, QNH, battery
- **Airspace:** warns you about nearby controlled airspace from an OpenAIP file
- **Cloud base estimate:** a rough guess of how high the cloud base is, worked out from the temperature, humidity and pressure sensors (see [Cloud base estimate](#cloud-base-estimate))
- **ADS-B page:** shows nearby aircraft on a radar-style display, with an icon for each aircraft type, smooth movement between updates and automatic zoom (see [The traffic page](#the-traffic-page))
- **Voice traffic alerts:** when an aircraft comes close, the speaker tells you where it is, e.g. *"Aircraft on your two o'clock, flying north west, at two thousand four hundred feet, one thousand two hundred feet above you, and is eight hundred meters away."* You can switch this to a siren, or turn it off (see [Voice traffic alerts](#voice-traffic-alerts))
- **Weather page:** wind from nearby weather stations (Zephyr) or from FANET
- **FANET:** sends and receives FANET radio messages, with preset messages you can broadcast
- **IGC flight logging** to the SD card, downloadable over WiFi
- **Optional:** connects by Bluetooth to a separate engine meter (RPM, cylinder temperature, optional exhaust temperature and engine hours) for paramotor use
- **Optional:** connects by Bluetooth to an external GPS (Stodeus UltraBip), at the same time as the engine meter

**One button** controls everything (see [How to use it](#how-to-use-it)).

## 2. What you need to buy

| Part | Approx. cost | Notes |
|---|---|---|
| [Waveshare ESP32-S3-RLCD-4.2](https://www.waveshare.com/esp32-s3-rlcd-4.2.htm) | $35 USD (includes shipping, buy on Aliexpress) | The "brain", screen, speaker driver, SD slot and battery holder all in one |
| [Adafruit BMP580](https://www.adafruit.com/product/6411) | $10 USD | Barometer, measures altitude change for the vario |
| [Waveshare LC76G GNSS module](https://www.waveshare.com/lc76g-gnss-module.htm) | $15 | GPS |
| Custom circuit board (PCB) from PCBWay | $10 | See [Step 1](#step-1-order-the-circuit-board) |
| 3D printer filament (PLA) | $5 | Orange in the photos, any colour works |
| microSD card, 8–16 GB | a few $ | Doesn't need to be bigger |
| **HT-RA62 LoRa radio module** | $7 USD (includes shipping) | [HT-RA62] (https://heltec.org/project/ht-ra62/) Soldered directly onto the PCB, used for FANET. *Not included in the original $60 estimate.* |
| **18650 lithium battery** | comes with waveshare board for extra $3| Fits in the holder on the Waveshare board. Use a good-quality protected cell. |
| **USB-C data cable** | | Must carry data, not just charge |

**Small parts for the PCB** (all size 0805 surface-mount):

| Qty | Part |
|---|---|
| 2 | 100 nF capacitor |
| 2 | 10 µF capacitor |
| 1 | 10 kΩ resistor |

You will also need some pin headers and/or sockets to connect the Waveshare board, BMP580 and GPS module to the PCB. The exact layout is shown in the [KiCad project](PCB%20files/ESP32%20vario_PCB_layout/).

**Total: roughly $80 USD**

> **Tip:** Buy everything from the same order window if you can. PCBs from PCBWay usually arrive in a couple of weeks, so order that first.

## 3. Tools you need

- **Soldering iron** with a fine tip, solder and flux (for the tiny 0805 parts and the LoRa module). A hot-air station makes this easier but is not required.
- **Tweezers** (for the small parts)
- **A 3D printer**, or use a print service / friend with one
- **A computer** (Windows, Mac or Linux) with a USB port and an internet connection (the first build downloads a few hundred MB of tools)
- **A microSD card reader**
- Small screwdrivers, and wire cutters

**Never soldered before?** The only genuinely fiddly parts are the 0805 capacitors/resistor and the HT-RA62 module. Watch a couple of "how to solder SMD 0805" videos and practise on a spare board first, or ask a local maker space or electronics-savvy friend to do just those parts.

**Time:** allow a weekend. The 3D printing (about 9.5 hours total) runs by itself.

---

## Step 1: Order the circuit board

The circuit board (PCB) connects all the modules together so you don't have to wire anything by hand.

1. Go to [pcbway.com](https://www.pcbway.com) and choose **Instant Quote**.
2. Upload the file [`PCB files/Gerber Files V2/ESP32 vario-B_PCB_.zip`](PCB%20files/Gerber%20Files%20V2/). It contains all the Gerber and drill files in one zip.
3. Leave the options at their defaults unless you have a preference (it is a simple two-layer board), and place the order.

The original design files (KiCad) are in [`PCB files/ESP32 vario_PCB_layout/`](PCB%20files/ESP32%20vario_PCB_layout/) if you want to modify the board.

## Step 2: 3D print the case

All files are in [`3D print Files/`](3D%20print%20Files/).

| Part | STL file | Print time (0.15 mm PLA, Prusa MK3S) |
|---|---|---|
| Main case | `Flight computer main case.stl` | 5 h 49 m |
| Back plate | `Flight computer back plate.stl` | 2 h 11 m |
| Base plate | `Flight computer base plate.stl` | 1 h 14 m |
| Button | `button.stl` | 8 m |
| Button (short) | `button_Short.stl` | 6 m |
| Button (long) | `button_Long.stl` | 9 m |

- If you have a **Prusa MK3S**, you can print the ready-made G-code in the `Prusa slicer G code` folder.
- For **any other printer**, open the `.stl` files in your printer's slicing software (Cura, PrusaSlicer, Bambu Studio, etc.) and use normal PLA settings at 0.15 mm layer height.
- Print all three buttons; you'll pick whichever length feels best when you assemble it.

## Step 3: Solder the circuit board

![The PCB with the LoRa module fitted](Photos/20260916_134729.jpg)

Work from the smallest parts to the biggest, and take your time. Solder joints should be shiny and cone-shaped, not blobs.

1. **Small surface-mount parts first:** the two 100 nF capacitors, two 10 µF capacitors and the 10 kΩ resistor. The reference labels (C1, C2, C3, C-GPS1, R1) are printed on the board. Use the [parts list](PCB%20files/ESP32%20vario_PCB_layout/ESP32%20vario.csv) to match them.
2. **HT-RA62 LoRa module (U1):** solder this onto its pads on the board. Check the orientation using the silkscreen and the photo above. Double-check no pins are bridged with solder.
3. **Headers:** solder the pin headers/sockets for the Waveshare board (U2), BMP580 (U3) and GPS (U4).
4. **Plug in the modules.** Make sure each one goes the right way round. Use the photos in [`Photos/`](Photos/) as a reference.

**Before going on, check:** with a magnifier, look at every solder joint for bridges (solder connecting two neighbouring pins) and for pins that missed the solder.

## Step 4: Install VS Code and PlatformIO

This project is built with **[PlatformIO](https://platformio.org/)** inside **Visual Studio Code** (VS Code). PlatformIO downloads the ESP32 tools and every library the project needs automatically, so there is nothing to install by hand except VS Code and one extension. All of the board settings (PSRAM, USB serial, etc.) are already saved in the project's `platformio.ini` file, so you don't need to set anything.

### 4.1 Install VS Code
Download **Visual Studio Code** from [code.visualstudio.com](https://code.visualstudio.com/) and install it.

### 4.2 Install the PlatformIO extension
1. Open VS Code and click the **Extensions** icon in the left sidebar (it looks like four squares), or press `Ctrl+Shift+X` (`Cmd+Shift+X` on Mac).
2. Search for **PlatformIO IDE** and click **Install**.
3. Wait for it to finish (it can take a few minutes the first time, and a progress message appears at the bottom right), then **restart VS Code** when it asks.
4. After the restart you should see a new **alien-head PlatformIO icon** in the left sidebar and a blue bar of icons along the bottom of the window.

### 4.3 Download this project
Either:

- On this GitHub page, click the green **Code** button → **Download ZIP**, then unzip it somewhere you can find it (for example your Documents folder), **or**
- If you use Git: `git clone` this repository.

### 4.4 Open the project
1. In VS Code choose **File → Open Folder…**
2. Select the **top-level project folder**, the one that contains `platformio.ini` (not the `paraglide_vario_ESP32` folder inside it).
3. If VS Code asks *"Do you trust the authors of the files in this folder?"*, click **Yes, I trust the authors**.
4. PlatformIO now sets itself up. In the bottom-right you'll see messages such as *"Configuring project"* and *"Installing platform / libraries"*. **Wait until they finish.** The first time this downloads the ESP32 platform and all the libraries listed below, so it can take 5–15 minutes depending on your internet.

**Libraries installed for you automatically** (listed in `platformio.ini`; you never have to do this yourself):

| Library | Author |
|---|---|
| Adafruit BMP5xx | Adafruit |
| Adafruit SHTC3 | Adafruit |
| Adafruit Unified Sensor | Adafruit |
| ArduinoJson | Benoit Blanchon |
| NimBLE-Arduino | h2zero |
| RadioLib | Jan Gromeš |
| TinyGPSPlus | Mikal Hart |
| U8g2 (screen) | olikraus |
| Soldered PCF85063A RTC Library (clock) | Soldered |

> **Linux users:** to upload you need permission to use the USB serial port. Add yourself to the `dialout` group (`sudo usermod -aG dialout $USER`), then log out and back in. If it still can't see the board, install the PlatformIO udev rules (see the [PlatformIO docs](https://docs.platformio.org/en/latest/core/installation/udev-rules.html)).

## Step 5: Add your WiFi details

The code expects a file called `secrets.h` containing your WiFi network names and passwords. It is deliberately not uploaded to GitHub (so passwords don't leak), so you have to create it.

1. In VS Code's **Explorer** (the file list on the left, top icon in the sidebar), open the **`paraglide_vario_ESP32`** folder.
2. Right-click **`secrets.example.h`** → **Copy**, then right-click in an empty part of the same folder → **Paste**.
3. Right-click the copy (it will be named something like `secrets.example copy.h`) → **Rename**, and call it exactly **`secrets.h`**.
4. Open `secrets.h` and put in your details, for example:

```cpp
static const WifiNetwork WIFI_NETWORKS[WIFI_NETWORK_COUNT] = {
  { "MyHomeWiFi",     "my-home-password" },
  { "MyPhoneHotspot", "hotspot-password" },
  { "",               "" },
};
```

5. Save the file (`Ctrl+S`).

- Use a **2.4 GHz** network. The ESP32 can't connect to 5 GHz WiFi.
- Leave unused slots as empty quotes `""`.
- A **phone hotspot** is handy at the launch site, since that's how the ADS-B traffic and weather pages get their data in the field.
- You can also add networks later **from your phone, without reflashing**. See [Adding a WiFi network from your phone](#adding-a-wifi-network-from-your-phone).

## Step 6: Build and upload the code

1. Plug the Waveshare board into your computer with the USB-C data cable.
2. Look at the blue bar along the bottom of VS Code. The important icons are:

| Icon (hover to see its name) | What it does |
|---|---|
| ✓ **PlatformIO: Build** | Compiles the code without uploading it |
| → **PlatformIO: Upload** | Compiles and uploads to the board |
| 🔌 **PlatformIO: Serial Monitor** | Shows the messages the board prints (see Step 9) |

   You can also click the **PlatformIO (alien head) icon** in the left sidebar → **Project Tasks → esp32-s3 → General → Upload**.

3. Click **Upload** (the right-pointing arrow). The first build takes several minutes because it compiles every library.
4. When the terminal at the bottom says **`[SUCCESS]`**, the code is on your device. The board restarts by itself.

**What's already configured for you in `platformio.ini`** (you don't need to change any of this, but it's here in case you wonder):

| Setting | Value | Why |
|---|---|---|
| Board | `esp32-s3-devkitc-1` (ESP32-S3) | Matches the Waveshare board's chip |
| Platform | pioarduino (Arduino core 3.x for ESP32) | Required by the project's libraries |
| PSRAM | OPI PSRAM (`qio_opi` + `BOARD_HAS_PSRAM`) | The voice-alert clips are loaded into PSRAM |
| USB serial | `ARDUINO_USB_CDC_ON_BOOT=1` | Lets the Serial Monitor work over the USB-C port |
| Monitor speed | 115200 | Matches the code |

**If the upload doesn't start:** hold the **BOOT** button on the board, tap **RESET**, then release BOOT, and click Upload again. PlatformIO finds the port automatically. If you have several USB serial devices plugged in and it picks the wrong one, you can add a line such as `upload_port = COM5` (Windows) or `upload_port = /dev/ttyACM0` (Linux/Mac) under `[env:esp32-s3]` in `platformio.ini`.

> **Ignore the `native` environment.** `platformio.ini` also contains an `[env:native]` section. That is only for running the code's unit tests on a PC (`pio test -e native`) and isn't used when building for the device. If PlatformIO asks which environment to use, choose **esp32-s3**.

## Step 7: Prepare the SD card

1. **Format** the microSD card as **FAT32**.
2. Copy the files you want from [`paraglide_vario_ESP32/Goes into SD card/`](paraglide_vario_ESP32/Goes%20into%20SD%20card/) onto the **root** of the card. The two files go straight onto the card, but the **`VOICE` folder must be copied as a folder**, with the clips inside it:

| File / folder | What it's for |
|---|---|
| `AIRSPACE.txt` | Airspace data, used for warnings |
| `Lower_North_Island.ADEM` | Terrain height map, used to work out your height above ground (AGL). It's about 99 MB. |
| `VOICE/` (folder) | The 60 short speech clips (`V000.PCM` to `V059.PCM`) used for [voice traffic alerts](#voice-traffic-alerts). Flat `/VOICE/V###.PCM` files are the **Default** voice; optional profiles go in subfolders such as `/VOICE/US_RYAN/V000.PCM`. |

3. Eject the card safely and put it into the microSD slot on the Waveshare board.

**Notes:**
- The vario still works without the SD card, but you won't get flight logs, maps, airspace or voice alerts.
- All 60 clips must be present in a profile folder or that profile is skipped. The existing flat `/VOICE/V###.PCM` layout is still supported as **Default**. Put additional voices in `/VOICE/<NAME>/` folders; profile names may use letters, numbers, `_` and `-`, up to 12 characters. The device can list up to 8 profiles. `manifest.txt` is just a list of what each clip says and is ignored by the device.
- Generate additional profiles with the [`voicebuild` tool](voicebuild/README.md). Copy each generated profile folder into `VOICE/` on the card.
- You can keep several `.ADEM` maps on the card and choose between them from the menu (**Map**).
- The included airspace and terrain files cover the lower North Island of New Zealand. See [Optional extras](#optional-extras) for other areas.
- An optional splash image can be shown at startup: a file called `ROY.BIN` in the card root, a full-screen 300 × 400 black-and-white image of exactly 15,200 bytes. If it's missing or a different size, a plain text splash screen is shown instead, so you can skip this.

## Step 8: Assemble everything

![Assembled unit](Photos/20260919_102321.jpg)

1. Fit the **18650 battery** into the holder on the Waveshare board (check the +/− direction printed on the holder).
2. Plug the **speaker** into its 2-pin socket.
3. Push the Waveshare board onto the PCB, making sure the pins are lined up.
4. Connect the GPS and BMP580 modules to the PCB, and attach the antenna to the LoRa module.
5. Fit the board sandwich into the 3D-printed **main case**, then close it with the **back plate** and **base plate**.
6. Push the printed **button** into place over the button on the board. Try the three button lengths and use whichever feels best.

The GPS "bump" on the case (marked "GPS") should face the sky when you hold the unit flat, so the GPS gets a clear view.

Look at the photos in the [`Photos/`](Photos/) folder if you're unsure how something fits.

## Step 9: First power-on check

Do this indoors first, then repeat outside.

1. Switch on / plug in the unit. The **splash screen** appears for about 3 seconds, then the main screen.
2. Move the unit up and down by about a metre. You should hear the **vario beep** and see the altitude change.
3. Take it **outside with a clear view of the sky**. The first GPS lock can take a few minutes. Once it locks, speed, heading and time appear.
4. Look at the **AIR SPACE** box on the main screen. After the first temperature/humidity reading (about 10 seconds) and once the GPS has calibrated the altitude, the **CLD BASE** line shows a number. Until then it shows `--`. See [Cloud base estimate](#cloud-base-estimate) to calibrate it.
5. To see what the device is doing while it boots, click the **Serial Monitor** (🔌 plug icon) in the blue bar at the bottom of VS Code while the unit is plugged into your computer. It runs at **115200** baud automatically. It prints messages showing whether the SD card, barometer, GPS and radio all started correctly. If voice clips loaded you will see `[Voice] Loaded 60 voice clips into PSRAM (profile: Default)` or the name of the selected profile. Click the bin/trash or press `Ctrl+C` in the terminal to close the monitor, and **close it before you upload again** (the upload can't use the port while the monitor has it open).

---

## How to use it

The unit has **one button**:

| Menu | Press | What happens |
|---|---|---|
| Closed | **Short press** | Switch to the next page (Glider → Wind → ADS-B) |
| Closed | **Double press** | Open the menu |
| Closed | **Hold ~4 seconds** | Mute / unmute the vario |
| Open | **Short press** | Move down to the next menu item |
| Open | **Hold ~2 seconds** | Select the highlighted item |
| Open | **Double press** | Go back one level (or close the menu from the top level) |

**Menu contents**

- **Main Page:** choose Paraglider or Paramotor as the first page
- **Config:** time zone, units (altitude / speed), main volume, vario beep (climb and sink volume), lift threshold (climb beeps start above this: 0.0–1.0 m/s in 0.1 steps, default 0.1), screen orientation, **EGT Display** (off by default, shows optional exhaust temperature above or beside CHT on the Paramotor page)
- **Connections:** WiFi on/off, network choice, **Add Network** and **Forget Network** (see below), Bluetooth (engine meter, external GPS, GPS source), FANET on/off
- **FANET Messaging:** messaging on/off, and the preset messages you can broadcast
- **Map:** choose which terrain map to use
- **ADS-B settings:** alert radius and vertical threshold, auto-jump to the ADS-B page, **Alarm Sound** (Off / Alarm / Voice), **Alert Volume**, range rings, airspace bars, **Voice** profile, **Ground Traffic** and **Labels** (see [The traffic page](#the-traffic-page))
- **Weather settings:** update interval, number of stations, data source
- **Flight recordings:** recording on/off, **Export files** (see below), auto-stop, **Flights** (see below)

**Flight logs:** the unit automatically starts recording an `.IGC` file when you start moving (above about 10 km/h for 10 seconds). To download logs, open **Flight recordings → Export files**. Once the unit is connected to WiFi it shows a web address (something like `http://192.168.x.x/`). Open that in a browser on a phone or computer on the same network and click the file to download. If the server can't start, the screen tells you why: **WiFi not connected**, or **No SD card** (insert one and restart the unit, as it only checks for a card when it starts up).

The same page also lets you:
- **Delete** old flight recordings (asks to confirm first).
- **Upload** a new `.ADEM` terrain map or a replacement `AIRSPACE.txt` straight to the SD card, so you don't need to take the card out. Large maps take several minutes over WiFi, so do it on the ground. Then pick the new map from **Menu → Map**. After replacing `AIRSPACE.txt`, restart the unit, as airspace only loads at start-up.
- **Delete** maps you no longer need (the map currently in use can't be deleted or replaced; choose a different one in the Map menu first).

A script can load the rest of a card over the same connection. `POST /upload?path=ROY.BIN` or `POST /upload?path=VOICE/US_LESSAC/V000.PCM` (a multipart form with a `file` field) adds the splash image and voice files, creating the voice folders if needed. `GET /list` returns every file's path and size for checking. Restart the unit afterwards so it loads them.

Deleting and uploading are switched off while a flight is being recorded. Tracks are recorded at **one point per second**.

**Flights:** **Flight recordings → Flights** lists your 12 most recent flights, newest first, with the date, take-off time, duration, maximum altitude and best climb. Take-off time is when recording started, so it may be earlier than your actual take-off if the unit was already moving, for example in a car on the way to launch. Summaries are saved to `FLIGHTS.CSV` on the SD card about once a minute during a flight, so turning the unit off loses at most the last minute of the summary, and the IGC file itself isn't affected. Flights recorded before this feature show only the date, time and duration.

---

## Adding a WiFi network from your phone

You can add a network (for example a friend's hotspot, or the WiFi at a new launch site) straight from the unit, with no computer needed.

1. Open **Menu → Connections → WiFi → + Add Network**. The unit scans for nearby networks, then starts its own temporary WiFi hotspot called **`Vario-Setup`**. The screen shows two steps side by side, each with a QR code, and a status line underneath that tells you which step to do next.
2. **Step 1 (left):** on your phone, scan the left QR code to join the hotspot, or join the **`Vario-Setup`** WiFi network by hand using the password **`GetHigh!`**.
3. **Step 2 (right):** scan the right QR code, or open a browser and go to **`192.168.4.1`**. Some phones open the setup page by themselves after step 1, in which case you can skip this.
4. Tap your network in the list (or choose **Other / hidden network** and type its name), enter the password and tap **Save & connect**.
5. The hotspot closes and the unit connects to the new network. The menu shows **Saved: *network name***. Your phone goes back to its normal WiFi.

Notes:
- The unit remembers up to **5** networks added this way, on top of the ones in `secrets.h`. They are kept through reboots **and** firmware updates. When all 5 are used, the oldest is replaced.
- Saving a network that is already stored updates its password, so this is also how you fix a wrong password.
- **Connections → WiFi → − Forget Network** removes a network added this way. Networks in `secrets.h` can only be changed by editing that file and uploading again.
- The `Vario-Setup` hotspot uses WPA2 with the password `GetHigh!`, and only runs while the Add Network screen is in use. It closes on **Cancel**, after a network is saved, or after 10 minutes of inactivity.
- If the setup page closes on your phone, open **`192.168.4.1`** in your browser again.
- If the setup page won't open, or your phone keeps dropping the `Vario-Setup` WiFi, turn mobile data off until you've finished. The hotspot has no internet, so some phones leave it or try to use mobile data instead. The unit's screen shows this reminder too.
- Normal WiFi (ADS-B, weather, Export Files) pauses while the hotspot is up.
- The unit can only use **2.4 GHz** networks. Set phone hotspots to 2.4 GHz.

## The traffic page

The ADS-B page shows aircraft around you, from adsb.fi over WiFi and from FANET radio.

- **Icons:** light aircraft, jet/airliner, helicopter, glider, paraglider and hang glider, each turned to show which way it's heading. If the type isn't known, it shows as a light aircraft. ADS-B can't tell a paraglider from a hang glider or ultralight, so those all show as a paraglider. FANET reports the exact type.
- **Movement:** between updates, each aircraft moves forward using its last speed and track. After 30 seconds with no update it changes to an **outline**, meaning its position is only an estimate. After 60 seconds it's removed.
- **Close traffic:** an airborne ADS-B aircraft within 5 km and 4,000 ft gets a flashing double ring and a black label with white text. Aircraft on the ground never flash. FANET traffic doesn't flash either, because pilots flying together are often this close. Voice and siren alerts have their own distances, in **ADSB Settings**.
- **Range and zoom:** the widest view is your **Range Rings** setting. The page zooms in to 30, 10 or 5 km to fit the nearest aircraft within 3,000 ft of your altitude. It zooms in straight away, and waits 10 seconds before zooming back out. Other aircraft are still drawn if they're in view, but don't affect the zoom. The ring labels always show the current range.
- **Ground traffic:** **ADSB Settings → Ground Traffic: Hide/Show** (default Hide). Hide removes ADS-B aircraft reported as on the ground, or below 200 ft and slower than 40 kt. Helicopters and FANET traffic are never hidden, and airborne traffic shows at any altitude. This doesn't change voice or siren alerts.
- **Labels:** **ADSB Settings → Labels: Relevant/All/Off** (default Relevant). Relevant labels aircraft within 7,000 ft of your altitude, All labels every aircraft, and Off shows icons only. Relevant and All both stop at **8 labels**: close traffic first, then the nearest, and the rest show as icons. Each label goes on whichever side of its icon is clear. In a tight group it may sit further out, with a thin line back to its aircraft.
- **Whole-screen view:** aircraft and airspace lines fill the area below the top bar, past the outer range ring and into the corners. The altitude, speed and climb boxes move clear of the banners.
- **Airspace lines:** **ADSB Settings → Airspace Lines** opens separate **Controlled**, **CFZ** and **MBZ** toggles (all On by default). Turning a group off hides only its dashed lines; the Airspace Info bar continues to list and cycle nearby airspaces regardless of toggles, and draws the one it describes solid and thick. All three groups off means no dashed lines. Lines need a GPS fix. With **Airspace Info** on, the bottom bar steps through up to 8 nearby airspaces, 8 seconds each. It shows the name, class, limits and either its distance and direction or where you are relative to it (**IN IT**, **BELOW IT**, **ABOVE IT**), with its place in the list at the right. Airspace you're in comes first. Airspace warnings are unchanged.
- **Compass and range:** the N, E, S and W letters and the ring distances are drawn on top of everything, so aircraft and labels can't cover them.

When there's nothing to plot, the page says why:

| Message | Meaning |
|---|---|
| **Waiting for GPS fix** | The unit hasn't had a GPS position yet |
| **Reconnecting to WiFi / No traffic data** | The unit isn't connected to WiFi, so it can't get ADS-B traffic |
| **No internet / No traffic data** | WiFi is connected, but the last download failed |
| **Reconnecting / No traffic data** | WiFi is connected, but there's been no good download for over 35 seconds |
| **WiFi off / No traffic data** | WiFi is turned off in the menu |
| **Checking for traffic** | Waiting for the first download to finish |
| **No traffic within N km** | A recent download worked and nothing is in range. N is your Range Rings setting |

"No traffic data" means the unit can't tell, so aircraft may still be there. The Weather page has its own GPS, WiFi and internet messages.

**If the connection drops:** ADS-B aircraft stay on the page for up to 2 minutes, as outlines still moving along their last track, and a message at the bottom right says **Reconnecting...**. Treat these positions as rough estimates: an aircraft may have turned. The unit keeps trying to reconnect by itself, every 20 seconds at first and then every minute. If it's still joined to the network but three traffic downloads in a row fail (about 45 seconds), it restarts the connection, and **Connections → WiFi** shows **no internet** rather than **connected**.

## Voice traffic alerts

When ADS-B shows an aircraft close to you, the unit can **speak** the warning (or sound a siren) as well as showing it on screen. For example:

> *"Aircraft on your two o'clock, flying north west, at two thousand four hundred feet, one thousand two hundred feet above you, and is eight hundred meters away."*

**Turning it on and setting it up** (all under **ADSB Settings** in the menu):

| Item | What it does |
|---|---|
| **Alarm Sound** | Select it (hold the button ~2 seconds) to cycle **Off → Alarm → Voice**; each select moves it to the next mode. *Alarm* is the two-tone siren (5 seconds). *Voice* speaks the sentence above. *Off* mutes both. |
| **Alert Volume** | How loud the alert is, 0–100% in 10% steps. It applies to whichever of Alarm or Voice is selected. Select **Test** at the bottom of the list to hear it (it plays the example sentence above). It deliberately does not play a preview each time you scroll, because the full sentence takes about 5 seconds. |
| **Voice** | Select to cycle through the available profiles, including **Default** for the original flat `/VOICE/V###.PCM` clips. Switching takes a couple of seconds; the menu shows **Loading...** while it changes. The successful choice is remembered across reboots. |
| **Alert Radius** | How close, sideways, an aircraft must be to trigger an alert: 3, 5, 8 or 10 km (default 5). |
| **Vertical Threshold** | How close, up or down, it must be: 1000, 1500, 2000 or 3000 ft (default 2000). |
| **Auto-Jump** | Whether a new aircraft also switches the screen to the ADS-B page. This only changes the screen. The audio alert happens either way. |

**What it tells you, in order:**

1. **Where it is** as a clock position relative to the direction you are travelling (12 o'clock is straight ahead, 3 is to your right, 9 to your left).
2. **Which way it is flying** as a compass direction (north, north east, and so on). If the aircraft isn't broadcasting a heading it says *"heading unknown"*.
3. **Its altitude**, rounded to the nearest 100 ft.
4. **How far above or below you** it is, rounded to the nearest 100 ft.
5. **How far away** it is: in metres (nearest 100) when it is under 2 km, or in whole kilometres from 2 km up.

**When it speaks:**
- **Straight away** when a new aircraft enters your alert radius and vertical band.
- **Again every 60 seconds** for as long as an aircraft is still inside that zone. Each alert restarts the 60-second wait.
- It always describes the **nearest** aircraft, which is not necessarily the one that triggered the alert.
- It plays over the vario tone while it is speaking, and the vario carries on afterwards.

**Good to know:**
- **It needs a GPS fix and for you to be moving.** The clock position is worked out from your direction of travel, so with no valid GPS course (for example standing still on the ground, or before the first fix) the voice alert stays silent rather than guess. The siren does not have this limit.
- **It needs the SD card with the `VOICE` folder** (see [Step 7](#step-7-prepare-the-sd-card)) and **PSRAM enabled**, which the project's `platformio.ini` already does for you (see [Step 6](#step-6-build-and-upload-the-code)). The selected profile is loaded into memory at start-up; nothing is read from the card while an alert is playing. Switching profiles reads the clips in the background and can take a couple of seconds.
- ADS-B data arrives over WiFi, so the alert only works when the unit is connected (for example to your phone hotspot). See the notes on ADS-B in [Step 5](#step-5-add-your-wifi-details).
- Like the rest of this project it is an aid, not a safety system. Keep looking around.

## Cloud base estimate

The **AIR SPACE** box on the Glider and Paramotor pages has a third line under the nearest-airspace distances:

```
VERT: 3200ft
HORI: 4.5km
BASE: 4200ft
```

**What it means:** a rough estimate of the height of the cloud base, shown as an altitude above sea level in your chosen units, so you can compare it directly with your altitude reading. It shows `--` until the altitude is calibrated, and `0` means you are at or inside cloud.

**How it works:** the temperature and humidity sensor on the Waveshare board gives the *dew point*. The gap between the air temperature and the dew point tells you how far the air has to rise before it cools enough to form cloud (roughly 125 m of height per 1°C of gap). The barometer's pressure reading is used to convert that into a height. It updates every 10 seconds and is smoothed so the number doesn't jump around.

**Good to know:**
- It is a **rough guide**, best for daytime cumulus-type conditions where the air is well mixed. It is not meaningful in stable or layered conditions, and it becomes less accurate the higher the base is.
- Don't rely on it as your only source of cloud information.
- The sensor is inside the case, so it lags behind the real air when conditions change quickly.

### Calibrate it (recommended)

The temperature sensor sits next to the processor and battery, so it reads **warmer than the outside air**. This makes the cloud base read **too high**, by about **125 m for every 1°C** of error. You can fix this with one number:

1. Switch the unit on and leave it for about **10 minutes** so it warms up to normal.
2. Compare the temperature on the unit with a trusted thermometer (or a nearby weather station) in the same conditions. Ideally do this outdoors, in the shade.
3. Work out the difference. For example, the unit says 24°C and the thermometer says 21°C, so the difference is **3.0**.
4. In VS Code, press `Ctrl+P` (`Cmd+P` on Mac), type **`AuxSensors.h`** and press Enter to open it. Then press `Ctrl+F` and search for `SHT_SELF_HEAT_OFFSET_C`.
5. Change the number after it (the default is `0.0f`), for example:

```cpp
#define SHT_SELF_HEAT_OFFSET_C 3.0f
```

6. Save the file (`Ctrl+S`) and click **Upload** again (see [Step 6](#step-6-build-and-upload-the-code)).

The dew point is not affected by the self-heating, so only this one number needs adjusting. If you can, compare the estimate against real cloud bases on a few flights and adjust the offset until it looks right.

The estimate needs no extra parts or libraries. It uses the sensors already on the board and is calculated in the `CloudBase.h` file in the code folder.

---

## Optional extras

### Get airspace for your own area
1. Go to [openaip.net](https://www.openaip.net/) and crop the airspace for your region.
2. Export it in **OpenAir `.txt`** format.
3. Rename it **`AIRSPACE.txt`** and put it in the root of the SD card, replacing the old one.
4. Very large files can cause problems. Crop to a sensible area around where you fly.

### Get more terrain maps
- Ready-made maps are in this shared folder: [Google Drive maps](https://drive.google.com/drive/folders/18hl1OCvvLns53WSxIf6_7ccbEHTFu314?usp=sharing). Download the `.ADEM` file you want and copy it to the SD card.
- To make your own from a New Zealand LINZ elevation download (GeoTIFF), use the Python script [`dem_to_agldem.py`](paraglide_vario_ESP32/dem_to_agldem.py). The script's comments explain how it works.

### Engine meter (paramotor)
The [`Engine_meter/`](Engine_meter/) folder contains a separate project (nRF52840-based) that measures RPM, cylinder head temperature (CHT), optional exhaust gas temperature (EGT), meter battery and engine running hours. It sends them to the flight computer over Bluetooth. It is not needed for paragliding.

The Paramotor page shows CHT and optional EGT; enable EGT in **Config → EGT Display**. Engine hours are shown beside the meter battery readout in the RPM box as `HRS x.x` and `BAT xx%`. The battery readout is not shown in the CHT/EGT box. Engine hours require meter firmware built with `SEND_PEMHRS` set to `1`; they are sent every 10 seconds and can take up to 10 seconds to appear after connecting.

### Bluetooth devices: engine meter and external GPS
The flight computer can be connected to two Bluetooth devices at once: an engine meter and an external GPS. Both are set up in **Connections → Bluetooth**:

| Item | What it does |
|------|--------------|
| **Pair Engine Meter** / **Pair GPS** | Scans for nearby devices. Hold to select one; it is connected and remembered in that slot, and reconnected automatically after a restart. |
| **Forget Engine** / **Forget GPS** | Disconnects and forgets the device in that slot. A `*` means it is connected now. |
| **GPS Source** | **Auto** (default) uses the external GPS while it has a fix and the built-in GPS otherwise; the brackets show which one is in use. **Internal** and **BLE** always use one source. |

The external GPS must send NMEA over Bluetooth Low Energy (Nordic UART Service), as the Stodeus UltraBip does. Classic-Bluetooth GPS receivers cannot be used: the ESP32-S3 has Bluetooth Low Energy only. The UltraBip sends a position once per second, only once it has a GPS fix. It turns its Bluetooth off if nothing connects within 5 minutes of switching it on, so switch the flight computer on first. It can probably only be connected to one device at a time, so disconnect it from phone apps such as XCTrack.

---

## Troubleshooting

| Problem | Try this |
|---|---|
| **The PlatformIO icon / blue bar doesn't appear** | Make sure the **PlatformIO IDE** extension is installed, then restart VS Code. Also make sure you opened the **top-level folder** that contains `platformio.ini` (File → Open Folder). |
| **"Installing platform/libraries" fails or hangs** | You need a working internet connection, and GitHub must be reachable (the ESP32 platform is downloaded from there). Check your connection or VPN/firewall, then run **PlatformIO → Project Tasks → esp32-s3 → General → Clean** and build again. |
| **Can't find a COM port / upload won't start** | Use a USB cable that carries data (many are charge-only). Hold BOOT, tap RESET, release BOOT, then upload again. Close the Serial Monitor before uploading. On Linux, check the `dialout` group note in [Step 4](#step-4-install-vs-code-and-platformio). |
| **Error: `secrets.h: No such file or directory`** | You skipped [Step 5](#step-5-add-your-wifi-details). Copy `secrets.example.h` to `secrets.h` inside the `paraglide_vario_ESP32` folder. |
| **Error about `PCF85063A.h`, `U8g2` or another missing file** | A library didn't install properly. Run **PlatformIO → Project Tasks → esp32-s3 → General → Clean**, then **Build** again. If it still fails, delete the hidden `.pio` folder in the project and build again so every library is downloaded fresh. |
| **Error mentioning `U8G2_ST7305_300X400…`** | The screen library didn't download correctly or is an old version. Delete the `.pio` folder and build again (this forces a fresh download of the latest U8g2). |
| **Screen stays blank or code crashes on boot** | Check that `platformio.ini` still contains `board_build.arduino.memory_type = qio_opi` and `-DBOARD_HAS_PSRAM`. Open the Serial Monitor to see the error message. |
| **No sound** | Check the speaker is plugged in and the vario isn't muted (hold the button ~4 s). Check volume in **Config → Volume**. Traffic alerts have their own level in **ADSB Settings → Alert Volume**. |
| **No GPS fix** | Go outside with a clear view of the sky and wait a few minutes. Check the GPS module's soldering and that the case doesn't block it. |
| **No voice alert (siren works, or nothing plays)** | Check **ADSB Settings → Alarm Sound** is set to **Voice** (not Alarm or Off) and the Alert Volume isn't 0%. Then check the Serial Monitor at boot for `[Voice] Loaded 60 voice clips into PSRAM`. |
| **Serial Monitor says `[Voice] /VOICE folder not found` or a profile is incomplete** | The `VOICE` folder must sit in the root of the SD card. The flat Default clips go directly inside it; each named profile needs all 60 clips (`V000.PCM` to `V059.PCM`) in its own subfolder. Incomplete profiles are skipped. |
| **Serial Monitor says `[Voice] PSRAM allocation failed`** | PSRAM isn't enabled in the build. Check the PSRAM lines in `platformio.ini` (see [Step 6](#step-6-build-and-upload-the-code)) and upload again. |
| **Serial Monitor shows nothing** | Make sure the unit is plugged in with a data cable, that you've clicked the plug icon, and that `-DARDUINO_USB_CDC_ON_BOOT=1` is still in `platformio.ini`. Try unplugging and replugging the USB cable. |
| **Voice alert works in the menu Test but never speaks in flight** | It stays silent until the GPS has a valid course, so you need a fix and to be moving. It also needs WiFi for the ADS-B data, and the aircraft must be inside your Alert Radius and Vertical Threshold. |
| **Altitude doesn't change / vario silent** | The BMP580 isn't being detected. Check its soldering and orientation. The Serial Monitor will report this on boot. |
| **SD card not detected** | Make sure it's FAT32, and files are in the root, not inside a folder. Try a different (smaller) card. |
| **WiFi won't connect** | 2.4 GHz only. Check the name and password in `secrets.h` match exactly (they're case-sensitive), then re-upload. |
| **CLD BASE shows `--`** | It needs a calibrated altitude (wait for a GPS fix) and a working barometer and temperature/humidity sensor. Give it about 10–20 seconds after start-up. |
| **CLD BASE reads much too high** | The temperature sensor is reading warm from the board's heat. Set `SHT_SELF_HEAT_OFFSET_C`; see [Cloud base estimate](#cloud-base-estimate). |
| **Menu doesn't open with a double press** | Press twice more quickly, or adjust `MENU_DOUBLE_PRESS_MS` in `menu.h`. |
| **No FANET / radio not working** | Check the HT-RA62 soldering and antenna. |

Still stuck? Open an **Issue** on this GitHub page, include what you were doing, what you expected and what happened, and copy in the messages from the Serial Monitor.

---

## Using it outside New Zealand

The code is set up for New Zealand, so a few things need changing elsewhere:

- **FANET radio frequency** is set to 868.2 MHz (NZ). Other regions differ (for example Australia uses the 915–928 MHz band). It's set where `fanetRadio.begin(` is called, which appears in both `FlightComputer.cpp` and `FanetHandlers.cpp`, so change both. In VS Code, press `Ctrl+Shift+F` and search for `fanetRadio.begin(` to find them. **Check your local rules before changing it.**
- **Weather stations** come from Zephyr (`api.zephyrapp.nz`), which only covers NZ. FANET weather still works anywhere.
- **Terrain maps** are built from NZ LINZ data. The conversion script would need different source data elsewhere.
- **Time zone** defaults to NZ (with daylight saving); you can set a fixed offset in **Config → Time**.
- **ADS-B** uses the worldwide adsb.fi service and airspace uses OpenAIP, so those work anywhere.
- **Voice alerts** are in English, in feet and metres/kilometres, and work anywhere. To change the words you would need to regenerate the 60 clips and `VoiceClips.h` together so they stay in step.

---

## Code layout

The firmware lives in `paraglide_vario_ESP32/` and is split into one `.h`/`.cpp` pair per subsystem. `FlightComputer.cpp` holds only the includes, `setup()` and `loop()`. You don't need any of this to build the project, but it helps if you want to change something. In VS Code, `Ctrl+P` lets you jump to any file by name, and `Ctrl+Shift+F` searches across all files.

| File | What it does |
|---|---|
| `FlightComputer.cpp` | The start-up (`setup()`) and main loop (`loop()`) |
| `Buzzer` | Speaker and audio chip: vario beeps, sink tone, siren, mute jingle, and the voice alert trigger (`triggerAdsbAlert()`) |
| `VoiceAlert`, `VoiceClips.h` | Voice alerts: loads the 60 clips from the SD card into PSRAM at start-up, builds the spoken sentence and plays it |
| `AdsbClient` | Fetches and parses ADS-B traffic and works out which aircraft are threats |
| `Vario`, `WindEstimator` | Barometer, altitude and climb rate; wind estimate |
| `AuxSensors`, `CloudBase.h` | Battery, temperature/humidity sensor (cloud base estimate) and the clock |
| `FanetHandlers`, `Fanet`, `FanetMessaging`, `Sx126xLink` | FANET radio |
| `WeatherClient` | Weather station data |
| `Gps`, `SdCard`, `Display`, `IgcRecorder` | GPS object, SD card, screen, flight logging |
| `BackgroundTask` | The second processor core: WiFi, Bluetooth, web file server, ADS-B and weather polling, terrain and airspace lookups |
| `wifi_manager`, `WifiSetup` | WiFi connection and saved networks; the `Vario-Setup` phone portal for adding networks from the device |
| `PageButton`, `menu`, `settings`, `DrawPages` | The single button, the menus, saved settings and drawing the pages |

## Credits

Designed and built by Andrew Sargent, including the PCB and case design. The code was written with help from Claude, GPT-5, Gemini and Copilot, plus code from other projects on GitHub. The voice alert clips were generated offline with the [Piper](https://github.com/rhasspy/piper) neural text-to-speech engine. Thanks to everyone whose open-source work this builds on.
