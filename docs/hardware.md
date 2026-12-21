[brody](../README.md) › Hardware

# Hardware

Nothing is bought yet. The purchases wait for the gates ([design](campaign/design.md#the-gates)) and for the user's go.

Every source below was read on 2026-12-20. A source has a kind: datasheet, maker's wiki, shop, forum, repository or review. A number that is the author's estimate says "estimate, not checked". Prices are in EUR as the shops show them; where a page says whether VAT is included, the line says so. Shipping is counted nowhere.

## The servo

The servo is the Feetech STS3215, 12 V variant (the Waveshare shop sells it as ST3215). The 12 V variants seen are called C018 and C047. The figures below are for the 12 V variant unless the row says otherwise. They come from the [Waveshare wiki](https://www.waveshare.com/wiki/ST3215_Servo) (maker's wiki), the [Seeed C047 sheet](https://download.kamami.pl/p1203183-17bcda86-6ebc-4dc5-b704-7e06e8de6af9.pdf) (datasheet copy) and the [Feetech STS3215 datasheet](https://core-electronics.com.au/attachments/uploads/sts3215-smart-servo-datasheet-translated.pdf) (datasheet, the 7.4 V model C001).

| Fact | Value | Source and notes |
|---|---|---|
| Voltage range | 6 to 12.6 V, or 4 to 14 V: **conflict** | 6 to 12.6 V in the Waveshare wiki; 4 to 14 V in the Seeed C047 sheet. Kept open ([R13](campaign/design.md#risks)). |
| Stall torque | 30 kg·cm at 12 V | Seeed C047 sheet, in the text of the document |
| Rated torque | 10 kg·cm | Seeed C047 sheet, in the text of the document |
| Stall current | 2.7 A | [Waveshare product page](https://www.waveshare.com/st3215-servo.htm) and wiki (shop and maker's wiki), read through a summary of the page. Not traced to a maker's datasheet of the 12 V variant. |
| No-load current | 200 mA | Waveshare product page and wiki, as above |
| Torque constant | 11 kg·cm for each ampere | Waveshare product page, as above; it agrees with 30 kg·cm at 2.7 A |
| Idle current | 30 mA | [DFRobot](https://www.dfrobot.com/product-2961.html) (shop). The datasheet's 6 mA is for the 7.4 V model. |
| No-load speed | 0.222 s per 60 degrees (45 RPM) | Waveshare product page and wiki, as above; the page of the HexArth robot gives the same figure |
| Weight | 55 g (Feetech datasheet, C001) or 69 to 70 g (Waveshare HexArth table and an ST3215 listing): **conflict** | The mass budget uses 70 g. |
| Size | 45.2 x 24.7 x 35 mm | Feetech datasheet; the Seeed sheet gives the size and the gear for the 12 V variant |
| Gear ratio | 1/345, backlash at most 0.5 degrees | same sheets. Other sub-models (C044, C046) have 1/191. |
| Encoder | 12 bit, magnetic, 4096 steps of 0.088 degrees, 360 degrees, no mechanical stop | Feetech datasheet and Waveshare wiki |
| What it reports | position, speed, load, voltage, temperature, current | Feetech datasheet and register map (below) |
| Bus | half-duplex asynchronous serial, 8N1, one signal wire plus ground and supply | Feetech datasheet |
| Baud and IDs | 38,400 bit/s to 1 Mbit/s, default 1 Mbit/s; IDs 0 to 253, default 1 | Feetech datasheet and Waveshare wiki |
| Sync write and read | instructions 0x83 and 0x82 exist | [constants of the maker's SDK](https://github.com/ftservo/FTServo_Python/blob/main/scservo_sdk/scservo_def.py) (repository); the [Waveshare manual](https://files.waveshare.com/upload/f/f4/ST3215_Servo_User_Manual.pdf) lists a `sync_read_write.py` example |
| Connector | 5264-3P, 2.54 mm pitch, 3 pins; cable of 15 cm (C001) | Feetech datasheet |
| Chaining | two ports on each servo, usable in series, up to 253 on a bus | Waveshare wiki |
| Overload protection | stall above 80 % of the locked-rotor torque for 2 s; percent and time can be set; cleared by a new position command | Feetech datasheet (C001) |
| Over-current protection | above 2 A for 2 s, can be set | Feetech datasheet (C001) |
| Over-voltage protection | outside 4 to 7.4 V for the C001; outside 5 to 16 V for the C044; the range can be set | Feetech datasheet and the [C044 sheet](https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf) (datasheet). Not found for the 12 V variant. |
| Over-temperature protection | torque off above 70 degrees C | Feetech datasheet (C001) |
| Operating temperature | -20 to 60 degrees C, or -10 to 60: minor **conflict** | Feetech datasheet; Seeed C047 sheet |
| Price | 27.78 EUR | [Openelab](https://openelab.io/sv/products/feetech-sts3215-c018-servo-12v) (shop, C018) |
| Other prices | 29.80 EUR on backorder; 39.14 EUR; the maker's own store USD 16.99 to 21.99 | [RobotShop EU](https://eu.robotshop.com/products/feetech-12v-30kgcm-magnetic-encoding-servo-sts3215), [Radiomag](https://www.radiomag.com.de/product/ser0070.html), [Waveshare store](https://www.waveshare.com/st3215-servo.htm) (shops). The Waveshare page does not show which price is the 12 V one. No AliExpress price was found. |

**Not found:** a document of the servo's second shaft (the datasheet title says "dual-axis", the mechanical details are not stated); whether the data line accepts 3.3 V logic (a [DFRobot listing](https://www.dfrobot.com/product-2961.html) gives high as 2 to 5 V; a [forum post](https://forum.arduino.cc/t/control-servo-st3215-with-esp32-wroom-32d/1393738) reports that a level shifter fixed lost answers with an ESP32, not verified); an official memory table from Feetech.

**The 7.4 V variant** (C001, 4 to 7.4 V, 19.5 kg·cm at 7.4 V) is not chosen. A fully charged 3S pack is at 12.6 V, too much for it, and it has less torque. It costs 31.35 EUR at [RobotShop EU](https://eu.robotshop.com/products/magnetic-encoding-servo-sts3215-74v-19kgcm) (shop, with tax).

### Registers

The SMS_STS addresses below come from the [source of the maker's Python library](https://raw.githubusercontent.com/ftservo/FTServo_Python/main/scservo_sdk/sms_sts.py) (repository, code). They do not come from an official document of the maker.

| Register | Address |
|---|---|
| ID | 5 |
| Baud rate | 6 |
| Angle limits | 9 to 12 |
| Mode | 33 |
| Torque enable | 40 |
| Acceleration | 41 |
| Goal position | 42 and 43 |
| Goal time | 44 and 45 |
| Goal speed | 46 and 47 |
| Lock | 55 |
| Present position | 56 and 57 |
| Present speed | 58 and 59 |
| Present load | 60 and 61 |
| Present voltage | 62 |
| Present temperature | 63 |
| Moving | 66 |
| Present current | 69 and 70 |

## The controller

An ESP32-S3-DevKitC-1 N16R8. The chip has three hardware UARTs ([Espressif docs](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/api-reference/peripherals/uart.html), maker's docs): two for the servo buses and one to spare. The price is 20.00 EUR at [Tinytronics](https://www.tinytronics.nl/en/development-boards/microcontroller-boards/with-wi-fi/espressif-esp32-s3-devkitc-1-n16r8-16mb-flash-8mb-psram) (shop), out of stock, 2 to 4 weeks. Clones cost 6.70 to 17.62 EUR on eBay.de and OnBuy (shops).

## The bus adapter

The Waveshare Bus Servo Adapter (A): one for each bus. The first is bought for the bench, where it connects the leg to the PC over USB; on the robot it becomes the adapter of the first bus. What the [wiki](https://www.waveshare.com/wiki/Bus_Servo_Adapter_(A)) (maker's wiki) and the [schematic](https://files.waveshare.com/wiki/Bus-Servo-Adapter-(A)/Bus%20Servo%20Adapter%20(A)-Sch.pdf) (datasheet) say:

- a CH343P USB-UART chip and an SN74LVC1G125 tri-state buffer;
- a jumper: position A sends the bus to the UART pins (wired RX to RX and TX to TX, per the wiki), position B to USB;
- input 9 to 12.6 V DC, which must match the servo voltage;
- the schematic marks "MAX:6A" near the power input; the wiki states no limit;
- the logic level is not stated; the schematic shows a 3V3 rail;
- price USD 4.99 at the [shop](https://www.waveshare.com/bus-servo-adapter-a.htm) (shop). No EUR price was found.

The legs are never powered through it ([D4](campaign/design.md#d4-faults-are-contained-by-fuses-and-by-two-buses)). **Open point:** how its buffer is powered when the servos take their power elsewhere must be read on the schematic before any wiring (task 5.3).

## The leg hub

The one hand-made board ([D5](campaign/design.md#d5-no-custom-board)). All the values here are design choices not yet tested (task 5.3).

- **Input:** the pack, or the bench supply, through a main fuse of 20 A and the main switch.
- **Servo power switch:** driven by the controller. It cuts all the servos at rest and on a stop.
- **Eight leg ports:** each with the servo's own 3-pin connector type and its own fuse of about 5 A.
- **One chain for each leg:** three servos (coxa, femur, tibia), using the two ports of each servo.
- **Two buses:** the data line of each port goes to bus A or bus B. The legs alternate, so that the four legs that stand together in the tetrapod gait share a bus.
- **5 V:** two converters, one for the head (on a USB cable) and one for the controller, so that neither works near the limit of its module. They are fed from before the servo switch, so the head and the controller stay on at rest.

The parts cost about 35 EUR (estimate, not checked).

## The head

Bought by the bro project, not by this one. The mass budget uses 300 g.

| Fact | SONOFF CAM-PT2 | Cinnado D1 2K |
|---|---|---|
| Weight | 193 g without accessories, or about 100 g: **conflict** | about 290 g |
| Size | 74 x 119 mm (diameter x height) | about 73 x 73 x 102 mm |
| Power input | 5 V 2 A over USB-C; a SONOFF guide says 5 V 1 A for indoor cameras: **conflict** | not found |
| Power drawn | not found | 3.5 W in one listing; not measured |
| Mounting | desk, or ceiling or wall bracket with anchors; no tripod thread documented | two brackets and screws in the box; thread not found |
| Price | 20.95 to 24.98 EUR | not stated in the fact sheet |
| Sources | [SONOFF wiki](https://help.sonoff.tech/docs/cam-pt2) (maker's wiki), [review](https://www.cnx-software.com/2025/08/31/sonoff-cam-pt2-indoor-security-camera-review-ewelink-onvif-nvr-home-assistant/), [shop](https://aio.lv/en/product--sonoff-cam-pt2--11581471) | [retail listing](https://www.desertcart.sg/products/573351968-security-camera-indoor-2k-360-wifi-cameras-for-home-security) (shop, seen through a search summary; no maker's sheet found) |

The measured power of either camera was not found. The listings of the Cinnado disagree on 320 or 360 degrees of pan, and one reviewer says it is not a true 2K.

## Power

- **Bench supply for development:** 12 V 10 A, 120 W, 5.5 x 2.1 mm plug, 482 g, 30.49 EUR without VAT (about 37 with VAT, estimate, not checked), at [Kiwi Electronics](https://www.kiwi-electronics.com/en/power-supply-12v-10a-120w-5-5x2-1mm-dc-plug-1129) (shop). The spec table on the same page says 5.5 x 2.5 mm: **conflict**.
- **Battery, phase 6:** the choice is [decision 1.6](campaign/tasks.md#phase-1-the-users-decisions) and is taken then.
  - 3S LiPo of 5,000 mAh weighs 337 to 440 g. It costs 51.90 EUR (SLS XTRON, [hoelleinshop](https://hoelleinshop.com/en/products/sls-lipo-akku-xtron-3s-5000mah-11-1v-20c-40c-160x45x23mm-350g)), 59.30 EUR (SLS Quantum) or 83.95 EUR (Traxxas) (shops).
  - 3S Li-ion of 5 to 7 Ah with a BMS of at least 15 A continuous, ready-made, with an EU price: **not found**. The closest is an RS PRO 3S2P 5,200 mAh at 69.96 to 79.26 EUR at galaxus (shop; discharge rating not verified). Other 3S2P packs of 6 Ah found are rated 3 A.
  - A 3S BMS board of 20 A costs 7.95 EUR at Fruugo (shop).
- **5 V converter:** an LM2596 module, 3 A at most (about 2 A without a heatsink, per Openelab), 2.90 to 3.00 EUR, 11 to 23 g. It ships set at about 20 V and must be set to 5 V before anything is connected. The head may ask for up to 2 A, which is this module's practical limit: this is why the head and the controller each have their own. [Openelab](https://openelab.io/a/s/products/adjustable-buck-module), [Tinytronics](https://www.tinytronics.nl/en/power/voltage-converters/buck-(step-down)-converters/dc-dc-ajustable-step-down-buck-converter-lm2596-3a) (shops).

## Sensors

Bought only at the third purchase.

- **Balance, BNO085** (Adafruit 4754, I2C): 25.7 to 26.7 EUR with VAT (DigiKey EU, shop); 29.00 EUR at Opencircuit. Its range and accuracy figures were not collected. Cheaper alternatives: BMI270 (SparkFun Micro 6DoF, 18.16 EUR with VAT, DigiKey.at); MPU-6050 GY-521 (3.40 to 6 EUR in EU shops); ICM-42688-P (only evaluation boards found, about 46 to 109 EUR; no breakout price).
- **Edges and walls, VL53L1X:** up to 4 m, 27 degrees typical field of view, I2C 400 kHz, 50 Hz at most ([ST datasheet](https://www.st.com/resource/en/datasheet/vl53l1x.pdf)). Breakouts cost 9.95 EUR (Olimex) to 19 EUR without VAT (Pimoroni 16.50, ST SATEL 16.71) (shops).
- **Forward, 8 x 8 zones** ([decision 1.18](campaign/tasks.md#phase-1-the-users-decisions): the forward sensor is one of these; the VL53L1X stays for the edge, looking down): the VL53L5CX (65 degrees diagonal, up to 400 cm; Pololu 17.17 EUR without VAT; the datasheet was not opened) and the VL53L8CX (65 degrees diagonal, 2 to 400 cm, [ST datasheet](https://www.st.com/resource/en/datasheet/vl53l8cx.pdf); Pololu 21.21 to 25.87 EUR without VAT, the pages disagree).

## Software for the servos

| Library | License | Use |
|---|---|---|
| [FTServo_Python](https://github.com/ftservo/FTServo_Python), the maker's Python SDK (repository) | MIT | The bench tools on the PC |
| `feetech-servo-sdk` on PyPI, a copy of the maker's code | Unlicense (PyPI classifier) | Not used |
| `rustypot` (Pollen Robotics), used by LeRobot on its main branch | Apache-2.0 | Not used |
| SCServo for Arduino and ESP32 ([workloads/scservo](https://github.com/workloads/scservo), a fork of Waveshare's) | GPL-3.0 | Not used. The official Feetech repository of this library with a license: not found. |

The firmware has its own driver, because the Arduino library is under the GPL-3.0 and linking it would decide the license of the whole firmware ([D11](campaign/design.md#d11-the-driver-of-the-servo-bus-is-ours)). The bench tools use the maker's Python library.

## Considered and not chosen

- **Waveshare General Driver for Robots** ([wiki](https://www.waveshare.com/wiki/General_Driver_for_Robots), maker's wiki): input 7 to 13 V, an ESP32-WROOM-32UE, a 6-axis inertial sensor with a compass, a voltage and current monitor, one servo bus port ("max 5 A long-term"), no UART header for another controller. 27.99, shown with a dollar sign: the currency is ambiguous. Not chosen: it is an ESP32 and not an S3, it has one servo port only, and 5 A on the servo output is too little. It stays the fallback if the hand-made hub proves a bad idea.
- **Waveshare Servo Driver with ESP32** ([wiki](https://www.waveshare.com/wiki/Servo_Driver_with_ESP32)): an ESP32-WROOM-32, input 6 to 12 V, one bus port, USD 15.99, no EUR price found. Its buffer IC was not found.
- **Feetech FE-URT-1** (a USB converter with one TTL and one RS485 port, 6 A on the power port; [manual](https://evelta.com/content/datasheets/FE-URT-1-Manual.pdf), datasheet, seen only through a search summary): no EUR price found, buffer IC not found.
- **Comparable walkers, as reference points:**
  - Waveshare HexArth: 18 servos of the same class, 2.1 kg, six 18650 cells (3S2P), runtime not given, USD 439.99 ([shop](https://www.waveshare.com/hexarth.htm), [wiki](https://docs.waveshare.com/HexArth)).
  - Hiwonder SpiderPi: 18 servos of 20 kg·cm at 11.1 V, about 2.3 to 2.4 kg, 11.1 V 2,500 mAh; runtime about 40 minutes ([MagPi review](https://magpi.raspberrypi.com/articles/hiwonder-spiderpi-robot-review)), 60 or 120 minutes in other listings: **conflict**.
  - Hiwonder JetHexa: 18 joints, about 2.5 kg, 11.1 V 3,500 mAh, declares 60 minutes ([RobotShop](https://www.robotshop.com/products/hiwonder-hiwonder-jethexa-ros-hexapod-robot-kit-w-jetson-nano-monocular-hd-camera-standard-kit), shop).
  - Leg lengths and overheating reports: not found for any of them.
  - A forum report on an arm, not a walker: stalls above about 15 % of the maximum torque stripped gears and burned three of these servos ([forum](https://groups.google.com/g/hbrobotics/c/wMPp7it97i4)).

## Mass budget

Every number is an estimate made from the makers' figures; none is measured. The budget is **3.5 kg** (goal G12).

| Part | Mass | Where the number comes from |
|---|---|---|
| 24 servos | 1,680 g | 70 g each: the heavier of the two published figures (55 g and 69 to 70 g) |
| Head | 300 g | the heavier of the two cameras, about 290 g in the shop listings |
| Battery | 400 g | 3S packs of 5 Ah weigh from 337 to 440 g |
| Printed parts | 700 g | a guess: eight legs of about 65 g and a body of about 180 g; the CAD replaces it (task 3.4) |
| Controller, leg hub, converter, sensors, wiring | 280 g | a guess |
| Screws and inserts | 100 g | a guess |
| **Total** | **3,460 g** | |

With servos of 55 g and the lighter camera the same robot is about 3.0 kg. The first thing weighed at the delivery is a servo (task 4.5).

## Budget

The ceiling set by the user is 1,125 EUR. The three purchases below come to about 1,116 EUR. Not in them yet: the pressure sensors, the bulbs and the hoses of the feet ([decision 1.16](campaign/tasks.md#phase-1-the-users-decisions)), which have no prices with a source on this page.

- Shipping is not counted anywhere.
- 175 EUR of the total are estimates, not checked, and the battery is a pick inside a range of prices.
- The 26 servos are 722.28 EUR, two thirds of the total.
- The head is not counted: bro buys it.

**Ways down:**

- No spare servos: minus 55.56 EUR.
- The maker's own store lists the servo at USD 16.99 to 21.99, before shipping and import VAT.
- Six legs instead of eight: six servos less, minus 166.68 EUR ([decision 1.1](campaign/tasks.md#phase-1-the-users-decisions)).

The chat estimated 1,125 EUR with the servos at about 20 EUR each and a custom board of about 300 EUR.

## The three purchases

**Purchase 1: one leg on the bench, after gate A, about 160 EUR.**

| Item | EUR |
|---|---|
| 3 servos at 27.78 | 83.34 |
| 1 bus adapter (USD 4.99 at the maker's store, no EUR price found) | 10 (budget) |
| 12 V 10 A supply (30.49 without VAT) | about 37 |
| 1 kg of PETG | 20 (estimate, not checked) |
| Screws and cables | 10 (estimate, not checked) |

**Purchase 2: the body, after gate B, about 780 EUR.**

| Item | EUR |
|---|---|
| 23 servos (21 plus 2 spares) at 27.78 | 638.94 |
| Second bus adapter | 10 (budget) |
| ESP32-S3 board | 20 |
| Two 5 V converter modules | 6 |
| Leg hub parts | 35 (estimate, not checked) |
| 2 kg of PETG | 40 (estimate, not checked) |
| Screws, threaded inserts, rubber feet | 30 (estimate, not checked) |

**Purchase 3: battery and sensors, after gate C, about 170 EUR.**

| Item | EUR |
|---|---|
| Battery | 75 (inside the range of prices above) |
| Charger | 25 (estimate, not checked) |
| Battery monitor | 5 (estimate, not checked) |
| BNO085 | 26 |
| One VL53L1X (down) and one sensor with 8 x 8 zones (forward) | 35 (the two prices above, with VAT, rounded; the choice between the two models with 8 x 8 zones is made at purchase 3) |
| Wiring | 10 (estimate, not checked) |

See also: [The design](campaign/design.md) · [The plan](campaign/tasks.md) · [The idea](campaign/proposal.md)
