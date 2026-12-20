# Flight hardware: revised list and purchase plan

[Project plan](../docs/PLAN.md) · [Obstacle avoidance design](../docs/OBSTACLE_AVOIDANCE.md)

**Written** 16 December 2026

This list follows the sensor decision of 4 December (a forward and a down-looking stereo
depth camera, and a photo camera on a tilt gimbal). It replaces a first proposal of
CAD 4,052 in two batches, after an independent review of that proposal on 15 December;
sections 8 to 10 keep the review's evidence. Prices and stock were read from the
sellers' pages on 16 December 2026 and will change. "Not checked" means the page could
not be read that day, so the figure is an estimate. Amounts in Canadian dollars use
CAD 1.38 per USD 1, before tax, shipping and duty.

## 1. What changed, and why

| Item | First proposal | Now | Reason |
| --- | --- | --- | --- |
| Depth cameras | One ZED Mini | Two candidates now (ZED 2i and Gemini 335L); the flying pair chosen by 15 March | The mission maps with a forward and a down-looking camera. The ZED Mini works from 0 °C, and gutters are inspected in late autumn and early spring |
| Photo camera | Fixed, tilted down; gimbal deferred | Gimbal camera, in order 3 | Debris below the lip shows only from 62° to 89° above; without a gimbal the mission falls back to a side view |
| Onboard computer | Holybro Jetson baseboard and a bare Orin Nano module, in batch 2 | Jetson Orin Nano Super Developer Kit now; the baseboard decided by 15 March | The kit records the camera data, runs the cameras' own drivers, and measures whether 8 GB is enough. A single module costs about CAD 800, not CAD 550 |
| Separate 12 A regulator | Yes | Removed | The Holybro baseboard regulates its own supply; the developer kit takes 9 to 19 V |
| Radio | TX16S MKII ELRS and RP3 | TX16S MK3 ELRS and RP3 V2, the receiver set to S.BUS output | The MK3 is what Canadian shops stock. PX4 v1.17's build for the Pixhawk 6X has no CRSF driver (section 5) |
| Flight batteries | Three | Two first | The loaded flight time is not measured yet and may call for another pack |
| Charger | ISDT 608AC (50 W) | ISDT K1 (two channels, 100 W on mains) | Two packs charge at once; the 608AC was not found in Canadian shops |
| Order of purchase | Aircraft, then computer and camera | Cameras and computer first, the aircraft in parallel | Real depth data is needed first; the aircraft is short of stock and the manual flights do not wait for the cameras |

Still deferred, until a measurement asks for them: RTK positioning, an optical flow
sensor or rangefinder, the Orin NX 16GB.

## 2. Order 1, now: real depth data

For carrying the cameras by hand around a house ([PLAN.md](../docs/PLAN.md), M6), and
for timing the perception code on the computer that will fly.

| # | Item | Seller | Price | Stock on 16 Dec | CAD |
| ---: | --- | --- | ---: | --- | ---: |
| 1 | Stereolabs ZED 2i, 2.1 mm lens, with polarizer | [Stereolabs, Canadian store](https://www.stereolabs.com/en-ca/store/products/zed-2i) | CAD 724 + 73 | In stock, dispatched in 2 to 3 business days | 797.00 |
| 2 | ZED USB-C cable, 1.5 m, locking | Same order (the camera comes without a cable) | CAD 29 | — | 29.00 |
| 3 | Orbbec Gemini 335L | [RobotShop Canada](https://ca.robotshop.com/products/orbbec-gemini-335l-camera) | CAD 590 | In stock | 590.00 |
| 4 | NVIDIA Jetson Orin Nano Super Developer Kit (945-13766-0000-000) | Amazon.ca, or [SparkFun](https://www.sparkfun.com/nvidia-jetson-orin-nano-developer-kit.html) | USD 399 list | Not confirmed in Canada (see notes) | 550.62 |
| 5 | NVMe SSD, 500 GB, M.2 2280 | Any | — | Not checked | 80.00 |
| 6 | USB stick, 16 GB or more | Any | — | — | 15.00 |
| 7 | USB-C power bank, 65 W, and a 15 V USB-C to barrel-plug cable | Amazon.ca | — | Not checked | 60.00 |
| 8 | Laser distance meter, tripod, a flat board as a target | Any | — | — | 90.00 |
| | **Order 1** | | | | **2,211.62** |

Notes:

- **ZED 2i.** The 2.1 mm lens sees 110° by 70° from 0.3 m; the 4 mm lens sees 68° by 38°
  from 1.5 m, too narrow for the map. Stereolabs recommends the polarizer for daylight
  outdoors, and what is hard here is reflective: metal gutters, glass, wet shingles,
  snow. It cannot be added later. RobotShop Canada sells the same camera at CAD 999;
  buy from Stereolabs.
- **Gemini 335L.** [Orbbec's store](https://store.orbbec.com/products/gemini-335l) has
  it at USD 359 (about CAD 495), in stock; shipping and import charges were not shown.
  Buy there if the total at checkout is clearly under CAD 590. The 336L (USD 379) passes
  infrared only, which helps against indoor glare, not outdoors.
- **Jetson kit.** NVIDIA's list price is USD 399 (it was USD 249 until 2026). Seen on
  16 December: SparkFun USD 399, in stock; Seeed USD 449, one per customer; Amazon.ca
  about CAD 545 in November, page not readable now; Canada Computers CAD 899.99, sold
  out online; DigiKey Canada none. Take the first of Amazon.ca or SparkFun that shows
  stock at or near the list price.
- **Software fits.** JetPack 7.2 runs on Orin with Ubuntu 24.04, the development
  machine's version. ZED SDK 5.6 supports JetPack 7.2 on Orin, and both cameras' ROS 2
  drivers support Jazzy. JetPack 7 is flashed from a USB stick, not an SD card.
- **Power in the hand.** The kit takes 9 to 19 V. A 20 V cable is over its limit: the
  cable must ask the power bank for 15 V. Check the plug size against the kit's own
  adapter before buying.

## 3. Order 2, now: the aircraft and the radio

For manual flight in the simulator this winter, the first flights in April and the
flight review. Nothing of order 1 rides on it yet.

| # | Item | Seller | Price | Stock on 16 Dec | CAD |
| ---: | --- | --- | ---: | --- | ---: |
| 9 | Holybro PX4 Development Kit X500 v2 (Pixhawk 6X, M10 GPS, 915 MHz), SKU 30200 | [Holybro](https://holybro.com/products/px4-development-kit-x500-v2) | USD 769 | **Sold out**, all four variants | 1,061.22 |
| 10 | Spare 1045 propellers, two pairs a pack, 2 packs | [Holybro](https://holybro.com/products/spare-parts-x500-v2-kit) | USD 11.59 | In stock | 31.99 |
| 11 | RadioMaster TX16S MK3, ELRS, mode 2 | [Drone Dynamics](https://dronedynamics.ca) or [Epic FPV](https://epicfpv.ca), CAD 283.89; [Rotor Village](https://rotorvillage.ca), CAD 283.99 | CAD 283.89 | In stock | 283.89 |
| 12 | RadioMaster RP3 V2 ELRS receiver | [Rotor Village](https://rotorvillage.ca) | CAD 33.99 | Listed | 33.99 |
| 13 | RadioMaster 2S 5000 mAh battery for the transmitter | Drone Dynamics or Epic FPV | CAD 28.89 | In stock | 28.89 |
| 14 | ISDT K1 charger, two channels | Drone Dynamics or Epic FPV | CAD 136.99 | In stock | 136.99 |
| 15 | ISDT BG-8S battery checker | Drone Dynamics or Epic FPV | CAD 57.99 | In stock | 57.99 |
| 16 | 4S 5000 mAh LiPo, XT60, 2 packs | Amazon.ca | CAD 70.88 (original list) | Not checked | 141.76 |
| 17 | LiPo bag, wind meter, landing pad and cones | Amazon.ca | — | Not checked | 90.00 |
| 18 | Kitchen scale, and weights for ballast | Any | — | — | 20.00 |
| | **Order 2**, the kit at Holybro's price | | | | **1,886.72** |
| | **Order 2**, the kit from a reseller at USD 1,149.99 | | | | **2,412.49** |

**The kit is the one item that cannot be bought at its price today.** On 16 December:

- Holybro: the kit sold out in every variant; so are the Pixhawk 6X alone, the
  almost-ready-to-fly kit, its speed controllers and its power board, so the kit cannot
  be put together from parts either.
- [Pyrodrone](https://pyrodrone.com/products/holybro-x500-v2-pixhawk-development-kit-with-the-pixhawk-6x-standard-m10-gps-915mhz-telemetry-radio)
  and [NewBeeDrone](https://newbeedrone.com) (both in the United States): the same kit
  in stock at USD 1,149.99, which is USD 381 (about CAD 526) more. NewBeeDrone's listing
  at USD 815.99 is sold out.
- Canadian shops: none has the Pixhawk 6X kit; the Pixhawk 6C kit is sold out too.

What to do: ask Holybro today when SKU 30200 ships again, and ask for the stock
notice. If by 23 December there is no date, or the date is after mid-January, buy the
kit from Pyrodrone or NewBeeDrone. The price difference is under a tenth of the whole
budget; a kit that arrives after February moves the first flights and the flight review.
Do not take the Pixhawk 6C kit instead: the Jetson baseboard takes the 6X module only.

Buy items 11 to 15 now: the transmitter is needed this winter as the simulator's
controller. Buy the batteries (item 16) when the kit is ordered.

## 4. Order 3, after 15 March: what makes it fly the mission

Decided from the data of order 1 and from the loaded flight time. Prices are today's,
for the budget only.

| # | Item | Depends on | Price today | CAD |
| ---: | --- | --- | ---: | ---: |
| 19 | Second depth camera, the same model as the one chosen | The camera comparison | CAD 590 or 826 | 590.00–826.00 |
| 20 | Gimbal camera with attitude feedback over MAVLink; the SIYI A8 mini (95 g) is the first candidate | Section 5 | USD 259.44 | 358.03 |
| 21 | Holybro Pixhawk Jetson Baseboard, board only | Whether the kit's module fits it | USD 395.99, in stock | 546.47 |
| 22 | Jetson Orin Nano 8GB module, one unit | Only if the developer kit's module cannot be used | About CAD 802 | 0–802.08 |
| 23 | Holybro depth camera mount, 2 | The cameras chosen | USD 10.59, in stock | 29.23 |
| 24 | Third flight battery, or a lighter pack | The measured flight time | — | 0–90.00 |
| 25 | Short USB 3 cables, standoffs, antennas, damping | — | — | 60.00 |
| 26 | A calibration target; a memory card for the flight controller's logs if the kit has none | — | — | In item 25 |
| | **Order 3** | | | **1,583.73–2,711.81** |

## 5. Checks that decide order 3

1. **Flight time with the load.** The simulated missions stay in the air from 8 minutes
   (the plain house) to 15 or 16 (the house with a tree at its corner). Holybro gives
   about 18 minutes of hover on 5000 mAh with nothing added. With 650 to 800 g of
   computer, cameras, gimbal and mounts the estimate is about 10 minutes to an empty
   pack; this is arithmetic from weights, not a measurement. Once the aircraft flies,
   hover it with ballast of that weight and time it. If it falls short: fewer seconds
   hovering for an answer, a mission in two flights, or a lighter pack (4S 5000 mAh
   lithium-ion packs of about 310 g are sold in Canada from CAD 64, against about 480 g
   for a LiPo; their voltage under load in the cold has to be tried).
2. **The receiver on stock firmware.** PX4 v1.17's `boards/px4/fmu-v6x/default.px4board`
   does not build `crsf_rc`, and PX4's own page says CRSF needs custom firmware and a
   spare serial port. So set the RP3 to S.BUS output and wire it to `RC IN`: stock
   firmware, no serial port used. Prove on the bench that takeover works and that a lost
   link triggers the failsafe. Custom firmware with CRSF stays as the second way.
3. **Serial ports.** Telemetry radio, onboard computer, gimbal and receiver each want
   one. Draw the port list for the baseboard before buying the gimbal.
4. **The kit's module on Holybro's baseboard.** Ask Holybro. If it fits, item 22 is not
   bought.
5. **The gimbal with PX4.** The A8 mini speaks the MAVLink gimbal protocol, but users
   report a parameter to set at every start and a photo trigger that fails on PX4 v1.17.
   The mission reads the gimbal's measured pitch at each photo; check that on the bench
   within the shop's return period.
6. **Two cameras at once on the Jetson.** Frames lost, memory, temperature and the gaps
   in PX4's messages with both streams, the map and the planner running.
7. **Where it may fly.** Within 30 m of people who are not part of the flight is an
   advanced operation in Canada: the pilot needs the advanced certificate and the
   aircraft a safety declaration. A builder may declare their own aircraft but must be
   able to show what the declaration states. Settle with Transport Canada what applies
   at the house before order 3; open-field flights under the basic rules do not wait
   for it. Check too that the transmitter and the 915 MHz telemetry radio carry Canadian
   (ISED) certification numbers; an FCC label alone does not show it.
8. **A pixel with no depth is not free space.** In Gazebo a ray with no return means
   nothing within range, and the map marks its first 10 m free (`no_return_free` in
   `voxels.py`). A stereo camera also returns nothing on a blank wall, a reflective
   gutter, backlight, snow, a thin branch or anything nearer than its minimum distance.
   The review put single rays of depth 0, NaN and infinity through the map: each marked
   the cell 5 m ahead free, and unknown with `no_return_free` at 0. Before real data is
   replayed, missing returns stay unknown, and the driver's values for invalid, too close
   and out of range are told apart where it gives them. The ZED's neural depth modes fill
   holes: record its confidence with the depth. Measure both false free space and
   whether enough free space is left to fly.

## 6. Budget

| | CAD |
| --- | ---: |
| Order 1, cameras and computer | 2,211.62 |
| Order 2, aircraft and radio | 1,886.72–2,412.49 |
| Order 3, estimate | 1,583.73–2,711.81 |
| **All three, before tax, shipping and duty** | **5,682.07–7,335.92** |

Not in the orders: a Starlink Mini terminal the owner already has (2026-12-20). On the
ground at the site, its Wi-Fi gives the drone's computer a way to the model where the
house's own network does not reach. Nothing of it flies.

The first proposal was CAD 4,052.18. The difference: a second depth camera and a
second candidate (about CAD 1,200), the gimbal camera (360), the developer kit bought
before the flying computer (550), and the prices of the Jetson and of the aircraft kit
as they are today. Goods shipped from the United States or China pay 13% HST at the
border and may pay brokerage.

## 7. When each thing arrives

| Arrives | First thing to do with it |
| --- | --- |
| Transmitter | Fly PX4's simulator by hand with it over USB |
| Jetson kit | Flash JetPack 7.2; replay a recorded simulated flight through the perception and planning code and note time and memory |
| Each camera | Install its driver on the Jetson; record ten minutes indoors; check frames lost and timestamps |
| Both cameras | The measurements of [PLAN.md](../docs/PLAN.md), M6, by 31 January: targets at 2 to 10 m, white wall, twigs, sky, snow, sun and shade, by hand around a house |
| Aircraft kit | Assemble, weigh, calibrate; receiver on `RC IN`; takeover and failsafe on the bench; no propellers until both pass |
| First outdoor flights (April) | Hover time bare, then with ballast (section 5, check 1) |

## 8. Why two depth cameras and a gimbal

Figures from the review of 15 December, over five simulated flights at one residential
scene that reached the gutter photos (commit `05d28c4`). They show what the mission
uses, not what a real camera will return.

**The map takes its frames from both cameras.**

| | Forward | Down |
| --- | ---: | ---: |
| Frames the map took, five flights | 2,042 | 1,581 (43.6%) |

A rangefinder or an optical flow sensor gives one distance or a motion, not this image.

**Most depth is beyond 3 m, and a quarter to a half beyond 6 m.** Shares of the valid
samples under the 10 m range:

| Depth along the optical axis | Forward | Down |
| --- | ---: | ---: |
| Under 3 m | 2.4% | 4.7% |
| 3 to under 6 m | 49.2% | 56.6% |
| 6 to under 8 m | 25.8% | 28.5% |
| 8 to under 10 m | 22.6% | 10.1% |

So a candidate is measured at 8 to 10 m, whatever range its maker states.

**The photos need a camera that tilts.** Over the modelled gutter (0.13 m deep, 0.16 m
wide) half the bottom shows from about 58° above the horizontal, most of it from nearly
straight above.

| Purpose | Photos asked for | Pitch asked for |
| --- | ---: | ---: |
| Gutter photos | 100 | −89° to −62° |
| A closer look at something the depth map cannot name | 19 | −60° to −40° |

Without a gimbal the mission skips the closer look and photographs gutters from the
side, where the lip hides what lies below it.

## 9. The depth cameras compared

| | ZED Mini | ZED 2i, 2.1 mm | Gemini 335 | Gemini 335L |
| --- | ---: | ---: | ---: | ---: |
| Baseline | 63 mm | 120 mm | 50 mm | 95 mm |
| Maker's ideal range | 0.1–9 m | 0.3–12 m | 0.26–3 m | 0.25–6 m |
| Depth field of view | — | 110° × 70° | — | 90° × 65° |
| Mass | 63 g | 229 g | 97 g | 133 g |
| Works from | 0 °C | −10 °C | — | −10 °C |
| Shutter | Rolling | Rolling | — | Global |
| Depth computed | On the host's NVIDIA GPU | On the host's NVIDIA GPU | In the camera | In the camera |
| Visual-inertial odometry | In the maker's SDK | In the maker's SDK | Not supplied (IMU only) | Not supplied (IMU only) |
| Protection | — | IP66 with the locking cable | — | IP65 |
| Price, 16 Dec | CAD 579 | CAD 724 | USD 264 | USD 359 |

A dash is a figure not checked. The two bought are the ones that work below freezing
and whose ideal range reaches furthest in each family. They differ where the decision
lies: the ZED 2i gives poses and the longer baseline but loads the Jetson's GPU and
weighs 96 g more; the Gemini 335L computes depth itself and has a global shutter, but
its ideal range ends at 6 m and its odometry has to be built. Two ZED cameras at 1080p
and 30 frames a second send about 500 MB a second between them, by Stereolabs' own
example, and may not fit in 8 GB with the map and the planner.

Each candidate gets the same targets and the same procedure ([PLAN.md](../docs/PLAN.md),
M6): the median and 95th-percentile error and the share of valid pixels at 2, 4, 6, 8
and 10 m; the plane-fit error at 8 to 10 m; what is missing or wrong on white walls,
roofs, twigs, leaves, sky and snow, in sun, backlight and shade; frames lost and the
drift of the odometry when carried by hand; then the perception code replayed on the
recordings, counting free space that was not free.

## 10. Mass

| | Mass |
| --- | ---: |
| X500 v2 frame, as listed by Holybro | 610 g |
| Payload Holybro rates, without the battery, at 70% throttle | 1,500 g |
| Jetson baseboard with module, heat sink, flight controller, SSD and Wi-Fi | About 203 g |
| ZED 2i and Gemini 335L | 362 g |
| Two Gemini 335L | 266 g |
| Two ZED 2i | 458 g |
| Gimbal camera (SIYI A8 mini) | 95 g |
| Mounts, cables, antennas | To be weighed |
| 4S 5000 mAh LiPo | About 480 g |

Weigh the assembled aircraft; the rows overlap (the baseboard figure includes the flight
controller that the kit already carries).
