# Custom Motor Driver (Si2302 discrete)

We build the motor driver ourselves instead of buying a DRV8833 board.

## Why this works

A fixed-pitch-prop quad only needs **one thrust direction per motor** — direction is set by the prop (CW/CCW pairs in an X layout), and thrust is controlled by PWM duty. So each motor needs only a **single low-side switch**, not a full H-bridge:

```
ESP32 PWM ──[100Ω]──┬── GATE  Si2302 N-MOSFET
                    │
                  [10k]              DRAIN ──▶ motor (−)
                    │                SOURCE ──▶ GND
                   GND
motor (+) ── Battery (+)
[1N4148 flyback across motor: cathode → motor (+), anode → motor (−)]
```

**4 motors = 4 channels of exactly this.** That's why the order was 10× MOSFET, 10× 10k, 10× diode — 4 used, the rest spares.

## Parts per channel

| Part | Role | Rating needed |
|---|---|---|
| Si2302 | low-side switch | 20V Vds, ~3.5A Id, logic-level gate (fine at 3.3V drive for toy motors) |
| 10kΩ | gate pull-down | keeps motor OFF during ESP32 boot — never skip |
| 1N4148 | flyback clamp across motor | see upgrade note below |
| 100Ω (optional) | gate series damping | slows edges slightly, reduces EMI |

## Power tree

```
1S LiPo (4.2V max)
 ├──▶ motor (+) rail ──▶ 4× motor(+), flyback diodes, driver drains
 └──▶ ESP32-S3 VIN/5V pin ──▶ onboard 3.3V LDO ──▶ ESP32, MPU6050
```

- **Common ground everywhere** (battery, ESP32, motors, IMU).
- ⚠️ **Brownout risk:** ESP32-S3 + WiFi peaks ~500mA; the CAM board's small LDO may sag when motors kick in. Mitigations, in order of preference:
  1. 470µF+ bulk electrolytic across the battery rails at the driver board.
  2. If still brownout: separate logic supply (phone charger + AMS111-3.3) during bench testing, common ground with motor battery.
- Charge the 1S pack only with a 1S-capable charger (balance/1S mode), never a 2S+ setting.

## Flyback diode note

1N4148 is a small-signal diode (200mA continuous) — marginal for motor back-EMF spikes but it will survive first tests on toy motors. **Upgrade path:** SS14 or 1N5819 Schottky across each motor when available (~₹2 each).

## Reference build

Max Imagination's "Tiny Brushed Motor Drivers with MOSFETs" (youtu.be/xW2Nwg_RX84) builds the identical topology — his unidirectional 4CH uses SI2300, and the video explicitly lists **Si2302 as a drop-in alternative** (ours). His project files (schematics + gerbers): https://drive.google.com/drive/folders/1oVloU0cYI_C_ffYhnXVZN4yCtFmBOQBR — grab the 4CH schematic if we want a visual while soldering.

Driver specs from that build (applies to ours too): 2–12V supply (1–3S), up to ~3A per channel, logic-level signal, near-zero idle draw. Perfect for our 1S pack + toy motors.

## Troubleshooting cheat sheet (from the reference video)

| Symptom | Cause | Fix |
|---|---|---|
| Driver board overheats | motor stall current exceeds ~3A | check motor stall draw; stay within rating |
| MOSFET dead on arrival | flyback diode installed backward | multimeter diode-test mode: diode should "beep" one way only; re-check polarity before powering |
| Motor ignores signal | bad signal source, or gate resistor too strong | keep gate pulldown 5–20k (ours is 10k ✓); verify PWM pin actually toggles |
| Motor runs with no signal | MOSFET drain-source shorted, or floating gate | replace MOSFET; verify 10k pulldown is soldered and gate isn't floating |

## Bring-up procedure (per channel, before anything flies)

1. Solder one channel on the perfboard; verify no solder bridges with a multimeter (continuity gate↔source should be OPEN, drain↔source OPEN).
2. Power logic from USB **only** (battery disconnected).
3. Apply 3.3V PWM at low duty (10%) to the gate pin from firmware; measure motor terminal voltage — should follow duty.
4. Repeat for all 4 channels, one at a time.
5. Only then connect the battery, and test motors one by one with the prop OFF the motor (or props off entirely for the first spin tests).

## Firmware pin map (provisional — adjust to the board's available pins)

| Function | ESP32-S3 pin |
|---|---|
| Motor PWM ×4 | 4 free GPIOs (LEDC channels) |
| I2C SDA/SCL | MPU6050 (+ VL53L0X later, same bus) |
| Camera | onboard (ESP32-S3 CAM board) |
| UART | debug logs |