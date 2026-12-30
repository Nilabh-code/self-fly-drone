# Flight Plan — Self Fly Drone

## Camera configuration

**Mounting: facing straight DOWN at the ground.** This is deliberate — it's the optical-flow hover geometry:

- Downward view of a textured floor = velocity estimation via Lucas-Kanade optical flow (laptop-side OpenCV).
- ArUco markers on the floor/walls give absolute position references for waypoint navigation.
- **Frame constraint:** camera aperture must have a clear straight-down field of view — arms, legs and wires must stay outside the cone. Keep the belly of the drone open.
- **Vibration:** camera mount must be rigid (flow is noisy with shake); the MPU6050 gets a foam damper pad under it and the DLPF enabled.

**Known limits of a down camera + no ToF sensor (VL53L0X not ordered):**

| Axis | How it's controlled | Quality |
|---|---|---|
| Horizontal (x/y) | optical flow closes the position loop | ✅ solid hover over any textured floor |
| Altitude (z) | manual throttle (laptop/phone slider) first; flow-divergence auto-estimation later | ⚠️ hands-off hover needs the ₹150 VL53L0X upgrade |
| Yaw | nothing corrects it (MPU6050 has no magnetometer) | drone slowly rotates in hover; position still holds — acceptable at this class |

## Control architecture

```
[ESP32-S3 core 0]  MPU6050 @1kHz → attitude PID (rate→angle cascade) → motor mix → 4× PWM → Si2302 drivers
[ESP32-S3 core 1]  WiFi UDP ↔ laptop  (~20-50 Hz, 10-20 ms latency)
[laptop]           MJPEG stream in → OpenCV optical flow (+ArUco) → velocity/position setpoints → UDP out
                   telemetry dashboard: battery, attitude, link quality, flow residual
```

- Attitude loop: 500 Hz–1 kHz on core 0. Flow loop: video-rate (~20-30 Hz) on the laptop.
- Motor mix: standard quad X. **Direction is fixed by CW/CCW prop pairs** — the drivers are unidirectional (one Si2302 per motor), throttle by PWM duty only.
- Failsafe: link loss > 500 ms → all motors cut. Low battery: warn at 3.5V/cell, auto-cut at 3.3V/cell.

## Flight modes

1. **Bench/test** — motors enabled, no props. Everything verified before anything spins.
2. **Angle mode (self-level)** — pilot gives attitude/velocity intent, ESP32 keeps the drone upright. The learning mode.
3. **Position hold** — optical flow closes the horizontal loop → hands-off hover. Throttle is still pilot-managed until the ToF upgrade.
4. **Marker nav** — ArUco waypoints: fly-to-marker, line-following, simple missions.
5. **Agent control (end goal)** — Hermes notch agent on the laptop speaks the UDP API: *"hey drone, hover here, come to the kitchen marker"*. The local SkyDive replacement.

## What we can do (capability roadmap)

- Self-stabilizing flight — it cannot tip over on its own
- Hands-off horizontal hover over any textured floor
- Fly-to-marker / waypoint runs with printed ArUco tags
- Live video of the ground on phone/laptop (and onboard recording to the TF slot if the board has one — to confirm)
- Telemetry: battery voltage, attitude, link health
- Gentle autonomous missions once markers are laid down

## Flying progression (the order we do things)

**Phase A — bench (no props)**
1. Solder driver channels, continuity checks, per-channel test (see motor-driver.md)
2. Flash firmware; IMU calibration (gyro bias, accel offsets with the drone level)
3. Tilt-by-hand test: telemetry must show correct pitch/roll signs

**Phase B — guarded spin (props ON, held down)**
4. Hold the drone firmly on the bed/floor, gentle throttle: verify all 4 motors respond, no tipping (tip = mix or PID sign error, fix before release)
5. Verify X motor order: diagonals same direction, neighbours opposite

**Phase C — first flight (angle mode)**
6. Open space, nothing fragile, no people in the room
7. Level hold, gentle throttle to ~50-60% hover, let angle mode self-level; pilot handles attitude
8. Expect ~4-6 min flight time on the 500mAh pack (warn at 3.5V, land by 3.3V)

**Phase D — hover**
9. Laptop optical flow running; angle mode + flow loop closed → hands-off hover
10. Flow gains start VERY soft (it lags ~100-200 ms; hard gains = oscillation)

**Phase E — autonomy**
11. Print ArUco markers, lay a floor course
12. Fly-to-marker → waypoint line-follow → Hermes agent commands

## Reality check (thrust budget)

- AUW estimate: frame 15-20 g + battery ~10 g + electronics ~12 g + motors 4×5 g + props/wires ~8 g ≈ **60-70 g**
- 8 mm coreless motors + 55 mm props: roughly 10-20 g thrust each → **40-80 g total**
- Thrust/weight ≈ 0.7-1.2 → it will fly, but gently. If marginal: lighten the frame (10% infill, thin walls) before anything else. No aggressive maneuvers, ever — these motors and this battery are the limit, not the code.

## Safety

- Props at this RPM cut skin — keep faces/hands clear, test behind the drone's own body first
- Battery: double-sided tape + strap, never a loose pack; charge only on a 1S-capable charger
- First flights: clear the room, remove fragile objects, one person on the throttle
- Link-loss failsafe verified on the bench BEFORE first flight