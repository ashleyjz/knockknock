# Door Knock Detector

An ESP32 on the door listens with a microphone and an MPU6050 accelerometer.
When it hears a real knock (2–10 sharp raps that both make a sound and shake the
door), it lights LED1 and sends an MQTT message that pops up an alert on the
Node-RED dashboard. Sensor readings also go to the dashboard once per second.

## Wiring

- Microphone OUT -> D32, VCC -> 3V3, GND -> GND
- MPU6050 SDA -> D21, SCL -> D22, VCC -> 3V3, GND -> GND (AD0 -> GND)
- LED1 (red, knock detected) -> D2
- LED2 (yellow, blinks on each rap) -> D4

## MQTT topics

| Topic | When | Payload |
| --- | --- | --- |
| `iot/T17/knock` | each knock | `{"raps":3,"total":5,"ago_ms":12}` |
| `iot/T17/telemetry` | every second | `{"seq":42,"mic_level":180,"accel_g":1.00,"accel_x":..,"accel_y":..,"accel_z":..,"vib_g":0.004,"knocks":5,"rssi":-61,"uptime_s":420}` |
| `iot/T17/status` | on connect / when the device disappears | `online` (device, retained) or `offline` (broker, Last Will, retained) |

As in Lab 5, the broker publishes `offline` about 22 s (1.5 x the 15 s
keepalive) after the device goes silent. The dashboard shows the status, pops up
an alert when it changes to `offline`, and warns if telemetry stops for 5 s
while the status still says `online`. The telemetry rate is justified in a
comment above `TELEMETRY_MS` in `src/main.cpp`.

`mic_level` is the peak-to-peak microphone level over the last second, and
`vib_g` is the strongest door vibration in that second.

## Run it

1. Build and upload with PlatformIO, then open the Serial Monitor.
2. The board loads the Wi-Fi/MQTT credentials saved by Lab 5. If none are saved,
   type them in when prompted. To change them later, reset the board and type
   `PROVISION` (or `FORGET`) during the three-second startup window.
3. Keep the door still and quiet for the 2-second calibration.
4. Install Node-RED (`npm install -g node-red`), run `node-red`,
   and add `@flowfuse/node-red-dashboard` from Menu -> Manage palette.
   Import `nodered/flows.json`. Open the `EMQX Cloud` broker node, enter the
   EMQX host (same one the ESP32 uses) and the Lab 5 MQTT username/password,
   then Deploy.
5. Open `http://localhost:1880/dashboard/sensors` and knock twice.

The Serial Monitor prints one line per sound/vibration event with its numbers
and why it was or wasn't counted as a rap, so the thresholds at the top of
`src/main.cpp` can be tuned on the real door. Set `PRINT_TELEMETRY = true` to
also print the telemetry JSON every second.
