# RideLab Arduino telemetry

`RideLabTelemetry` targets Arduino UNO R4 WiFi.

1. Copy `RideLabTelemetry/arduino_secrets.h.example` to `RideLabTelemetry/arduino_secrets.h`.
2. Enter up to four known 2.4 GHz Wi-Fi SSID/password profiles. Empty profiles are ignored and the strongest visible configured network is tried first.
3. Open `RideLabTelemetry/RideLabTelemetry.ino` in Arduino IDE.
4. Select `Arduino UNO R4 WiFi` and the detected COM port.
5. Upload and open Serial Monitor at 115200 baud.

After Wi-Fi connects, the sketch broadcasts `RIDELAB_DISCOVER_V1` on UDP port 8001. The PC backend replies from the correct network interface, so no laptop IP address is stored in the sketch. The Arduino then opens the existing authenticated WebSocket on the returned TCP port. If that endpoint becomes unreachable, discovery runs again automatically.

The sketch reads the GY-521/MPU6050 from `Wire` (`A4/SDA`, `A5/SCL`), exchanges CRC-protected telemetry and ACTIVE control frames with the STM32 over `Serial1` (`D0/RX`, `D1/TX`) at 115200 baud, and sends schema-v1 JSON to the local backend over WebSocket at 50 Hz. Missing STM32 fields are emitted as JSON `null`.

Expected Serial Monitor progression:

```text
[WIFI] connected to <SSID>
[DISCOVERY] backend found at <PC_IP>:8000
[WS] connected
[STATUS] ... wifi=OK ws=OK ...
```

Wi-Fi passwords remain in the ignored `arduino_secrets.h` file and must not be committed.
