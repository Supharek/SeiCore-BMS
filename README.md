# SeiCore AI — 72V LiFePO₄ EV Battery Pack & BMS Telemetry

**Electric motorcycle battery pack & real-time BLE monitoring · ESP32, C++ (PlatformIO), NimBLE, JK Smart BMS**

I built a 72V LiFePO₄ battery pack for my electric motorcycle and wanted to observe how individual cell voltages, discharge load, and regenerative braking behaved during real road riding rather than relying on a rough percentage estimate.

## My Role & Development Approach

- **Hardware (hands-on):** Designed and assembled the **46-cell LiFePO₄ pack (23S2P, ~73.6V)**, wired and configured the **JK Smart BMS (`JK-BD6A24S10P`)**, and installed the ESP32 telemetry module on the motorcycle.
- **Firmware & Verification (AI-assisted coding + real-hardware testing):** Defined system requirements and used AI-assisted development to create the ESP32 C++ BLE firmware (`NimBLE-Arduino`). I flashed, debugged, and road-tested the firmware directly against the live JK BMS and analyzed the collected field data.

## How the Telemetry Firmware Works (`firmware/`)

- Connects to the JK Smart BMS over BLE GATT (`0xFFE0` / `0xFFE1`), sends the protocol handshake (`0x97` / `0x96`), reassembles fragmented notifications into the **300-byte Frame `0x02`**, and verifies the byte-299 checksum.
- Uses adaptive reporting (**3 s** while riding, **30 s** while parked) and a 30-second hardware watchdog to keep uploads stable and storage compact.
- All Wi-Fi credentials and Firebase keys are excluded from this repository—configure your own credentials in `firmware/include/secrets.h` based on `secrets.h.example`.

## Field Ride Observations (Real Road Testing)

| Observation | Recorded Value |
| --- | ---: |
| Field telemetry points logged (26+ hours) | 2,981+ |
| Peak discharge current during acceleration | −64.46 A (~4.5 kW) |
| Peak regenerative braking current | +7.39 A |
| Median dynamic pack internal resistance (ΔV / ΔI) | ~92.1 mΩ |

During sudden throttle spikes, some cell groups appeared to sag differently within the same frame. Because the BMS multiplexes cell-group measurements sequentially, rapid current changes introduce timing skew between groups—an important detail when distinguishing true weak cells from transient measurement artifacts.

[← Back to Profile](https://github.com/Supharek)
