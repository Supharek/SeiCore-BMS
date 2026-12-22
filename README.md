# SeiCore AI

**Electric motorcycle battery monitor · ESP32, C++, NimBLE, JK Smart BMS**

I wanted to see how the battery behaved under acceleration and regenerative braking. I assembled a 46-cell LiFePO₄ pack in a 23S2P arrangement and wrote firmware to collect readings from the battery management system (BMS).

## From BLE fragments to readings

The BMS sends a 300-byte frame in several BLE notifications. I wrote a parser to reassemble the fragments and check the last byte against the calculated checksum. I tested the parser with four Unity tests.

The firmware reports every 3 seconds while riding and every 30 seconds when parked. This kept the log small while retaining more detail during a ride.

## What the ride data showed

| Observation | Recorded value |
| --- | ---: |
| Field readings over more than 26 hours | 2,981 |
| Peak discharge current | −64.46 A |
| Peak regenerative braking current | +7.39 A |
| Median dynamic pack resistance, estimated from ΔV/ΔI | 92.1 mΩ |

A sudden change in load made some cell groups appear to drop further than others. The BMS samples groups in sequence, so a single frame can contain values from different moments in a current spike. That timing difference matters when deciding whether a group is consistently weaker.

[← All projects](https://github.com/Supharek#selected-projects)
