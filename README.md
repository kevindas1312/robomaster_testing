## Communication

| Interface | Configuration |
| :--- | :--- |
| CAN | Classic CAN, 1 Mbps, automatic retransmission enabled |
| CAN pins | PA11 RX, PA12 TX |
| CAN timing | Prescaler 10, segment 1 = 14, segment 2 = 2, SJW = 1 |
| Motor command ID | `0x200` |
| Accepted motor feedback | `0x201`–`0x204` |
| Serial format | 115200 baud, 8N1, CRC-protected commands |
| Telemetry | Approximately 10 Hz |
