# RoboMaster M2006 firmware for STM32G474RE

This project controls one M2006 P36 motor through its C610 ESC. The STM32 sends classic CAN current commands and receives rotor feedback. The firmware limits the commanded current to 3 A in either direction.

## Hardware and firmware configuration

| Setting | Configuration |
| --- | --- |
| MCU | STM32G474RE |
| System clock | 170 MHz from 16 MHz HSI via PLL |
| CAN peripheral | FDCAN1, classic CAN, 1 Mbps |
| CAN timing | Prescaler 10, segment 1 = 14, segment 2 = 2 |
| FDCAN pins | PA11 RX, PA12 TX, AF9 |
| UART | LPUART1, 115200 baud, 8 data bits, no parity, 1 stop bit |
| UART pins | PB10 TX, PB11 RX, AF12 |
| Motor command | Standard CAN ID `0x200`, motor ID 1 in the first 16-bit slot |
| Motor feedback | Standard CAN ID `0x201` for motor ID 1 |
| Interlock | PC13 with pull-up, normally closed switch to GND |
| Current cap | `-3000` to `+3000` command units, approximately `-3 A` to `+3 A` |

The C610 accepts current commands from -10000 to +10000, corresponding to approximately -10 A to +10 A. The firmware therefore caps the signed command at 3000 units. The C610 is rated for up to 10 A continuous, while the M2006 system's rated current is 3 A. This project uses the requested 3 A command cap.

Connect the C610 CAN interface to FDCAN1, with a common ground and a CAN bus rated for 1 Mbps. Fit the required CAN termination at the ends of the bus. Set the ESC address to 1 for the default firmware selection. To permit motion, connect a normally closed interlock switch between PC13 and GND. The switch opening or a disconnected wire pulls PC13 high and disables motor commands. Leave the motor mechanically unloaded and secure during initial checks.

## Build and flash

Open the project in STM32CubeIDE and select the STM32G474RE target. Build the `robomaster_test1` target and flash it to the board. Confirm that FDCAN1 and LPUART1 initialize without errors.

## Control and live feedback

Connect a 3.3 V USB-to-UART adapter to PB10/PB11 and GND, or use an interface routed to LPUART1. Open a serial terminal at **115200 baud, 8-N-1**, with local echo optional. Send one ASCII character at a time:

| Key | Action |
| --- | --- |
| `W` | Command forward torque at the 3 A limit |
| `S` | Command reverse torque at the 3 A limit |
| `X` or space | Stop by commanding zero current |

Commands remain active until another key is received, the interlock opens, or the MCU resets. There is no timed startup run. Releasing a key on a terminal does not send a stop command, so send `X` or space to stop.

The terminal prints a status line every 100 ms with the MCU tick, commanded raw current, feedback status and age, encoder angle, rotor speed, measured torque current in mA, motor temperature, interlock state, and CAN transmit/receive error counts. Feedback fields remain at their last received values if CAN feedback stops, so check the feedback status and age. The `g_motor_feedback`, `g_motor_command_raw`, `g_motor_interlock_active`, `g_motor_can_tx_failures`, and `g_motor_can_rx_failures` globals are also available in the debugger for live inspection.

The motor turns the direction represented by `W` according to its wiring and mounting. If physical forward is reversed, swap the `W` and `S` command signs in `SingleMotorTest_OnUartByte`.
