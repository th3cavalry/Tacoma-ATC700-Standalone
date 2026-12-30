# E70 transfer box wiring

**Status: `listed`.** Written in our own words from BMW wiring diagrams. Not checked on the donor car or any physical part. Diagrams are not stored here.

## Transfer box control unit, connector X8603

From the [VTG transmission control page](https://charm.li/BMW/2011/X5%20xDrive%2035d%20%28E70%29%20L6-3.0L%20DSL%20Turbo%20%28M57Y%29/Repair%20and%20Diagnosis/Diagrams/Electrical%20Diagrams/Transfer%20Case/VTG%20Transmission%20Control/). Colours are at the module side.

| Pin | Colour | Signal |
|---|---|---|
| 1 | RT | Terminal 30, rear power distribution box fuse F92, 25 A |
| 2 | BR | Ground |
| 3 | GE/GN | Wake-up (15WUP) |
| 6 | SW/BL | PT-CAN high |
| 7 | GE | PT-CAN low |
| 8 | RT | Terminal 30G, fuse F125, 5 A |

## Transfer case actuator (2008 petrol X5 diagram, not the 35d)

From a 2008 X5 4.8i wiring diagram, where the control unit's power connector is called X10594 and has the same pin functions as X8603 above. The actuator connector there is X80003. Sensor pin functions are not labelled.

| Module X80003 pin | Colour | Goes to |
|---|---|---|
| 1 | YEL | Classification resistor pin 1 |
| 2 | BLK | Actuator sensor, pin 4 |
| 3 | BRN | Motor, actuator pin 8 |
| 4 | RED | Motor, actuator pin 1 |
| 5 | BRN | Actuator sensor pin 7 and classification resistor pin 2 (spliced) |
| 6 | VIO | Actuator sensor, pin 3 |
| 7 | RED/WHT | Actuator sensor, pin 6 |
| 8 | BLU | Actuator sensor, pin 5 |

## To check against this firmware

- The firmware assumes a two-channel (A/B) Hall encoder. The actuator sensor has five wires to the module (pins 2, 5, 6, 7, 8) and their functions are unknown. Measure before connecting it to the ESP32.
- The stock control unit's motor supply comes through a **25 A** fuse. The README suggests 40 A; review that once the motor current has been measured.
- The stock unit reads a classification resistor (pins 1 and 5). Record its value from the donor.

## X80003 as read from the LEMON 2011 X5 35d diagrams (2026-12-30)

The module power plug is printed as X10594. Colours and actuator pins differ in places from the 2008 table above, so ohm the donor harness before connecting.

| Module X80003 pin | Colour | Goes to |
|---|---|---|
| 1 | YEL | Classification resistor pin 1 |
| 2 | BLK | Actuator pin 4 |
| 3 | BRN | Actuator pin 8 (motor) |
| 4 | RED/WHT | Actuator pin 1 (motor) |
| 5 | BRN | Classification resistor pin 2 |
| 6 | VIO | Actuator pin 3 |
| 7 | RED/WHT | Actuator pin 6 |
| 8 | BLU | Actuator pin 2 |

The same source gives X8603 as 1 RED/WHT, 2 BRN, 3 GRN/RED, 6 BLU/RED, 7 RED, 8 RED/GRN. Pins 1, 3, 6, 7 and 8 differ from the colours above.
