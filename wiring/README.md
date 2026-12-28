# Wiring

> [!CAUTION]
> **Nobody has tried this with real wire. Do not solder from it.** Everything here comes from a computer model.

![The wires of the body, seen from the right](1-body-right.png)
![The wires of the body, seen from the left](2-body-left.png)
![The cables between servos](3-servos.png)

## What is checked, on the computer
- All 79 wires go from the pin they should to the pin they should, and no pin is on two lines.
- Standing up, no wire goes into a printed part, a component or another wire.
- With each joint at its limits, every cable is long enough. The tightest has 4.2 mm to spare.

## What is wrong or not checked
- **Tight bends:** 54 of the 79 wires bend more sharply than 3 times their thickness. A test with real wire has to decide.
- **Current in the hips:** 3.0 A in the wires of servos 1 and 2, at the limit of their connector (3 A). **The current limits of the servos, set by software, are a must.**
- **Converter:** we count on 7.35 A with the battery almost empty, read from a graph of its maker. Its datasheet gives 5.5 A as typical, at 36 V.
- **Nothing cuts the power when the battery is low,** and this version does not measure it.
- **The 10 A fuse** and its holder are a proposal: the battery tray in `cad/` has no place for them yet.
- Not checked: the plugs of the servo cables (they are not drawn), several joints moving at once, putting the shell on with the wires in place, and the ground loop through the serial plug.

## Open it in TALOS
Open the folder [`talos-project`](talos-project) in TALOS 0.3.0 and go to *Electronics*.

## Every wire
- **Cut** is the length in the drawing plus an allowance for each end, which is a guess: calibrate it with the first cable.
- **The colour** is our proposal. Go by the pin, not by the colour: ready-made cables may use others.
- **Servo sockets:** from behind, with the shaft at the top, TTL-A is on the left and TTL-B on the right, from the drawing of ROBOTIS. Check it with a multimeter.
- **Battery:** measure its polarity before connecting anything.
- **Amps:** with the current limits of the servos set by software. The second number is a cautious limit (NASA EEE-INST-002, bundled wire); ⚠ is above it.

### Motor board

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| w01 | 5 V | Motor board · J5.2 (VIN+) | Motor board plug · A.1 (5V) | red | 24 | - | **73** |
| w02 | ground | Motor board · J5.1 (VIN-) | Motor board plug · A.2 (GND) | black | 24 | - | **64** |
| w03 | data | Motor board · J11.3 (DATA) | Motor board plug · A.3 (DATA) | white | 26 | - | **40** |
| w26 | 5 V | Splice box · MB_5V.1 (5V) | Motor board plug · B.1 (5V) | red | 24 | - | **46** |
| w27 | ground | Splice box · MB_GND.1 (GND) | Motor board plug · B.2 (GND) | black | 24 | - | **41** |
| w28 | data | Splice box · MB_DATA.1 (DATA) | Motor board plug · B.3 (DATA) | white | 26 | - | **43** |

### Serial between boards

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| w04 | serial, board to Pi | Motor board · J12.4 (TX) | Serial plug · A.1 (TX) | green | 26 | - | **47** |
| w05 | serial, Pi to board | Motor board · J12.3 (RX) | Serial plug · A.2 (RX) | yellow | 26 | - | **51** |
| w06 | ground | Motor board · J12.1 (GND) | Serial plug · A.3 (GND) | black | 26 | - | **55** |
| w09 | serial, Pi to board | Computer · J8.8 (GPIO14) | Serial plug · B.2 (RX) | yellow | 26 | - | **96** |
| w10 | serial, board to Pi | Computer · J8.10 (GPIO15) | Serial plug · B.1 (TX) | green | 26 | - | **104** |
| w11 | ground | Computer · J8.14 (GND) | Serial plug · B.3 (GND) | black | 26 | - | **96** |

### 5 V of the Pi

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| w07 | 5 V | Computer · J8.4 (5V) | Pi plug · A.1 (5V) | red | 24 | 0.35 / 2.0 | **81** |
| w08 | ground | Computer · J8.6 (GND) | Pi plug · A.2 (GND) | black | 24 | 0.35 / 2.0 | **85** |
| w29 | 5 V | Splice box · PI.1 (5V) | Pi plug · B.1 (5V) | red | 24 | 0.35 / 2.0 | **41** |
| w30 | ground | Splice box · PI.2 (GND) | Pi plug · B.2 (GND) | black | 24 | 0.35 / 2.0 | **45** |

### 5 V of the converter

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| w12 | 5 V | 5 V converter · J1.1 (VOUT) | Splice box · IN_5V.1 (5V) | red | 20 | 3.67 / 3.7 | **57** |
| w13 | 5 V | 5 V converter · J2.1 (VOUT) | Splice box · IN_5V.2 (5V) | red | 20 | 3.67 / 3.7 | **61** |
| w14 | ground | 5 V converter · J1.2 (GND) | Splice box · IN_GND.1 (GND) | black | 20 | 3.67 / 3.7 | **56** |
| w15 | ground | 5 V converter · J2.2 (GND) | Splice box · IN_GND.2 (GND) | black | 20 | 3.67 / 3.7 | **58** |

### Battery: measure the polarity before connecting

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| w16 | battery + | 5 V converter · J1.4 (VIN) | Battery plug · A.1 (+) | red | 20 | 3.55 / 3.7 | **35** |
| w17 | battery + | 5 V converter · J2.4 (VIN) | Battery plug · A.1 (+) | red | 20 | 3.55 / 3.7 | **27** |
| w18 | ground | 5 V converter · J1.3 (GND) | Battery plug · A.2 (-) | black | 20 | 3.55 / 3.7 | **28** |
| w19 | ground | 5 V converter · J2.3 (GND) | Battery plug · A.2 (-) | black | 20 | 3.55 / 3.7 | **24** |
| w20 | battery + | Battery plug · B.1 (+) | 10 A fuse · OUT.1 (OUT) | red | 20 | 3.55 / 3.7 | **35** |
| w21 | battery + | Battery plug · B.1 (+) | 10 A fuse · OUT.1 (OUT) | red | 20 | 3.55 / 3.7 | **33** |
| w22 | battery + (before the fuse) | Battery · OUT.1 (+) | 10 A fuse · IN.1 (IN) | red | 20 | 3.55 / 3.7 | **53** |
| w23 | battery + (before the fuse) | Battery · OUT.1 (+) | 10 A fuse · IN.1 (IN) | red | 20 | 3.55 / 3.7 | **54** |
| w24 | ground | Battery plug · B.2 (-) | Battery · OUT.2 (-) | black | 20 | 3.55 / 3.7 | **53** |
| w25 | ground | Battery plug · B.2 (-) | Battery · OUT.2 (-) | black | 20 | 3.55 / 3.7 | **55** |

### Splice box to servo 1

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| w31 | ground | Splice box · S1.1 (GND) | Servo 1: left hip yaw · TTL-A.1 (GND) | black | 21 | 3.00 / 2.5 ⚠ | **30** |
| w32 | 5 V | Splice box · S1.2 (5V) | Servo 1: left hip yaw · TTL-A.2 (VDD) | red | 21 | 3.00 / 2.5 ⚠ | **30** |
| w33 | data | Splice box · S1.3 (DATA) | Servo 1: left hip yaw · TTL-A.3 (DATA) | white | 21 | - | **28** |

### Splice box to servo 2

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| w34 | ground | Splice box · S2.1 (GND) | Servo 2: right hip yaw · TTL-B.1 (GND) | black | 21 | 3.00 / 2.5 ⚠ | **80** |
| w35 | 5 V | Splice box · S2.2 (5V) | Servo 2: right hip yaw · TTL-B.2 (VDD) | red | 21 | 3.00 / 2.5 ⚠ | **84** |
| w36 | data | Splice box · S2.3 (DATA) | Servo 2: right hip yaw · TTL-B.3 (DATA) | white | 21 | - | **84** |

### Splice box to servo 11

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| w37 | ground | Splice box · S11.1 (GND) | Servo 11: neck · TTL-A.1 (GND) | black | 21 | 1.00 / 2.5 | **73** |
| w38 | 5 V | Splice box · S11.2 (5V) | Servo 11: neck · TTL-A.2 (VDD) | red | 21 | 1.00 / 2.5 | **73** |
| w39 | data | Splice box · S11.3 (DATA) | Servo 11: neck · TTL-A.3 (DATA) | white | 21 | - | **71** |

### Servo 1 to servo 3

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s1_3_g | ground | Servo 1: left hip yaw · TTL-B.1 (GND) | Servo 3: left hip roll · TTL-B.1 (GND) | black | 21 | 2.75 / 2.5 ⚠ | **95** |
| c_s1_3_v | 5 V | Servo 1: left hip yaw · TTL-B.2 (VDD) | Servo 3: left hip roll · TTL-B.2 (VDD) | red | 21 | 2.75 / 2.5 ⚠ | **97** |
| c_s1_3_d | data | Servo 1: left hip yaw · TTL-B.3 (DATA) | Servo 3: left hip roll · TTL-B.3 (DATA) | white | 21 | - | **98** |

### Servo 3 to servo 5

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s3_5_g | ground | Servo 3: left hip roll · TTL-A.1 (GND) | Servo 5: left hip pitch · TTL-B.1 (GND) | black | 21 | 2.40 / 2.5 | **114** |
| c_s3_5_v | 5 V | Servo 3: left hip roll · TTL-A.2 (VDD) | Servo 5: left hip pitch · TTL-B.2 (VDD) | red | 21 | 2.40 / 2.5 | **118** |
| c_s3_5_d | data | Servo 3: left hip roll · TTL-A.3 (DATA) | Servo 5: left hip pitch · TTL-B.3 (DATA) | white | 21 | - | **118** |

### Servo 5 to servo 7

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s5_7_g | ground | Servo 5: left hip pitch · TTL-A.1 (GND) | Servo 7: left knee · TTL-B.1 (GND) | black | 21 | 1.45 / 2.5 | **48** |
| c_s5_7_v | 5 V | Servo 5: left hip pitch · TTL-A.2 (VDD) | Servo 7: left knee · TTL-B.2 (VDD) | red | 21 | 1.45 / 2.5 | **46** |
| c_s5_7_d | data | Servo 5: left hip pitch · TTL-A.3 (DATA) | Servo 7: left knee · TTL-B.3 (DATA) | white | 21 | - | **40** |

### Servo 7 to servo 9

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s7_9_g | ground | Servo 7: left knee · TTL-A.1 (GND) | Servo 9: left ankle · TTL-A.1 (GND) | black | 21 | 0.55 / 2.5 | **69** |
| c_s7_9_v | 5 V | Servo 7: left knee · TTL-A.2 (VDD) | Servo 9: left ankle · TTL-A.2 (VDD) | red | 21 | 0.55 / 2.5 | **65** |
| c_s7_9_d | data | Servo 7: left knee · TTL-A.3 (DATA) | Servo 9: left ankle · TTL-A.3 (DATA) | white | 21 | - | **65** |

### Servo 2 to servo 4

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s2_4_g | ground | Servo 2: right hip yaw · TTL-A.1 (GND) | Servo 4: right hip roll · TTL-A.1 (GND) | black | 21 | 2.75 / 2.5 ⚠ | **103** |
| c_s2_4_v | 5 V | Servo 2: right hip yaw · TTL-A.2 (VDD) | Servo 4: right hip roll · TTL-A.2 (VDD) | red | 21 | 2.75 / 2.5 ⚠ | **102** |
| c_s2_4_d | data | Servo 2: right hip yaw · TTL-A.3 (DATA) | Servo 4: right hip roll · TTL-A.3 (DATA) | white | 21 | - | **99** |

### Servo 4 to servo 6

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s4_6_g | ground | Servo 4: right hip roll · TTL-B.1 (GND) | Servo 6: right hip pitch · TTL-A.1 (GND) | black | 21 | 2.40 / 2.5 | **118** |
| c_s4_6_v | 5 V | Servo 4: right hip roll · TTL-B.2 (VDD) | Servo 6: right hip pitch · TTL-A.2 (VDD) | red | 21 | 2.40 / 2.5 | **118** |
| c_s4_6_d | data | Servo 4: right hip roll · TTL-B.3 (DATA) | Servo 6: right hip pitch · TTL-A.3 (DATA) | white | 21 | - | **114** |

### Servo 6 to servo 8

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s6_8_g | ground | Servo 6: right hip pitch · TTL-B.1 (GND) | Servo 8: right knee · TTL-A.1 (GND) | black | 21 | 1.45 / 2.5 | **40** |
| c_s6_8_v | 5 V | Servo 6: right hip pitch · TTL-B.2 (VDD) | Servo 8: right knee · TTL-A.2 (VDD) | red | 21 | 1.45 / 2.5 | **45** |
| c_s6_8_d | data | Servo 6: right hip pitch · TTL-B.3 (DATA) | Servo 8: right knee · TTL-A.3 (DATA) | white | 21 | - | **48** |

### Servo 8 to servo 10

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s8_10_g | ground | Servo 8: right knee · TTL-B.1 (GND) | Servo 10: right ankle · TTL-B.1 (GND) | black | 21 | 0.55 / 2.5 | **67** |
| c_s8_10_v | 5 V | Servo 8: right knee · TTL-B.2 (VDD) | Servo 10: right ankle · TTL-B.2 (VDD) | red | 21 | 0.55 / 2.5 | **67** |
| c_s8_10_d | data | Servo 8: right knee · TTL-B.3 (DATA) | Servo 10: right ankle · TTL-B.3 (DATA) | white | 21 | - | **70** |

### Servo 11 to servo 12

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s11_12_g | ground | Servo 11: neck · TTL-B.1 (GND) | Servo 12: head pitch · TTL-B.1 (GND) | black | 21 | 0.70 / 2.5 | **62** |
| c_s11_12_v | 5 V | Servo 11: neck · TTL-B.2 (VDD) | Servo 12: head pitch · TTL-B.2 (VDD) | red | 21 | 0.70 / 2.5 | **62** |
| c_s11_12_d | data | Servo 11: neck · TTL-B.3 (DATA) | Servo 12: head pitch · TTL-B.3 (DATA) | white | 21 | - | **64** |

### Servo 12 to servo 13

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s12_13_g | ground | Servo 12: head pitch · TTL-A.1 (GND) | Servo 13: head yaw · TTL-B.1 (GND) | black | 21 | 0.50 / 2.5 | **73** |
| c_s12_13_v | 5 V | Servo 12: head pitch · TTL-A.2 (VDD) | Servo 13: head yaw · TTL-B.2 (VDD) | red | 21 | 0.50 / 2.5 | **76** |
| c_s12_13_d | data | Servo 12: head pitch · TTL-A.3 (DATA) | Servo 13: head yaw · TTL-B.3 (DATA) | white | 21 | - | **81** |

### Servo 13 to servo 14

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s13_14_g | ground | Servo 13: head yaw · TTL-A.1 (GND) | Servo 14: head roll · TTL-B.1 (GND) | black | 21 | 0.20 / 2.5 | **91** |
| c_s13_14_v | 5 V | Servo 13: head yaw · TTL-A.2 (VDD) | Servo 14: head roll · TTL-B.2 (VDD) | red | 21 | 0.20 / 2.5 | **94** |
| c_s13_14_d | data | Servo 13: head yaw · TTL-A.3 (DATA) | Servo 14: head roll · TTL-B.3 (DATA) | white | 21 | - | **100** |

### Servo 14 to servo 15

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| c_s14_15_g | ground | Servo 14: head roll · TTL-A.1 (GND) | Servo 15: jaw · TTL-A.1 (GND) | black | 21 | 0.10 / 2.5 | **67** |
| c_s14_15_v | 5 V | Servo 14: head roll · TTL-A.2 (VDD) | Servo 15: jaw · TTL-A.2 (VDD) | red | 21 | 0.10 / 2.5 | **67** |
| c_s14_15_d | data | Servo 14: head roll · TTL-A.3 (DATA) | Servo 15: jaw · TTL-A.3 (DATA) | white | 21 | - | **64** |

### Sensor

| Wire | Line | From | To | Colour | AWG | Amps / cautious limit | **Cut, mm** |
|---|---|---|---|---|---|---|---|
| s_gnd | ground | Balance sensor · CONN4.1 (GND) | Computer · J8.9 (GND) | black | 28 | - | **125** |
| s_3v3 | 3.3 V | Balance sensor · CONN4.2 (VIN) | Computer · J8.1 (3V3) | red | 28 | - | **123** |
| s_sda | SDA | Balance sensor · CONN4.3 (SDA) | Computer · J8.3 (GPIO2) | blue | 28 | - | **127** |
| s_scl | SCL | Balance sensor · CONN4.4 (SCL) | Computer · J8.5 (GPIO3) | yellow | 28 | - | **125** |
