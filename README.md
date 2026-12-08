# 4S Li-ion Battery Management System Prototype

BMS for a 4-series Li-ion pack (18650 NMC cells) on a TM4C123G. It measures each cell voltage, pack current and temperature, balances the cells passively, controls charge/discharge FETs, and estimates state of charge. Live data goes to a PC over UART, where a Python tool logs and plots it. The SoC estimation is checked against a 1-RC cell model in Python.

## Hardware

- TM4C123G LaunchPad
- 4S pack, 2500 mAh cells
- Resistor dividers on each cell tap into the ADC
- 5 mΩ low-side shunt with a gain-50 current-sense amplifier, 1.65 V reference (bidirectional, 0.25 V/A)
- 10k NTC on the pack
- Back-to-back charge/discharge MOSFETs as the protection switch
- One bleed resistor + MOSFET per cell for passive balancing

| Pin | Function |
|-----|----------|
| PE3, PE2, PE1, PE0 (AIN0–3) | Cell taps 1–4 (through dividers) |
| PE5 (AIN8) | Current amplifier |
| PE4 (AIN9) | NTC |
| PB2 / PB3 | Charge FET / discharge FET enable |
| PA4–PA7 | Bleed FETs, cells 1–4 |
| PA0 / PA1 | UART0 (ICDI virtual COM port) |

PD0/PD1 aren't used because they're tied to PB6/PB7 on the LaunchPad.

## Firmware

The main loop runs every 100 ms:

1. Turn the bleed resistors off and wait 2 ms. Bleed current flows through the tap wiring and would pull the readings down.
2. Sample all six channels in one ADC sequence (16x hardware oversampling).
3. Cell voltage = tap n − tap n−1. Current is zeroed at boot while both FETs are still off. Temperature comes from the NTC beta equation.
4. Run the BMS logic, then apply the FET and balancing outputs.

Telemetry is sent once a second.

### Protection

Every limit has a separate set and clear level, and voltage/temperature faults must hold for 3 samples before they latch.

| Fault | Set | Clear | Opens |
|-------|-----|-------|-------|
| Over-voltage | any cell ≥ 4.25 V | ≤ 4.10 V | charge FET |
| Under-voltage | any cell ≤ 2.80 V | ≥ 3.00 V | discharge FET |
| Over-temperature | ≥ 60 °C | ≤ 50 °C | both |
| Charging when cold | ≤ 0 °C while charging | ≥ 5 °C | charge FET |
| Over-current | \|I\| ≥ 6 A (no debounce) | retry after 5 s | both |

With back-to-back FETs, an over-voltage pack can still discharge and an under-voltage pack can still charge, so it can recover without being power-cycled.

### State machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CHARGE: I > +100 mA
    IDLE --> DISCHARGE: I < -100 mA
    CHARGE --> IDLE: I < +50 mA
    DISCHARGE --> IDLE: I > -50 mA
    CHARGE --> DISCHARGE: I < -100 mA
    DISCHARGE --> CHARGE: I > +100 mA
    IDLE --> FAULT: any fault
    CHARGE --> FAULT: any fault
    DISCHARGE --> FAULT: any fault
    FAULT --> IDLE: all faults cleared
```

The 100/50 mA gap stops it from flickering between states near zero current.

### Balancing

Passive, only during charge or idle, only when the cell is above 3.90 V and the pack is below 45 °C. A cell starts bleeding when it is 20 mV above the lowest cell and stops at 5 mV.

### State of charge

- **Coulomb counting** every 100 ms against a 2500 mAh capacity.
- **OCV correction:** after 30 minutes with |I| < 20 mA, the cell voltage is close to open-circuit voltage, so SoC is reset from the OCV table. This removes the drift that builds up from current-sensor offset.
- **Full-charge reset:** SoC is set to 100 % when the top cell reaches 4.18 V and the charge current has tapered below C/20.
- At power-up, SoC is taken from OCV.

The OCV table in `bms_logic.c` is based on typical NMC 18650 discharge data.

### UART frame

```
$BMS,<t_ms>,<v1>,<v2>,<v3>,<v4>,<i_mA>,<temp_0.1C>,<soc_0.1%>,<state>,<faults_hex>,<bal_hex>*<XOR>\r\n
```

The checksum is an NMEA-style XOR of everything between `$` and `*`.

## Python tools

```
pip install -r tools/requirements.txt
```

**bms_monitor.py** reads the serial port, checks the checksum, prints each frame and can log to CSV and plot live:

```
python tools/bms_monitor.py --port COM5 --log run1.csv --plot
```

**rc_model.py** is a 1-RC equivalent circuit model (R0 plus one R1‖C1 branch, OCV from the same table as the firmware):

```
python tools/rc_model.py sim --plot          # model vs. a Python copy of the firmware SoC algorithm
python tools/rc_model.py sim --offset-ma 30  # effect of current-sensor offset
python tools/rc_model.py replay run1.csv     # predicted vs. measured cell voltage for a logged run
python tools/rc_model.py fit pulse.csv       # R0, R1, C1 from a discharge pulse + rest
```

`sim` runs a discharge, pulsed load, rest and charge profile through the model, adds sensor offset and noise, and compares the estimated SoC with the model's true SoC. `fit` reads a CSV with `t_s,current_A,voltage_V`: R0 comes from the instant voltage jump when the pulse ends, R1 from the slow recovery, and C1 from the 63 % recovery time.

## Tests

The BMS logic (`bms_logic.c`) has no hardware dependencies, so it's tested on a PC:

```
make -C firmware/test
```

The tests cover OCV lookup, coulomb counting, OCV correction after rest, each protection limit and its hysteresis, overcurrent retry, state transitions, balancing start/stop, and the UART frame and checksum.

## Building (Keil µVision)

1. Create a TM4C123GH6PM project with Keil's `startup_TM4C123.s`.
2. Add `firmware/src/*.c`.
3. Include the TivaWare root, link `driverlib/rvmdk/driverlib.lib`.
4. Defines: `PART_TM4C123GH6PM`, `TARGET_IS_TM4C123_RB1`.
5. Enable C99 mode and the FPU in the target options (the NTC calculation uses `logf`).

## Calibration

- `k_tap_gain[]` in `hal.c`: measure each tap with a DMM and adjust the divider ratio.
- Current zero is automatic at boot. Check the gain with a known load.
- The NTC constants are for a 10k B3950 part.
