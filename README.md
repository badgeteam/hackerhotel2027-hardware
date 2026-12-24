# Hacker Hotel 2027 badge: hardware

KiCad design files for the [Hacker Hotel](https://hackerhotel.nl/) 2027 badge by [Badge.Team](https://badge.team/).

The badge is a starfish-shaped PCB covered in LEDs. A WCH CH643 microcontroller drives them with its built-in LED matrix controller. The board runs from a LiPo battery and charges over USB-C. It also has an infrared transmitter and receiver and four buttons.

## Hardware overview

| Function     | Part                                                       | Notes                                                                 |
| ------------ | ---------------------------------------------------------- | --------------------------------------------------------------------- |
| MCU          | WCH CH643Q (LQFP-64), U1                                   | RISC-V with a built-in LED matrix driver                              |
| LED matrix   | 279 × 0402 LED + 35 × NH-B1515RGBA-GF RGB LED              | 24 rows (`R1`–`R24`) × 16 columns (`C1`–`C16`) = 384 channels, 200 Ω row resistors |
| RGB LEDs     | NH-B1515RGBA-GF (1.5 × 1.5 mm)                             | 7 per arm, 5 arms                                                     |
| USB          | HRO TYPE-C-31-M-12 USB-C receptacle, J1                    | USB 2.0 device, 5k1 CC pull-downs, TPD4E05U06 ESD protection (U2)     |
| Battery      | JST PH 2-pin connector, J2                                 | Single-cell LiPo                                                      |
| Charger      | XT4054 linear charger, U3                                  | 200 mA charge current, set by R35 = 5k1 (I = 1 V / R35 × 1000); `CHRG` goes to the MCU |
| Power path   | JSM2301S P-MOSFET (Q1) + 1N5819WS Schottky diode (D316)    | Selects USB or battery power                                          |
| Infrared     | IR LED (D315) + DY-IRMHF384 receiver (S1)                  | The MCU switches the receiver's power through `IR_RECV_PWR`           |
| Buttons      | 4 × TS-1187A tactile switch, SW1–SW4                       | `BTN1`–`BTN4`                                                         |
| Debug / UART | J3, 1 × 6 pin header, 1.27 mm pitch                         | Not fitted at assembly, see below                                     |

The PCB has 6 layers and is 1.6 mm thick.

### Debug header (J3)

| Pin | Signal    |
| --- | --------- |
| 1   | `UART_RX` |
| 2   | `UART_TX` |
| 3   | `SWIO`    |
| 4   | `SWCK`    |
| 5   | `VCC`     |
| 6   | `GND`     |

The UART signal names are from the MCU's point of view: connect your USB-serial adapter's TX to `UART_RX` and its RX to `UART_TX`.

`SWIO`/`SWCK` is the CH643's two-wire debug interface. Use a WCH-LinkE (or compatible) programmer with it.

## Repository layout

```
hackerhotel2027.kicad_pro   KiCad project
hackerhotel2027.kicad_sch   Schematic
hackerhotel2027.kicad_pcb   PCB layout
sym-lib-table, fp-lib-table Project-local symbol and footprint library tables
library/                    Custom symbols, footprints and 3D models (CH643, LEDs, IR, buttons, connectors, Badge.Team stamp)
design/                     Starfish artwork: outline and silkscreen SVGs
design/ai/                  Python scripts used to place and route the LED matrix, plus their check images
```

## Opening the design

You need **KiCad 10** or newer. Open `hackerhotel2027.kicad_pro`. The project-local library tables point to `library/` through `${KIPRJMOD}`, so nothing else needs to be installed.

## Manufacturing

The board is made and assembled by JLCPCB. Every assembled part has an LCSC part number in the schematic (`LCSC Part` field).

The fabrication files are not kept in this repository. To make them, open the PCB in KiCad and run the [Fabrication Toolkit](https://github.com/bennymeg/Fabrication-Toolkit) plugin. It uses the settings in `fabrication-toolkit-options.json` and writes to `production/`:

- Gerber and drill files (zip)
- BOM
- pick-and-place file
- IPC netlist

The debug header and the parts marked DNP (the optional 10k pull-ups) are not assembled, so they are left out of the BOM and the pick-and-place file.

## LED placement and routing scripts

The scripts in `design/ai/` placed and routed the hundreds of LEDs in the matrix. Most of them talk to a running KiCad instance through its IPC API, using the [`kicad-python`](https://pypi.org/project/kicad-python/) (`kipy`) package. A few also use `shapely`.

```sh
cd design/ai
python -m venv .venv
. .venv/bin/activate
pip install kicad-python shapely
```

To run one:

1. Enable the IPC API server in KiCad's preferences.
2. Open the board in KiCad.
3. Run the script.

Each script changes the open board directly, so commit or back up your work first. The scripts were written for one-off steps while the board was being laid out. They are kept as a record and are not a maintained tool.

## License

Copyright 2027 Stichting Badge.Team
Copyright 2027 Nicolai Electronics

The hardware is licensed under the [CERN Open Hardware Licence Version 2 – Permissive](LICENSE) (CERN-OHL-P-2.0).
