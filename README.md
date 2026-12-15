# AS5311

Arduino library for the AS5311 magnetic linear encoder.

## Description

This library implements a bit-banged Software Serial Interface (SSI) to read the sensor's position and status bits.
It also calculates velocity from position change.
Position is returned in mm, velocity in mm/s.

See the [datasheet](https://look.ams-osram.com/m/27ea8328172c5288/original/AS5311-DS000200.pdf) for more information on the SSI and status bits.

Status bits are used to determine field quality, according to the datasheet.
The quality is accessible via the `fieldQuality()` function of the `AS5311` object.

Large parts of this library were coded using Github Copilot.

## Hardware

SSI needs connections to the `CLK`, `DO` and `CSn` pins of the AS5311.
See the CAD folder for an example breakout board (step file and KiCad project).
Connect these pins to any digital pins of the microcontroller.

A magnetic band or disk with alternating north and south poles is needed.
The poles need to have a width of 1 mm (so 2 mm period).
Search for "1+1 mm magnetic band" for possible products.
