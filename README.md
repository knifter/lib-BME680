# lib-BME680
Bosch BME680 ESP32/Arduino library

This library uses the TwoWireDevice base class present in lib-TwoWireDevice

`begin()` checks the chip ID (0x61) and the variant ID and fails on anything other than a BME680. The BME688
has the same chip ID but a different gas readout: that is not supported.

# Datasheet
`bst-bme680-ds001.pdf` (in /docs): revision 1.9, February 2024 (BST-BME680-DS001-09). **Reference for this library**, section numbers in the code refer to this one.
  https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bme680-ds001.pdf

# Sensor
* Supply: VDD 1.71V..3.6V, VDDIO 1.2V..3.6V (not 5V tolerant)
* Power Usage sleep / measure (1Hz, T+H+P, x1): 0.15uA / 3.7uA, heater: 9..13 mA while on
* I2C up to 3.4 MHz (High-speed mode), 400kHz Fast mode used by default
* I2C Addresses: 0x76 (SDO=GND) / 0x77 (SDO=VDDIO)
* Operating range: -40..85C, 0..100 %RH, 300..1100 hPa
* Humidity accuracy: +-3 %RH (20..80 %RH, 25C), hysteresis +-1.5 %RH, response time (63%) ~8 s
* Pressure accuracy: +-0.6 hPa absolute (0..65C)
* Temperature accuracy: +-0.5C (25C), +-1.0C (0..65C)
* 8-pin LGA 3.0mm x 3.0mm

Compared to the BME280: pressure is more accurate (+-0.6 vs +-1.0 hPa), temperature and humidity are not
better (T +-1.0C vs +-0.5C over 0..65C, RH hysteresis +-1.5 vs +-1 %RH) and humidity responds much slower
(~8 s vs 1 s). The BME680 has no normal (continuous) mode, only forced.

Note: the temperature reading is mainly meant for compensation, it reads a little high due to self-heating.
The gas heater heats the chip as well: with gas enabled, temperature reads higher and humidity lower.

# Usage
```cpp
BME680 bme;                 // on Wire, address 0x76

Wire.begin(SDA, SCL);
bme.begin();                // or bme.begin(BME680_ADDRESS_ALT)

// optional: defaults are x1 oversampling on all channels, filter off, gas off
bme.setOversampling(BME680::Oversampling_t::X2, BME680::Oversampling_t::X1, BME680::Oversampling_t::X4);
bme.setGasHeater(320, 150);  // 320 C for 150 ms

BME680::measurement_t *m = bme.newMeasurement();
if(!m->error)
    Serial.printf("T=%.2f C RH=%.2f %% P=%.2f hPa Gas=%.0f Ohm\n",
        m->temperature, m->humidity, m->pressure / 100.0f, m->gas_resistance);
```

`newMeasurement()` blocks: it starts a conversion and waits `measurementTime()` (about 11 ms at x1, plus the
heater duration if gas is enabled). For non-blocking use, call `startMeasurement()` and, at least
`measurementTime()` ms later, `readMeasurement()`. E.g. read the previous result and start the next
conversion in one go every sample period.

`measurement_t::error`: 0 = OK, 1 = I2C error, 2 = conversion still running, 3 = channel skipped / no data.
`gas_resistance` is NaN when gas is disabled or the gas conversion was not valid (heater not stable).
The raw gas resistance needs a baseline / algorithm (e.g. Bosch BSEC) to say something about air quality.

## Credits
The compensation formulas (`compensate_T()`, `compensate_P()`, `compensate_H()`, `compensate_gas()`,
`calc_res_heat()`) are taken from the Bosch Sensortec BME680 datasheet (BST-BME680-DS001-09, rev 1.9),
sections 3.3 and 3.4. The conversion time calculation, `gas_wait` encoding, calibration register blocks and
the variant ID check follow the [BME68x Sensor API](https://github.com/boschsensortec/BME68x_SensorAPI)
(BSD-3-Clause).

## Author
This software is written by [Tijs van Roon](https://github.com/knifter). It is free to use under the [MIT License](LICENSE).
