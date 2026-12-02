#include "BME680.h"

// #define DEBUG
// #define TOOLS_LOG_DEBUG
// #include "tools-log.h"

// Section numbers refer to the BME680 datasheet BST-BME680-DS001-09, revision 1.9 (February 2024)

// Number of ADC cycles for an oversampling setting, 0 = skipped
static inline uint32_t os_cycles(BME680::Oversampling_t os)
{
	uint8_t v = static_cast<uint8_t>(os);
	return v ? (1UL << (v - 1)) : 0;
};

bool BME680::begin(uint8_t address)
{
	if(!TwoWireDevice::begin(address))
	{
		// ERROR("TwoWireDevice.begin() failed.");
		return false;
	};

	uint8_t chip_id = readreg8(REG_CHIPID);
	if(last_error())
		return false;
	if(chip_id != BME680_CHIPID)
	{
		// ERROR("Unknown chip id 0x%02x, expected BME680 (0x%02x)", chip_id, BME680_CHIPID);
		return false;
	};

	reset();
	// Bosch BME68x API waits 10 ms after a soft reset (datasheet: start-up time 2 ms)
	delay(10);

	// BME680 and BME688 share chip id 0x61, the variant id register (BME68x API) tells them apart
	uint8_t variant = readreg8(REG_VARIANT_ID);
	if(last_error())
		return false;
	if(variant != BME680_VARIANT_GAS_LOW)
	{
		// ERROR("Variant id 0x%02x: not a BME680, looks like it is a BME688", variant);
		return false;
	};

	if(!read_calibration())
		return false;

	write_config();

	return last_error() == 0;
};

void BME680::reset()
{
	writereg8(REG_RESET, RESET_WORD);
};

void BME680::setOversampling(Oversampling_t temperature, Oversampling_t pressure, Oversampling_t humidity)
{
	_ctrl_meas.osrs_t = temperature;
	_ctrl_meas.osrs_p = pressure;
	_osrs_h = humidity;
	write_config();
};

void BME680::setFilter(Filter_t filter)
{
	_config.filter = filter;
	write_config();
};

void BME680::setGasHeater(uint16_t target_c, uint16_t duration_ms)
{
	_heater_c = (target_c > 400) ? 400 : target_c;
	_heater_ms = duration_ms;
	_gas_enabled = true;
	write_config();
};

void BME680::disableGas()
{
	_gas_enabled = false;
	write_config();
};

BME680::measurement_t *BME680::newMeasurement()
{
	if(!startMeasurement())
	{
		measurement.temperature = NAN;
		measurement.humidity = NAN;
		measurement.pressure = NAN;
		measurement.gas_resistance = NAN;
		measurement.error = 1;
		return &measurement;
	};

	// Wait for the maximum conversion time, then poll for completion
	uint32_t t_ms = measurementTime();
	delay(t_ms);
	uint32_t start = millis();
	while(isMeasuring())
	{
		if(millis() - start > t_ms + 10)
			break;	// readMeasurement() will report the error (2)
		delay(1);
	};

	return readMeasurement();
};

bool BME680::startMeasurement()
{
	// Single forced-mode TPHG cycle, chip returns to sleep afterwards (datasheet 3.1)
	ctrl_meas_t ctrl_meas = _ctrl_meas;
	ctrl_meas.mode = Mode_t::FORCED;
	writereg8(REG_CTRL_MEAS, ctrl_meas.reg);
	return last_error() == 0;
};

BME680::measurement_t *BME680::readMeasurement()
{
	// in error cases let these be NaN
	measurement.temperature = NAN;
	measurement.humidity = NAN;
	measurement.pressure = NAN;
	measurement.gas_resistance = NAN;

	// Burst read status + all data registers so they belong to the same measurement (datasheet 5.3.4 shadowing)
	// 0x1D status, 0x1E -, 0x1F..0x21 press, 0x22..0x24 temp, 0x25..0x26 hum, 0x27..0x29 -, 0x2A..0x2B gas_r
	uint8_t buf[15];
	readreg(REG_MEAS_STATUS, buf, 15);
	if(last_error())
	{
		// ERROR("I2C Read error: %d/%s", last_error(), last_error_text());
		measurement.error = 1;
		return &measurement;
	};
	// DBG("BUF [%02x .. %02x]", buf[0], buf[14]);

	// Status, datasheet 5.3.5
	if(buf[0] & STATUS_MEASURING)
	{
		measurement.error = 2;
		return &measurement;
	};
	if(!(buf[0] & STATUS_NEW_DATA))
	{
		measurement.error = 3;
		return &measurement;
	};

	int32_t press_adc = ((uint32_t) buf[2] << 12) | ((uint32_t) buf[3] << 4) | (buf[4] >> 4);
	int32_t temp_adc  = ((uint32_t) buf[5] << 12) | ((uint32_t) buf[6] << 4) | (buf[7] >> 4);
	int32_t hum_adc   = ((uint32_t) buf[8] << 8) | buf[9];
	uint16_t gas_adc  = ((uint16_t) buf[13] << 2) | (buf[14] >> 6);
	uint8_t gas_range = buf[14] & 0x0F;

	// Temperature is needed for compensation of P and H (_t_fine)
	if(temp_adc == 0x80000)
	{
		measurement.error = 3;
		return &measurement;
	};
	int32_t temp_comp = compensate_T(temp_adc);
	measurement.temperature = temp_comp / 100.0f;

	// remember as ambient temperature for the next heater calculation
	int32_t amb = temp_comp / 100;
	_amb_temp = (amb > 127) ? 127 : (amb < -128) ? -128 : amb;

	if(press_adc != 0x80000)
		measurement.pressure = compensate_P(press_adc);

	if(hum_adc != 0x8000)
		measurement.humidity = compensate_H(hum_adc, temp_comp) / 1000.0f;

	// Gas is only valid if a real gas conversion was done and the heater reached its target (datasheet 3.4)
	if(_gas_enabled && (buf[14] & GAS_VALID) && (buf[14] & GAS_HEAT_STAB))
		measurement.gas_resistance = compensate_gas(gas_adc, gas_range);

	measurement.time = millis();
	measurement.error = 0;

	return &measurement;
};

uint32_t BME680::measurementTime()
{
	uint32_t t_ms = (measurement_time_us() + 999) / 1000;
	if(_gas_enabled)
		t_ms += _heater_ms;
	return t_ms;
};

bool BME680::isMeasuring()
{
	uint8_t status = readreg8(REG_MEAS_STATUS);
	if(last_error())
		return false;
	return status & STATUS_MEASURING;
};


//**** PROTECTED ******************************************************************************************//
bool BME680::read_calibration()
{
	uint8_t c1[23], c2[14], c3[5];

	// Calibration register blocks as in the Bosch BME68x API, mapping per datasheet tables 11..15
	readreg(REG_COEFF1, c1, 23);		// 0x8A..0xA0
	if(last_error())
		return false;
	readreg(REG_COEFF2, c2, 14);		// 0xE1..0xEE
	if(last_error())
		return false;
	readreg(REG_RES_HEAT_VAL, c3, 5);	// 0x00..0x04
	if(last_error())
		return false;

	// Temperature, table 11
	_calib.T1 = (uint16_t) (c2[9] << 8 | c2[8]);		// 0xEA / 0xE9
	_calib.T2 = (int16_t)  (c1[1] << 8 | c1[0]);		// 0x8B / 0x8A
	_calib.T3 = (int8_t)   c1[2];						// 0x8C

	// Pressure, table 12
	_calib.P1  = (uint16_t) (c1[5] << 8 | c1[4]);		// 0x8F / 0x8E
	_calib.P2  = (int16_t)  (c1[7] << 8 | c1[6]);		// 0x91 / 0x90
	_calib.P3  = (int8_t)   c1[8];						// 0x92
	_calib.P4  = (int16_t)  (c1[11] << 8 | c1[10]);	// 0x95 / 0x94
	_calib.P5  = (int16_t)  (c1[13] << 8 | c1[12]);	// 0x97 / 0x96
	_calib.P7  = (int8_t)   c1[14];						// 0x98
	_calib.P6  = (int8_t)   c1[15];						// 0x99
	_calib.P8  = (int16_t)  (c1[19] << 8 | c1[18]);	// 0x9D / 0x9C
	_calib.P9  = (int16_t)  (c1[21] << 8 | c1[20]);	// 0x9F / 0x9E
	_calib.P10 = c1[22];								// 0xA0

	// Humidity, table 13: H1/H2 are 12-bit values sharing register 0xE2
	_calib.H1 = (uint16_t) ((c2[2] << 4) | (c2[1] & 0x0F));	// 0xE3 / 0xE2<3:0>
	_calib.H2 = (uint16_t) ((c2[0] << 4) | (c2[1] >> 4));		// 0xE1 / 0xE2<7:4>
	_calib.H3 = (int8_t)  c2[3];						// 0xE4
	_calib.H4 = (int8_t)  c2[4];						// 0xE5
	_calib.H5 = (int8_t)  c2[5];						// 0xE6
	_calib.H6 = c2[6];									// 0xE7
	_calib.H7 = (int8_t)  c2[7];						// 0xE8

	// Gas heater, table 14
	_calib.G1 = (int8_t)  c2[12];						// 0xED
	_calib.G2 = (int16_t) (c2[11] << 8 | c2[10]);		// 0xEC / 0xEB
	_calib.G3 = (int8_t)  c2[13];						// 0xEE
	_calib.res_heat_val   = (int8_t) c3[0];				// 0x00
	_calib.res_heat_range = (c3[2] & 0x30) >> 4;		// 0x02<5:4>

	// Gas resistance, table 15: range switching error, signed 4 bit in 0x04<7:4>
	_calib.range_sw_err = ((int8_t) (c3[4] & 0xF0)) / 16;

	return true;
};

void BME680::write_config()
{
	// Control register writes are ignored while a measurement is running (datasheet 3.1): call setters
	// only when idle. All registers are written in sleep mode, ctrl_meas last.
	writereg8(REG_CTRL_MEAS, 0x00);

	// ctrl_hum must be written before ctrl_meas (datasheet 3.2.1)
	writereg8(REG_CTRL_HUM, static_cast<uint8_t>(_osrs_h));

	writereg8(REG_CONFIG, _config.reg);

	ctrl_gas_1_t ctrl_gas_1 = {};
	if(_gas_enabled)
	{
		// Heater set-point 0 (datasheet 3.2.1 steps 4..7)
		writereg8(REG_RES_HEAT_0, calc_res_heat(_heater_c));
		writereg8(REG_GAS_WAIT_0, calc_gas_wait(_heater_ms));
		ctrl_gas_1.nb_conv = 0;
		ctrl_gas_1.run_gas = 1;
		writereg8(REG_CTRL_GAS_0, 0x00);		// heat_off = 0
	}else{
		writereg8(REG_CTRL_GAS_0, 0x08);		// heat_off = 1 (datasheet 5.3.3.4)
	};
	writereg8(REG_CTRL_GAS_1, ctrl_gas_1.reg);

	// Stay asleep: startMeasurement() triggers a forced conversion
	ctrl_meas_t ctrl_meas = _ctrl_meas;
	ctrl_meas.mode = Mode_t::SLEEP;
	writereg8(REG_CTRL_MEAS, ctrl_meas.reg);
};

// Maximum T/P/H conversion time (excluding the heater), from the Bosch BME68x API bme68x_get_meas_dur()
// The datasheet does not specify this.
uint32_t BME680::measurement_time_us()
{
	uint32_t cycles = os_cycles(_ctrl_meas.osrs_t) + os_cycles(_ctrl_meas.osrs_p) + os_cycles(_osrs_h);

	uint32_t t = cycles * 1963;		// TPH measurement duration
	t += 477 * 4;					// TPH switching duration
	t += 477 * 5;					// gas measurement duration
	t += 1000;						// wake up duration
	return t;
};

// Heater resistance register code for a target temperature, datasheet 3.3.5 (floating point version).
// Note: the datasheet's integer version scales the ambient temperature term differently from the floating
// point version (as does the BME68x API's integer version); the floating point version is used here.
uint8_t BME680::calc_res_heat(uint16_t target_c)
{
	if(target_c > 400)
		target_c = 400;

	double var1 = ((double) _calib.G1 / 16.0) + 49.0;
	double var2 = (((double) _calib.G2 / 32768.0) * 0.0005) + 0.00235;
	double var3 = (double) _calib.G3 / 1024.0;
	double var4 = var1 * (1.0 + (var2 * (double) target_c));
	double var5 = var4 + (var3 * (double) _amb_temp);
	return (uint8_t) (3.4 * ((var5 * (4.0 / (4.0 + (double) _calib.res_heat_range)) *
		(1.0 / (1.0 + ((double) _calib.res_heat_val * 0.002)))) - 25));
};

// gas_wait_x register code: <factor:2><value:6>, duration = value * 4^factor ms (datasheet 5.3.3.3),
// encoding as in the Bosch BME68x API calc_gas_wait()
uint8_t BME680::calc_gas_wait(uint16_t duration_ms)
{
	if(duration_ms >= 0xFC0)
		return 0xFF;		// max duration

	uint8_t factor = 0;
	while(duration_ms > 0x3F)
	{
		duration_ms = duration_ms / 4;
		factor += 1;
	};
	return (uint8_t) (duration_ms + (factor * 64));
};

// Compensation formulas: integer versions from the datasheet, keep the shifts as-is: >> on negative values
// (arithmetic shift, rounds down) gives different results than / (rounds towards zero).

// Returns temperature in 0.01 DegC, e.g. 5123 = 51.23 C. Sets _t_fine for P/H compensation. Datasheet 3.3.1
int32_t BME680::compensate_T(int32_t temp_adc)
{
	int32_t var1, var2, var3;

	var1 = ((int32_t) temp_adc >> 3) - ((int32_t) _calib.T1 << 1);
	var2 = (var1 * (int32_t) _calib.T2) >> 11;
	var3 = ((((var1 >> 1) * (var1 >> 1)) >> 12) * ((int32_t) _calib.T3 << 4)) >> 14;
	_t_fine = var2 + var3;

	return ((_t_fine * 5) + 128) >> 8;
};

// Returns pressure in Pa. Datasheet 3.3.2, with signed 32 bit press_comp as in the BME68x API
int32_t BME680::compensate_P(int32_t press_adc)
{
	int32_t var1, var2, var3, press_comp;

	var1 = ((int32_t) _t_fine >> 1) - 64000;
	var2 = ((((var1 >> 2) * (var1 >> 2)) >> 11) * (int32_t) _calib.P6) >> 2;
	var2 = var2 + ((var1 * (int32_t) _calib.P5) << 1);
	var2 = (var2 >> 2) + ((int32_t) _calib.P4 << 16);
	var1 = (((((var1 >> 2) * (var1 >> 2)) >> 13) * ((int32_t) _calib.P3 << 5)) >> 3) + (((int32_t) _calib.P2 * var1) >> 1);
	var1 = var1 >> 18;
	var1 = ((32768 + var1) * (int32_t) _calib.P1) >> 15;
	if(var1 == 0)
		return 0; // avoid exception caused by division by zero

	press_comp = 1048576 - press_adc;
	press_comp = (int32_t) ((press_comp - (var2 >> 12)) * ((uint32_t) 3125));
	if(press_comp >= (1 << 30))
		press_comp = ((press_comp / var1) << 1);
	else
		press_comp = ((press_comp << 1) / var1);
	var1 = ((int32_t) _calib.P9 * (int32_t) (((press_comp >> 3) * (press_comp >> 3)) >> 13)) >> 12;
	var2 = ((int32_t) (press_comp >> 2) * (int32_t) _calib.P8) >> 13;
	var3 = ((int32_t) (press_comp >> 8) * (int32_t) (press_comp >> 8) * (int32_t) (press_comp >> 8) * (int32_t) _calib.P10) >> 17;
	press_comp = (int32_t) (press_comp) + ((var1 + var2 + var3 + ((int32_t) _calib.P7 << 7)) >> 4);

	return press_comp;
};

// Returns humidity in 0.001 %RH, e.g. 46333 = 46.333 %RH. temp_comp in 0.01 DegC. Datasheet 3.3.3
int32_t BME680::compensate_H(int32_t hum_adc, int32_t temp_comp)
{
	int32_t temp_scaled, var1, var2, var3, var4, var5, var6, hum_comp;

	temp_scaled = (int32_t) temp_comp;
	var1 = (int32_t) hum_adc - (int32_t) ((int32_t) _calib.H1 << 4) -
		(((temp_scaled * (int32_t) _calib.H3) / ((int32_t) 100)) >> 1);
	var2 = ((int32_t) _calib.H2 * (((temp_scaled * (int32_t) _calib.H4) / ((int32_t) 100)) +
		(((temp_scaled * ((temp_scaled * (int32_t) _calib.H5) / ((int32_t) 100))) >> 6) / ((int32_t) 100)) +
		((int32_t) (1 << 14)))) >> 10;
	var3 = var1 * var2;
	var4 = (((int32_t) _calib.H6 << 7) + ((temp_scaled * (int32_t) _calib.H7) / ((int32_t) 100))) >> 4;
	var5 = ((var3 >> 14) * (var3 >> 14)) >> 10;
	var6 = (var4 * var5) >> 1;
	hum_comp = (((var3 + var6) >> 10) * ((int32_t) 1000)) >> 12;

	// limit to 0..100 %RH (as the BME68x API does)
	if(hum_comp > 100000)
		hum_comp = 100000;
	else if(hum_comp < 0)
		hum_comp = 0;

	return hum_comp;
};

// Returns gas sensor resistance in Ohm. Datasheet 3.4.1 (integer version), constants from table 16
uint32_t BME680::compensate_gas(uint16_t gas_adc, uint8_t gas_range)
{
	static const uint32_t const_array1_int[16] = {
		2147483647UL, 2147483647UL, 2147483647UL, 2147483647UL, 2147483647UL, 2126008810UL, 2147483647UL, 2130303777UL,
		2147483647UL, 2147483647UL, 2143188679UL, 2136746228UL, 2147483647UL, 2126008810UL, 2147483647UL, 2147483647UL
	};
	static const uint32_t const_array2_int[16] = {
		4096000000UL, 2048000000UL, 1024000000UL, 512000000UL, 255744255UL, 127110228UL, 64000000UL, 32258064UL,
		16016016UL, 8000000UL, 4000000UL, 2000000UL, 1000000UL, 500000UL, 250000UL, 125000UL
	};

	int64_t var1 = (int64_t) (((1340 + (5 * (int64_t) _calib.range_sw_err)) * ((int64_t) const_array1_int[gas_range])) >> 16);
	int64_t var2 = (int64_t) ((int64_t) gas_adc << 15) - (int64_t) (1 << 24) + var1;
	if(var2 == 0)
		return 0;
	return (uint32_t) ((((int64_t) (const_array2_int[gas_range] * (int64_t) var1) >> 9) + (var2 >> 1)) / var2);
};
