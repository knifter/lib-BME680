#ifndef __BME680_H
#define __BME680_H

#include <Arduino.h>
#include <TwoWireDevice.h>

// CONFIG
#define BME680_ADDRESS_DEFAULT      (0x76)
#define BME680_ADDRESS_ALT          (0x77)

#define BME680_CHIPID               (0x61)
#define BME680_VARIANT_GAS_LOW      (0x00)		// BME680
#define BME680_VARIANT_GAS_HIGH     (0x01)		// BME688: same chip id, different gas readout: not supported

/**************************************************************************/
/*!
    @brief  Class that stores state and functions for interacting with BME680 T/RH/P/gas sensor chips
*/
/**************************************************************************/
class BME680 : public TwoWireDevice
{
	public:
		//constructors
		BME680(TwoWire& wire, const uint8_t addr = BME680_ADDRESS_DEFAULT) : TwoWireDevice(wire, addr) {};
		BME680(const uint8_t addr = BME680_ADDRESS_DEFAULT) : TwoWireDevice(addr) {};
		~BME680() {};

		bool begin(uint8_t address = 0);
		void reset();

		typedef struct
		{
			int error;
			time_t time;
			float temperature;		// [C]
			float humidity;			// [%RH]
			float pressure;			// [Pa]
			float gas_resistance;	// [Ohm], NaN if gas is disabled or the gas measurement was not valid
		} measurement_t;
		measurement_t measurement;

		enum class Oversampling_t : uint8_t
		{
			SKIP 		= 0b000,	// channel disabled, value will be NaN
			X1 			= 0b001,
			X2 			= 0b010,
			X4 			= 0b011,
			X8 			= 0b100,
			X16 		= 0b101
		};

		// IIR filter coefficient, datasheet 5.3.2.4 (temperature and pressure only)
		enum class Filter_t : uint8_t
		{
			OFF 		= 0b000,
			SIZE_1 		= 0b001,
			SIZE_3 		= 0b010,
			SIZE_7 		= 0b011,
			SIZE_15 	= 0b100,
			SIZE_31 	= 0b101,
			SIZE_63 	= 0b110,
			SIZE_127 	= 0b111
		};

		void setOversampling(Oversampling_t temperature, Oversampling_t pressure, Oversampling_t humidity);
		void setFilter(Filter_t filter);

		// Gas sensor: heater set-point 0 (datasheet 3.3.5). The heater runs after the T/P/H conversion,
		// for duration_ms (1..4032), at target_c (200..400 C typ.). Heats the chip: affects T and RH!
		// The heater resistance is computed using the last measured temperature as ambient (25 C before the first).
		void setGasHeater(uint16_t target_c, uint16_t duration_ms);
		void disableGas();

		// Blocking: start a conversion, wait for it and read the result
		measurement_t *newMeasurement();

		// Non-blocking building blocks: startMeasurement(), then readMeasurement() after measurementTime()
		bool startMeasurement();				// trigger a single (forced mode) conversion
		measurement_t *readMeasurement();		// read + compensate the data registers, no waiting
		uint32_t measurementTime();				// max conversion time [ms] for the current settings, incl. heater
		bool isMeasuring();						// status: conversion running

	protected:
		typedef enum : uint8_t
		{
			REG_RES_HEAT_VAL	= 0x00,		// 0x00..0x04: res_heat_val, res_heat_range, range_sw_err
			REG_MEAS_STATUS		= 0x1D,		// 0x1D..0x2B: status, press[3], temp[3], hum[2], gas_r[2]
			REG_IDAC_HEAT_0		= 0x50,
			REG_RES_HEAT_0		= 0x5A,
			REG_GAS_WAIT_0		= 0x64,
			REG_CTRL_GAS_0		= 0x70,
			REG_CTRL_GAS_1		= 0x71,
			REG_CTRL_HUM		= 0x72,
			REG_CTRL_MEAS		= 0x74,
			REG_CONFIG			= 0x75,
			REG_COEFF1			= 0x8A,		// 0x8A..0xA0
			REG_CHIPID			= 0xD0,
			REG_RESET			= 0xE0,
			REG_COEFF2			= 0xE1,		// 0xE1..0xEE
			REG_VARIANT_ID		= 0xF0
		} register_addr_t;

		enum class Mode_t : uint8_t
		{
			SLEEP 		= 0b00,
			FORCED 		= 0b01
		};

		// Register images: access fields by name, or the whole register through .reg
		// Bitfields are allocated LSB-first (GCC, little-endian), so declare them from bit 0 upwards.

		// Register 0x74 "ctrl_meas": <osrs_t:3><osrs_p:3><mode:2>, datasheet 5.3.1.3 / 5.3.2
		union ctrl_meas_t
		{
			struct
			{
				Mode_t mode : 2;
				Oversampling_t osrs_p : 3;
				Oversampling_t osrs_t : 3;
			};
			uint8_t reg;
		};
		static_assert(sizeof(ctrl_meas_t) == 1, "ctrl_meas_t must be 1 byte");

		// Register 0x75 "config": <res:3><filter:3><res:1><spi_3w_en:1>, datasheet 5.3.1.2 / 5.3.2.4
		union config_t
		{
			struct
			{
				uint8_t spi_3w_en : 1;		// 3-wire SPI, not used on I2C
				uint8_t : 1;				// reserved
				Filter_t filter : 3;
				uint8_t : 3;				// reserved
			};
			uint8_t reg;
		};
		static_assert(sizeof(config_t) == 1, "config_t must be 1 byte");

		// Register 0x71 "ctrl_gas_1": <res:3><run_gas:1><nb_conv:4>, datasheet 5.3.3.5 / 5.3.3.6
		union ctrl_gas_1_t
		{
			struct
			{
				uint8_t nb_conv : 4;		// heater set-point index 0..9
				uint8_t run_gas : 1;
				uint8_t : 3;				// reserved
			};
			uint8_t reg;
		};
		static_assert(sizeof(ctrl_gas_1_t) == 1, "ctrl_gas_1_t must be 1 byte");

		static constexpr uint8_t RESET_WORD			= 0xB6;
		static constexpr uint8_t STATUS_NEW_DATA	= 0x80;		// meas_status_0 bit 7
		static constexpr uint8_t STATUS_MEASURING	= 0x20;		// meas_status_0 bit 5
		static constexpr uint8_t GAS_VALID			= 0x20;		// gas_r_lsb bit 5
		static constexpr uint8_t GAS_HEAT_STAB		= 0x10;		// gas_r_lsb bit 4

		// Factory calibration data, datasheet tables 11..15
		typedef struct
		{
			uint16_t T1;
			int16_t  T2;
			int8_t   T3;
			uint16_t P1;
			int16_t  P2;
			int8_t   P3;
			int16_t  P4, P5;
			int8_t   P6, P7;
			int16_t  P8, P9;
			uint8_t  P10;
			uint16_t H1, H2;
			int8_t   H3, H4, H5;
			uint8_t  H6;
			int8_t   H7;
			int8_t   G1;
			int16_t  G2;
			int8_t   G3;
			uint8_t  res_heat_range;
			int8_t   res_heat_val;
			int8_t   range_sw_err;
		} calib_t;
		calib_t _calib;

		// Methods
		bool read_calibration();
		void write_config();
		uint32_t measurement_time_us();
		uint8_t calc_res_heat(uint16_t target_c);
		static uint8_t calc_gas_wait(uint16_t duration_ms);

		int32_t compensate_T(int32_t temp_adc);			// sets _t_fine
		int32_t compensate_P(int32_t press_adc);
		int32_t compensate_H(int32_t hum_adc, int32_t temp_comp);
		uint32_t compensate_gas(uint16_t gas_adc, uint8_t gas_range);

		// Other member variables
		int32_t _t_fine = 0;
		int8_t _amb_temp = 25;							// [C] for the heater calculation
		ctrl_meas_t _ctrl_meas = {{ Mode_t::SLEEP, Oversampling_t::X1, Oversampling_t::X1 }};
		config_t _config = {{ 0, Filter_t::OFF }};
		Oversampling_t _osrs_h = Oversampling_t::X1;	// ctrl_hum register: only osrs_h used
		bool _gas_enabled = false;
		uint16_t _heater_c = 320;
		uint16_t _heater_ms = 150;

	private:
		BME680(const BME680&);
		BME680& operator=(const BME680&);
};

#endif //__BME680_H
