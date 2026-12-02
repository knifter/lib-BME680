#include <Arduino.h>
#include <Wire.h>
#include <BME680.h>

#define PIN_SDA		GPIO_NUM_21
#define PIN_SCL		GPIO_NUM_22

BME680 bme;

void setup()
{
	Serial.begin(115200);
	Serial.println("Start setup()");

    if(!Wire.begin(PIN_SDA, PIN_SCL, 100E3))
    {
        Serial.println("ERROR: Wire.begin()");
        while(1);
    };

    if(!bme.begin())
    {
        Serial.println("ERROR: bme.begin() failed.");
        while(1);
    };

    bme.setOversampling(BME680::Oversampling_t::X2, BME680::Oversampling_t::X1, BME680::Oversampling_t::X4);
    bme.setFilter(BME680::Filter_t::OFF);
    bme.setGasHeater(320, 150);     // 320 C for 150 ms, or bme.disableGas()

    return;
};

void loop()
{
    // Blocking
    BME680::measurement_t *m = bme.newMeasurement();
    if(m->error)
    {
        Serial.printf("Measurement failed! (error %d)\n", m->error);
    }else{
        Serial.printf("T = %0.2f C\t\tRH = %0.2f %%\t\tP = %0.2f hPa\t\tGas = %0.0f Ohm\n",
            m->temperature, m->humidity, m->pressure / 100.0f, m->gas_resistance);
    };
    delay(1000);

    // Non-blocking alternative:
    //   bme.startMeasurement();
    //   ... do other things for at least bme.measurementTime() ms ...
    //   m = bme.readMeasurement();
};
