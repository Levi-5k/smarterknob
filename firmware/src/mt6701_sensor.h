#pragma once

#include <SimpleFOC.h>
#include "driver/spi_master.h"

struct MT6701Error {
    bool error;
    uint8_t received_crc;
    uint8_t calculated_crc;
};

class MT6701Sensor : public Sensor {
    public:
        MT6701Sensor();

        // initialize the sensor hardware
        #if MT6701_I2C
        void init(void (*onFault)());
        #else
        void init();
        #endif

        // Get current shaft angle from the sensor hardware, and 
        // return it as a float in radians, in the range 0 to 2PI.
        //  - This method is pure virtual and must be implemented in subclasses.
        //    Calling this method directly does not update the base-class internal fields.
        //    Use update() when calling from outside code.
        float getSensorAngle();

        MT6701Error getAndClearError();
    private:

        #if MT6701_I2C
        void (*on_fault_)() = nullptr;
        #else
        spi_device_handle_t spi_device_;
        spi_transaction_t spi_transaction_ = {};
        #endif

        float x_ = 1.0f;
        float y_ = 0.0f;
        bool initialized_ = false;
        uint32_t last_update_ = 0;

        MT6701Error error_ = {};
};
