#pragma once

#include <cstdint>
#include "main.h"

struct imudata {
  float  gyro[3];
  float  accel[3];
  float  magno[3];
};

class icm20948{
    public:

    icm20948(I2CHandleTypeDef* i2c_handle);
    bool init();
    bool readall(imudata& data);



    private:

    I2CHandleTypeDef* i2c_;
    bool selectbank(uint8_t bank);
    bool readreg(uint8_t reg,uint8_t* buffer,uint8_t length);
    bool writereg(uint8_t reg,uint8_t value);
    bool readaccelGyro(imudata& data);
};