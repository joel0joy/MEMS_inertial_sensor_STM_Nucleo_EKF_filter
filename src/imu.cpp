#include "imu.hpp"

// ICM-20948 Hardware Constants (from TDK InvenSense datasheet)
static constexpr uint16_t ICM_ADDR         = (0x69 << 1); // Adafruit 7-bit addr 0x69 shifted for STM32 HAL
static constexpr uint8_t  REG_BANK_SEL     = 0x7F;        // Drawer selector register
static constexpr uint8_t  REG_WHO_AM_I     = 0x00;        // Factory ID register (Bank 0)
static constexpr uint8_t  WHO_AM_I_VAL     = 0xEA;        // Expected ID reply (234 decimal)
static constexpr uint8_t  REG_PWR_MGMT_1   = 0x06;        // Sleep/Clock register (Bank 0)
static constexpr uint8_t  REG_ACCEL_XOUT_H = 0x2D;        // Start of 12 contiguous Accel+Gyro bytes

// Conversion factors for chip power-on defaults (±2g and ±250 dps)
static constexpr float ACCEL_TO_MS2  = 9.80665f / 16384.0f;
static constexpr float GYRO_TO_RADS  = (3.14159265f / 180.0f) / 131.0f;


icm20948::icm20948(I2C_HandleTypeDef* i2c_handle) : i2c_(i2c_handle) {}


bool icm20948::selectBank(uint8_t bank) {
    uint8_t val = static_cast<uint8_t>(bank << 4); // Datasheet puts bank number in bits [5:4]
    return writeReg(REG_BANK_SEL, val);
}


bool icm20948::writeReg(uint8_t reg, uint8_t value) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
        i2c_, ICM_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, 100
    );
    return (status == HAL_OK);
}

// -------------------------------------------------------------------------
// CALLED BY:  imu.cpp -> init() (length=1), readAccelGyro() (length=12)
// DATA IN:    'reg' = starting register; 'buffer' = address of empty byte array in caller;
//             'length' = how many bytes to pull from the chip
// DATA OUT:   STM32 HAL fills the caller's array directly through pointer 'buffer'
// -------------------------------------------------------------------------
bool icm20948::readRegs(uint8_t reg, uint8_t* buffer, uint16_t length) {
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        i2c_, ICM_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buffer, length, 100
    );
    return (status == HAL_OK);
}


bool icm20948::init() {
    if (!selectBank(0)) return false;

    uint8_t who_am_i = 0;
    // Passes address of local 'who_am_i' -> readRegs fills it with 1 byte from reg 0x00
    if (!readRegs(REG_WHO_AM_I, &who_am_i, 1)) return false;
    if (who_am_i != WHO_AM_I_VAL) return false; // Wiring or address mismatch!

    // Write 0x01 to PWR_MGMT_1: clears SLEEP bit and selects best internal clock
    if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;
    HAL_Delay(50); // Give IMU oscillators 50 ms to stabilize

    return true;
}


bool icm20948::readAccelGyro(ImuData& data) {
    uint8_t raw[12]; 

    if (!readRegs(REG_ACCEL_XOUT_H, raw, 12)) return false;

    int16_t ax = static_cast<int16_t>((raw[0]  << 8) | raw[1]);
    int16_t ay = static_cast<int16_t>((raw[2]  << 8) | raw[3]);
    int16_t az = static_cast<int16_t>((raw[4]  << 8) | raw[5]);

    int16_t gx = static_cast<int16_t>((raw[6]  << 8) | raw[7]);
    int16_t gy = static_cast<int16_t>((raw[8]  << 8) | raw[9]);
    int16_t gz = static_cast<int16_t>((raw[10] << 8) | raw[11]);

    data.accel[0] = ax * ACCEL_TO_MS2;
    data.accel[1] = ay * ACCEL_TO_MS2;
    data.accel[2] = az * ACCEL_TO_MS2;

    data.gyro[0]  = gx * GYRO_TO_RADS;
    data.gyro[1]  = gy * GYRO_TO_RADS;
    data.gyro[2]  = gz * GYRO_TO_RADS;

    return true;
}


bool ICM20948::readAll(ImuData& data) {
    if (!readAccelGyro(data)) return false;

    // Magnetometer (AK09916) read plugs in here during Gate 3.2
    data.mag[0] = 0.0f;
    data.mag[1] = 0.0f;
    data.mag[2] = 0.0f;
    return true;
}
