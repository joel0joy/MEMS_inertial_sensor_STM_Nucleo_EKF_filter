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

// -------------------------------------------------------------------------
// CONSTRUCTOR
// CALLED BY:  app.cpp -> ICM20948 imu(&hi2c1);
// DATA IN:    i2c_handle receives the memory address of 'hi2c1' (created in main.c)
// DATA OUT:   Saves that address into private member 'i2c_' so all functions below can use it
// -------------------------------------------------------------------------
icm20948::icm20948(I2C_HandleTypeDef* i2c_handle) : i2c_(i2c_handle) {}

// -------------------------------------------------------------------------
// CALLED BY:  imu.cpp -> init() and readAccelGyro()
// DATA IN:    'bank' (0, 1, 2, or 3) passed by value (a simple copy)
// DATA OUT:   Writes (bank << 4) to register 0x7F on the chip; returns true if chip acknowledged
// -------------------------------------------------------------------------
bool icm20948::selectBank(uint8_t bank) {
    uint8_t val = static_cast<uint8_t>(bank << 4); // Datasheet puts bank number in bits [5:4]
    return writeReg(REG_BANK_SEL, val);
}

// -------------------------------------------------------------------------
// CALLED BY:  imu.cpp -> selectBank(), init()
// DATA IN:    'reg' = register address on IMU; 'value' = 1 byte to write there
// DATA OUT:   Pushes 'value' over I2C wires using saved 'i2c_' (&hi2c1) -> returns true/false
// -------------------------------------------------------------------------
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

// -------------------------------------------------------------------------
// CALLED BY:  app.cpp -> if (!imu.init()) { ... }
// DATA IN:    None (uses saved 'i2c_' internally)
// DATA OUT:   Returns true to app.cpp ONLY if IMU replied 0xEA and woke up cleanly
// -------------------------------------------------------------------------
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

// -------------------------------------------------------------------------
// CALLED BY:  imu.cpp -> readAll(data)
// DATA IN:    'data' is a REFERENCE (&) to app.cpp's original 'raw_data' box
// DATA OUT:   Fills raw_data.accel[0..2] and raw_data.gyro[0..2] directly in RAM
// -------------------------------------------------------------------------
bool icm20948::readAccelGyro(ImuData& data) {
    uint8_t raw[12]; // Temporary local drawer to catch 12 raw bytes from I2C

    // Ask chip for 12 bytes starting at 0x2D; 'raw' passes the address of raw[0]
    if (!readRegs(REG_ACCEL_XOUT_H, raw, 12)) return false;

    // Stitch pairs of 8-bit bytes into signed 16-bit integers, then convert to SI floats
    int16_t ax = static_cast<int16_t>((raw[0]  << 8) | raw[1]);
    int16_t ay = static_cast<int16_t>((raw[2]  << 8) | raw[3]);
    int16_t az = static_cast<int16_t>((raw[4]  << 8) | raw[5]);

    int16_t gx = static_cast<int16_t>((raw[6]  << 8) | raw[7]);
    int16_t gy = static_cast<int16_t>((raw[8]  << 8) | raw[9]);
    int16_t gz = static_cast<int16_t>((raw[10] << 8) | raw[11]);

    // Write converted values straight into app.cpp's raw_data box
    data.accel[0] = ax * ACCEL_TO_MS2;
    data.accel[1] = ay * ACCEL_TO_MS2;
    data.accel[2] = az * ACCEL_TO_MS2;

    data.gyro[0]  = gx * GYRO_TO_RADS;
    data.gyro[1]  = gy * GYRO_TO_RADS;
    data.gyro[2]  = gz * GYRO_TO_RADS;

    return true;
}

// -------------------------------------------------------------------------
// CALLED BY:  app.cpp -> imu.readAll(raw_data);
// DATA IN:    'data' = reference to app.cpp's 'raw_data' struct
// DATA OUT:   Hands 'data' down to readAccelGyro(); returns true/false back to app.cpp
// -------------------------------------------------------------------------
bool ICM20948::readAll(ImuData& data) {
    if (!readAccelGyro(data)) return false;

    // Magnetometer (AK09916) read plugs in here during Gate 3.2
    data.mag[0] = 0.0f;
    data.mag[1] = 0.0f;
    data.mag[2] = 0.0f;
    return true;
}