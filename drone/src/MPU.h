#ifndef DRONE_MPU_H_
#define DRONE_MPU_H_
#include <Arduino.h>
#include "Defines.h"
#define USE_SOFT_I2C_MASTER_H_AS_PLAIN_INCLUDE
#include "SoftI2CMaster.h"

#define MPU_ADDRESS 0x68
#define MPU_W_ADDRESS 0xD0
#define MPU_R_ADDRESS 0xD1
#define MPU_SMPDIV_REG 0x19
#define MPU_CONFIG_REG 0x1A
#define MPU_GYRO_CONFIG_REG 0x1B
#define MPU_ACCEL_CONFIG_REG 0x1C
#define MPU_PWR_REG 0x6B
#define MPU_INT_REG 0x3A
#define MPU_DATA_START_REG 0x3B
#define MPU_INT_EN_REG 0x38
#define MPU_ADDR_REG 0x75
#define MPU_FIFO_EN 0x23
#define MPU_FIFO_EN_2 0x24
#define MPU_TRIM_START_REG 0x0D
#if !defined(DRONE_UPDATE_FREQUENCY) || DRONE_UPDATE_FREQUENCY <= 0
#error DRONE_UPDATE_FREQUENCY must be defined
#endif

// Simplistic class for reading MPU6050 accelerometer and gyroscope
// Formed from reading other MPU libraries and the datasheet
class MPUClass {
public:
    uint8_t begin() {
        if (!i2c_init()) return 1;

        // Ensure we can communicate with the device
        if ((readReg(MPU_ADDR_REG) & 0b01111110) != MPU_ADDRESS) return 2;
        // Enable the device and select clock source
        writeReg(MPU_PWR_REG, 0x00);
        // Set sample rate divider to 0, gyro will sample at 1khz (when DLPF is enabled)
        writeReg(MPU_SMPDIV_REG, 0x00);
        // Enable digital low pass filter(DLPF) at 44hz and 42hz for accel and gyro respectively
        writeReg(MPU_CONFIG_REG, 0x03);
        // Disable FIFO buffer
        writeReg(MPU_FIFO_EN, 0x00);
        writeReg(MPU_FIFO_EN_2, 0x00);
        // Enable data ready interrupt
        writeReg(MPU_INT_EN_REG, 0x01);
        if (!selfTest()) return 3;
        // Set gyro rage to +-500 deg/s
        writeReg(MPU_GYRO_CONFIG_REG, 0x08);
        // Set accel rage to +-8g
        writeReg(MPU_ACCEL_CONFIG_REG, 0x10);
        return 0;
    }

    void calibrate() {
        gyroXOffset = 0;
        gyroYOffset = 0;
        gyroZOffset = 0;
        int32_t tmpX = 0;
        int32_t tmpY = 0;
        int32_t tmpZ = 0;

        for (uint16_t i = 0; i < 1000; ++i) {
            readRaw();
            tmpX += rawGyroX;
            tmpY += rawGyroY;
            tmpZ += rawGyroZ;
        }

        gyroXOffset = (int16_t)(tmpX/1000);
        gyroYOffset = (int16_t)(tmpY/1000);
        gyroZOffset = (int16_t)(tmpZ/1000);

        float vecLen = sqrt(pow(rawAccelX, 2) + pow(rawAccelY, 2) + pow(rawAccelZ, 2));
        if (abs(rawAccelY) < vecLen)
            x = asin((float)rawAccelY / vecLen) * radToDeg;

        if (abs(rawAccelX) < vecLen)
            y = asin((float)rawAccelX / vecLen) * radToDeg;

        chX = 0;
        chY = 0;
        chZ = 0;
    }

    inline void read() {
        readRaw();
        //uint32_t start = micros();
        compute();
        //uint32_t end = micros() - start;
        //Serial.println(end);
    }

    // Returns angle of the x axis in deg
    inline float getX() const { return x; }

    // Returns angle of the y axis in deg
    inline float getY() const { return y; }

    // Returns x rotation in deg/s
    inline float getXChange() const { return chX; }

    // Returns y rotation in deg/s
    inline float getYChange() const { return chY; }

    // Returns z rotation in deg/s
    inline float getZChange() const { return chZ; }

private:
    static constexpr float radToDeg = 57.2957795f;
    static constexpr float degToRad = 0.0174533f;

    int16_t rawAccelX;
    int16_t rawAccelY;
    int16_t rawAccelZ;
    int16_t rawGyroX;
    int16_t rawGyroY;
    int16_t rawGyroZ;
    int16_t gyroXOffset;
    int16_t gyroYOffset;
    int16_t gyroZOffset;
    float x;
    float y;
    float chX;
    float chY;
    float chZ;

    inline void readRaw() {
        i2c_start(MPU_W_ADDRESS);
        i2c_write(MPU_DATA_START_REG);
        i2c_rep_start(MPU_R_ADDRESS);

        rawAccelX = i2c_read(false) << 8 | i2c_read(false);
        rawAccelY = i2c_read(false) << 8 | i2c_read(false);
        rawAccelZ = i2c_read(false) << 8 | i2c_read(false);
        // Throw out temperature value
        i2c_read(false);
        i2c_read(false);
        rawGyroX = i2c_read(false) << 8 | i2c_read(false);
        rawGyroY = i2c_read(false) << 8 | i2c_read(false);
        rawGyroZ = i2c_read(false) << 8 | i2c_read(true);
        i2c_stop();

        rawGyroX -= gyroXOffset;
        rawGyroY -= gyroYOffset;
        rawGyroZ -= gyroZOffset;
    }

    inline uint8_t readReg(uint8_t addr) {
        i2c_start(MPU_W_ADDRESS);
        i2c_write(addr);
        i2c_rep_start(MPU_R_ADDRESS);
        uint8_t value = i2c_read(true);
        i2c_stop();
        return value;
    }

    inline void writeReg(uint8_t addr, uint8_t val) {
        i2c_start(MPU_W_ADDRESS);
        i2c_write(addr);
        i2c_write(val);
        i2c_stop();
    }

    inline void compute() {
        // 65.5f taken from gyro datasheet for +-500 deg/s full scale range
        static constexpr float LSB = 65.5f;

        chX = (float)rawGyroX / LSB;
        chY = -(float)rawGyroY / LSB;
        chZ = (float)rawGyroZ / LSB;
        x += chX / DRONE_UPDATE_FREQUENCY;
        y += chY / DRONE_UPDATE_FREQUENCY;

        float yaw = sin((chZ / DRONE_UPDATE_FREQUENCY) * degToRad);
        y += x * yaw;
        x -= y * yaw;
 
        float vecLen = sqrt((float)((int32_t)rawAccelX * rawAccelX + (int32_t)rawAccelY * rawAccelY + (int32_t)rawAccelZ * rawAccelZ));
        if (abs(rawAccelY) < vecLen)
            x = (x * 0.9995f) + (asin((float)rawAccelY / vecLen) * radToDeg * 0.0005f);

        if (abs(rawAccelX) < vecLen)
            y = (y * 0.9995f) + (asin((float)rawAccelX / vecLen) * radToDeg * 0.0005f);
    }

    bool selfTest() {
        uint8_t trimReg[4];
        i2c_start(MPU_W_ADDRESS);
        i2c_write(MPU_TRIM_START_REG);
        i2c_rep_start(MPU_R_ADDRESS);
        trimReg[0] = i2c_read(false);
        trimReg[1] = i2c_read(false);
        trimReg[2] = i2c_read(false);
        trimReg[3] = i2c_read(true);

        float xgTrim = (float)(trimReg[0] & 0x1F);
        float ygTrim = (float)(trimReg[1] & 0x1F);
        float zgTrim = (float)(trimReg[2] & 0x1F);
        float xaTrim = (float)(((trimReg[0] >> 3) & 0x1C) | ((trimReg[3] >> 4) & 0x03));
        float yaTrim = (float)(((trimReg[1] >> 3) & 0x1C) | ((trimReg[3] >> 2) & 0x03));
        float zaTrim = (float)(((trimReg[2] >> 3) & 0x1C) | (trimReg[3] & 0x03));

        if (xgTrim != 0)
            xgTrim = 25 * 131 * pow(1.046, xgTrim - 1);
        if (ygTrim != 0)
            ygTrim = -25 * 131 * pow(1.046, ygTrim - 1);
        if (zgTrim != 0)
            zgTrim = 25 * 131 * pow(1.046, zgTrim - 1);

        if (xaTrim != 0)
            xaTrim = 4096 * 0.34 * pow(0.92/0.34, (xaTrim - 1) / (pow(2, 5) - 2));
        if (yaTrim != 0)
            yaTrim = 4096 * 0.34 * pow(0.92/0.34, (yaTrim - 1) / (pow(2, 5) - 2));
        if (zaTrim != 0)
            zaTrim = 4096 * 0.34 * pow(0.92/0.34, (zaTrim - 1) / (pow(2, 5) - 2));

        for (uint8_t i = 0; i < 16; ++i) {
            if (!testAccel(xaTrim, yaTrim, zaTrim)) return false;
            if (!testGyro(xgTrim, ygTrim, zgTrim)) return false;
        }

        return true;
    }

    bool testAccel(float xTrim, float yTrim, float zTrim) {
        int16_t testX;
        int16_t testY;
        int16_t testZ;
        // Set accel rage to +-8g
        writeReg(MPU_ACCEL_CONFIG_REG, 0x00);
        delay(16);
        readRaw();
        testX = rawAccelX;
        testY = rawAccelY;
        testZ = rawAccelZ;
        // Set accel rage to +-8g and enable self test
        writeReg(MPU_ACCEL_CONFIG_REG, 0xE0);
        delay(16);
        readRaw();

        if (xTrim != 0) {
#if DRONE_SERIAL_DEBUG
            Serial.print("AXT:");
            Serial.println((((float)rawAccelX - testX) - xTrim) / xTrim);
#endif
            if (abs((((float)rawAccelX - testX) - xTrim) / xTrim) > 14) return false; 
        }

        if (yTrim != 0) {
#if DRONE_SERIAL_DEBUG
            Serial.print("AYT:");
            Serial.println((((float)rawAccelY - testY) - yTrim) / yTrim);
#endif
            if (abs((((float)rawAccelY - testY) - yTrim) / yTrim) > 14) return false; 
        }

        if (zTrim != 0) {
#if DRONE_SERIAL_DEBUG
            Serial.print("AZT:");
            Serial.println((((float)rawAccelZ - testZ) - zTrim) / zTrim);
#endif
            if (abs((((float)rawAccelZ - testZ) - zTrim) / zTrim) > 14) return false; 
        }

        return true;
    }

    bool testGyro(float xTrim, float yTrim, float zTrim) {
        float testX;
        float testY;
        float testZ;
        // Set gyro rage to +-250 deg/s
        writeReg(MPU_GYRO_CONFIG_REG, 0x00);
        delay(16);
        readRaw();
        testX = rawGyroX;
        testY = rawGyroY;
        testZ = rawGyroZ;
        // Set gyro rage to +-250 deg/s and enable self test
        writeReg(MPU_GYRO_CONFIG_REG, 0xE0);
        delay(16);
        readRaw();

        if (xTrim != 0) {
#if DRONE_SERIAL_DEBUG
            Serial.print("GXT:");
            Serial.println((((float)rawGyroX - testX) - xTrim) / xTrim);
#endif
            if (abs((((float)rawGyroX - testX) - xTrim) / xTrim) > 14) return false; 
        }

        if (yTrim != 0) {
#if DRONE_SERIAL_DEBUG
            Serial.print("GYT:");
            Serial.println((((float)rawGyroY - testY) - yTrim) / yTrim);
#endif
            if (abs((((float)rawGyroY - testY) - yTrim) / yTrim) > 14) return false; 
        }

        if (zTrim != 0) {
#if DRONE_SERIAL_DEBUG
            Serial.print("GZT:");
            Serial.println((((float)rawGyroZ - testZ) - zTrim) / zTrim);
#endif
            if (abs((((float)rawGyroZ - testZ) - zTrim) / zTrim) > 14) return false; 
        }

        return true;
    }
};

extern MPUClass MPU;
#endif