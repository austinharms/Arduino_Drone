#ifndef DRONE_DEFINES_H_
#define DRONE_DEFINES_H_

//#define DRONE_SERIAL_DEBUG 1
#ifndef DRONE_SERIAL_DEBUG
#define DRONE_SERIAL_DEBUG 0
#endif

// Defines the rate at the update cycle will try to run in Hz
// Note: 250Hz seems to be the fastest I can get it to run reliably using an Arduino Nano
#define DRONE_UPDATE_FREQUENCY 250

// Allows limiting the ESC update rate to 50Hz the "maximum" update rate for my ESC
// Note: I have not had any issues running at a higher rate but just in case, this can be enabled
//#define LIMIT_50HZ_ESC_UPDATE_RATE 1

// Define the desired setting for the I2C library
// Note: this I2C is used by the MPU module
#define I2C_HARDWARE 1
#define I2C_FASTMODE 1
#define I2C_PULLUP 1
#endif