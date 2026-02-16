#include "src/Defines.h"
#include "src/SoftI2CMaster.h"
#include "src/Radio.h"
#include "src/MPU.h"
#include "src/ESC.h"
#include "src/PID.h"

static constexpr uint32_t DRONE_RADIO_ADDRESS = 0x94836483;
static constexpr int16_t GYRO_X_OFFSET = 10;
static constexpr int16_t GYRO_Y_OFFSET = -100;

struct ControllerPacket {
  uint32_t address;
  int16_t throttle;
  int16_t targetX;
  int16_t targetY;
  int16_t targetZ;
  uint8_t stopFlag;
};

PID xPID(1.75, 0.008, 20);
PID yPID(1.75, 0.008, 20);
PID zPID(3, 0.02, 0);
ControllerPacket controllerPackets[2];
uint8_t activeControl;
uint8_t lostSignalCounter = 0;
uint32_t lastUpdate;
uint32_t lastRadioUpdate;
float rateOfChangeX = 0;
float rateOfChangeY = 0;
float rateOfChangeZ = 0;
float xAxis = 0;
float yAxis = 0;

void setup() {
#if DRONE_SERIAL_DEBUG
  Serial.begin(1000000);
  Serial.println(F("Drone Serial Debug Enabled"));
#endif

  if (!Radio.begin(sizeof(ControllerPacket), 8, -1)) {
#if DRONE_SERIAL_DEBUG
    Serial.println(F("Radio Error"));
#endif
    while (true);
  }

  uint8_t mpuCode;
  if ((mpuCode = MPU.begin()) != 0) {
#if DRONE_SERIAL_DEBUG
    Serial.print(F("MPU Error: "));
    Serial.println((int16_t)mpuCode);
#endif
    while (true);
  }

  MPU.calibrate();
  xAxis = MPU.getX();
  yAxis = MPU.getY();
#if DRONE_SERIAL_DEBUG
  Serial.println(F("Drone Ready"));
  Serial.println(F("X(deg)\tY(deg)\tZ(deg/s)\tUpdate Duration(us)"));
#endif
  lastUpdate = micros();
}

void loop() {
  ESC.beginWrite();
  // Radio read takes approx 500ns, so read in the time wasted by the ESC minimum pulse duration
  ControllerPacket& control = updateRadio();
  ESC.endWrite();

  MPU.read();
  // Smooth the values from MPU 
  xAxis = xAxis * 0.9f + MPU.getX() * 0.1f;
  yAxis = yAxis * 0.9f + MPU.getY() * 0.1f;
  rateOfChangeX = rateOfChangeX * 0.7f + MPU.getXChange() * 0.3f;
  rateOfChangeY = rateOfChangeY * 0.7f + MPU.getYChange() * 0.3f;
  rateOfChangeZ = rateOfChangeZ * 0.7f + MPU.getZChange() * 0.3f;

  // Calculate the motor throttle offset required for each axis
  int16_t y = -yPID.calc(rateOfChangeY, ((control.targetY + GYRO_Y_OFFSET) - (yAxis * 15.0f)) / 3.0f);
  int16_t x = -xPID.calc(rateOfChangeX, ((control.targetX + GYRO_X_OFFSET) - (xAxis * 15.0f)) / 3.0f);
  int16_t z = -zPID.calc(rateOfChangeZ, (float)control.targetZ / 3.0f);

  // If we have lost communication with the controller, level the drone and slowly lower the throttle
  if (millis() - lastRadioUpdate > 300) {
    control.targetY = 0;
    control.targetX = 0;
    if (++lostSignalCounter >= 3) {
      if ((control.throttle -= 1) < 0) {
        control.throttle = 0;
      }

      lostSignalCounter = 0;
    }
  }

  if (control.throttle != 0 && !control.stopFlag) {
    // Throttle state 1 is a special state
    // when in this state the drone should spin the motors at minimum RPM
    // this allows the user to ensure all motors are functioning
    if (control.throttle > 1) {
      // allow a small additional amount (1/6) of throttle to be used for stabilizing the drone
      int16_t maxSpeed = clampI16(1200 + control.throttle + (control.throttle / 6), 1050, 2000);
      ESC.setESCSpeed(1, clampI16(1000 + control.throttle + y - z, 1050, maxSpeed));
      ESC.setESCSpeed(3, clampI16(1000 + control.throttle - y - z, 1050, maxSpeed));
      ESC.setESCSpeed(0, clampI16(1000 + control.throttle + x + z, 1050, maxSpeed));
      ESC.setESCSpeed(2, clampI16(1000 + control.throttle - x + z, 1050, maxSpeed));
    } else {
      ESC.setESCSpeed(0, 1050);
      ESC.setESCSpeed(1, 1050);
      ESC.setESCSpeed(2, 1050);
      ESC.setESCSpeed(3, 1050);
      yPID.reset();
      xPID.reset();
      zPID.reset();
    }
  } else {
    ESC.resetSpeeds();
    yPID.reset();
    xPID.reset();
    zPID.reset();
  }

#if DRONE_SERIAL_DEBUG
  Serial.print(xAxis);
  Serial.print('\t');
  Serial.print(yAxis);
  Serial.print('\t');
  Serial.print(rateOfChangeZ);
  Serial.print('\t');
  Serial.println(micros() - lastUpdate);
#endif
  uint32_t updateDuration = micros() - lastUpdate;
  if (updateDuration < 4000)
    delayMicroseconds(4000 - updateDuration);
  lastUpdate = micros();
}

inline ControllerPacket& updateRadio() {
  if (Radio.read((uint8_t*) & (controllerPackets[activeControl ^ 0x01])) && controllerPackets[activeControl ^ 0x01].address == DRONE_RADIO_ADDRESS) {
    activeControl ^= 0x01;
    lastRadioUpdate = millis();
  }

  return controllerPackets[activeControl];
}

inline int16_t clampI16(int16_t val, int16_t min, int16_t max) {
  if (val > max) return max;
  if (val < min) return min;
  return val;
}
