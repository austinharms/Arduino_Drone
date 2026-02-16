#include <SPI.h>
#include <LoRa.h>

#define CONTROLLER_SERIAL_DEBUG 1
#ifndef CONTROLLER_SERIAL_DEBUG
#define CONTROLLER_SERIAL_DEBUG 0
#endif

struct ControllerPacket {
  uint32_t address;
  int16_t throttle;
  int16_t targetX;
  int16_t targetY;
  int16_t targetZ;
  uint8_t stopFlag;
};

static constexpr uint32_t DRONE_RADIO_ADDRESS = 0x94836483;
static constexpr uint32_t TRANSMISSION_INTERVAL = 100;
static constexpr uint8_t THROTTLE_PIN = A7;
static constexpr uint8_t Z_PIN = A6;
static constexpr uint8_t X_PIN = A4;
static constexpr uint8_t Y_PIN = A5;
static constexpr uint8_t L_PIN = 2;
static constexpr uint8_t R_PIN = 3;

ControllerPacket control;
uint32_t lastWrite = 0;
uint32_t lastThrottleUpdate = 0;
int16_t xOffset = 0;
int16_t yOffset = 0;
int16_t rawX;
int16_t rawY;
bool lastThrottleButtonState = false;
enum DroneState {
  DS_OFF = 0,
  DS_SPIN,
  DS_RUN,
} droneState = DS_OFF;

void setup() {
#if CONTROLLER_SERIAL_DEBUG
  Serial.begin(1000000);
  Serial.println(F("Controller Serial Debugging Enabled"));
#endif
  control.address = DRONE_RADIO_ADDRESS;
  control.targetX = 0;
  control.targetY = 0;
  control.targetZ = 0;
  //  control.kp = 3;
  //  control.ki = 0.02;
  //  control.kd = 0;
  control.stopFlag = 0;
  if (setupRadio()) {
#if CONTROLLER_SERIAL_DEBUG
    Serial.println(F("RadioLink Ready"));
#endif
  } else {
#if CONTROLLER_SERIAL_DEBUG
    Serial.println(F("RadioLink Init Error"));
#endif
    while (true);
  }

  pinMode(L_PIN, INPUT_PULLUP);
  pinMode(R_PIN, INPUT_PULLUP);

#if CONTROLLER_SERIAL_DEBUG
  Serial.println(F("Controller Systems Ready"));
#endif
}

void loop() {
  updateJoysticks();
  updateRadio();
#if CONTROLLER_SERIAL_DEBUG
  printData();
#endif
}

bool setupRadio() {
  LoRa.setPins(9, -1, -1);
  if (!LoRa.begin(915E6)) return false;
  LoRa.setPreambleLength(8); // default value
  LoRa.setCodingRate4(5); // default value
  LoRa.enableCrc();
  LoRa.setSyncWord(0x12); // default value
  LoRa.setSpreadingFactor(6);
  LoRa.setSignalBandwidth(125E3); // default value
  LoRa.setTxPower(17); // default value
  return true;
}

void updateRadio() {
  if (LoRa.beginPacket(true)) {
    LoRa.write((uint8_t*)&control, sizeof(control));
    LoRa.endPacket(true);
    lastWrite = millis();
  }
}

void updateJoysticks() {
  control.targetZ = -mapStickValue(analogRead(Z_PIN), 60, 500);
  rawX = (analogRead(Y_PIN) / 2) + (analogRead(X_PIN) / 2);
  rawY = (analogRead(Y_PIN) / 2) + ((int16_t)map(analogRead(X_PIN), 0, 1024, 1024, 0) / 2);
  control.targetX = mapStickValue(rawX, 30, 500) + xOffset;
  control.targetY = -mapStickValue(rawY, 30, 500) + yOffset;
  updateThrottle();
  if (digitalRead(R_PIN) == 0) {
    control.stopFlag = 1;
  }
}

void updateThrottle() {
  //  control.throttle = mapStickValue(analogRead(THROTTLE_PIN), 30, 200);
  if (millis() - lastThrottleUpdate >= 100) {
    lastThrottleUpdate = millis();
    bool btnState = digitalRead(L_PIN) == 0;
    if (btnState && !lastThrottleButtonState) {
      switch (droneState) {
        case DS_OFF:
          droneState = DS_SPIN;
          break;

        case DS_SPIN:
          droneState = DS_OFF;
          break;

        case DS_RUN:
          if (control.throttle == 2) {
            droneState = DS_SPIN;
          }
          break;
      }
    }

    switch (droneState) {
      case DS_OFF:
        control.throttle = 0;
        break;

      case DS_SPIN:
        control.throttle = 1;
        if (analogRead(THROTTLE_PIN) > 600) {
          droneState = DS_RUN;
        }
        break;

      case DS_RUN:
        control.throttle += mapStickValue(analogRead(THROTTLE_PIN), 30, 50);
        if (control.throttle < 2) {
          control.throttle = 1;
          droneState = DS_SPIN;
        } else if (control.throttle > 700) {
          control.throttle = 700;
        }
        break;
    }

    lastThrottleButtonState = btnState;
  }
}

int16_t mapStickValue(int16_t rawValue, int16_t deadzone, int16_t range) {
  int16_t maxInput = 512 - deadzone;
  int16_t value = abs(rawValue - 512);
  if (value < deadzone) return 0;
  value = map(value, deadzone, maxInput, 0, range);
  if (value > range) value = range;
  if (rawValue < 512) value = -value;
  return value;
}

#if CONTROLLER_SERIAL_DEBUG
void printData() {
  while (Serial.available() > 0) {
    if (Serial.read() == 'B' && Serial.read() == 'G') {
      float fArr[5];
      if (Serial.readBytes((uint8_t*) & (fArr[0]), sizeof(fArr)) == sizeof(fArr)) {
        //        control.kp = fArr[0];
        //        control.ki = fArr[1];
        //        control.kd = fArr[2];
        xOffset = fArr[3];
        yOffset = fArr[4];
      }
    }
  }

  Serial.print(F("STREAM_DATA RT:"));
  Serial.print(analogRead(THROTTLE_PIN));
  Serial.print(F("\tMT:"));
  Serial.print(control.throttle);

  Serial.print(F("\tRR:"));
  Serial.print(analogRead(Z_PIN));
  Serial.print(F("\tMR:"));
  Serial.print(control.targetZ);

  Serial.print(F("\tMAX:"));
  Serial.print(1200 + control.throttle + (control.throttle / 6));

  Serial.print(F("\tRX:"));
  Serial.print(analogRead(X_PIN));
  Serial.print(F("\tAX:"));
  Serial.print(rawX);
  Serial.print(F("\tMX:"));
  Serial.print(control.targetX);

  Serial.print(F("\tRY:"));
  Serial.print(analogRead(Y_PIN));
  Serial.print(F("\tAY:"));
  Serial.print(rawY);
  Serial.print(F("\tMY:"));
  Serial.print(control.targetY);

  Serial.print(F("\tXO:"));
  Serial.print(xOffset);
  Serial.print(F("\tYO:"));
  Serial.print(yOffset);

  Serial.print(F("\tSF:"));
  Serial.print((int16_t)control.stopFlag);
  Serial.print(F("\tLB:"));
  Serial.print((int16_t)digitalRead(L_PIN));
  Serial.print(F("\tRB:"));
  Serial.println((int16_t)digitalRead(R_PIN));

  //  Serial.print(F("\tKP:"));
  //  Serial.print(control.kp, 3);
  //  Serial.print(F("\tKI:"));
  //  Serial.print(control.ki, 3);
  //  Serial.print(F("\tKD:"));
  //  Serial.println(control.kd, 3);
}
#endif
