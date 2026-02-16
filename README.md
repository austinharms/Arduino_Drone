# Arduino Drone

Proof of concept drone using an Arduino Nano as a flight controller and LoRa transceivers for communications

![Drone](./drone.jpg)

## Software requirements

- Arduino IDE (V1.8 or newer)
- LoRa Arduino library

## Projects

### Controller
#### Hardware
- Arduino Nano
- LoRa SX1276
- Joystick (with button) x2
- Battery

#### Controls
Left Joystick:  
 <->: Rotate drone around Z axis  
 &uarr;: Throttle(Height) Up/Down  
 Btn: Enable/Disable drone motors (Drone motors will only turn off if at min throttle)  

Right Joystick:  
 <->: Move Left/Right  
 &uarr; : Move Forward/  
 Btn: Kill Switch (When pushed drone motors are disabled regardless of throstle and the drone MCU must be reset before it will work again)

#### Controller Connections

##### Left Joystick -> Arduino Nano  
    Vcc -> 5V  
    GND -> GND  
    X -> A6  
    Y -> A7  
    Btn -> D2  

##### Right Joystick -> Arduino Nano  
    Vcc -> 5V  
    GND -> GND  
    X -> A4  
    Y -> A5  
    Btn -> D3  

##### LoRa SX1276 -> Arduino Nano  
    Vcc -> 5V (Check if your module is 5V tolerant!)  
    GND -> GND  
    SPI BUS -> SPI BUS  
    SPI_CS -> D9  

### Drone

#### Hardware
- Arduino Nano
- LoRa SX1276
- MPU6050
- ESC x4
- Motor x4
- Propeller x4
- Battery

#### Drone Motor Layout
```text
     FRONT
(M FL)   (M FR)   R
     \   /        I
       X          G
     /   \        H
(M BL)    (M BR)  T
```
(M FL) = Motor Front Left  
The Code expects the gyroscope X axis to be pointed at M FL and Y axis point at M FR (The gyroscope is mounted at 45 degrees relative to the front of the drone).

#### Drone Connections

##### ESCs -> Arduino Nano  
    M FL -> D6  
    M FR -> D5  
    M BL -> D7
    M BR -> D3 
    All ESCs GNDs -> GND 
    One ESC 5V -> 5V (This powers the drone, requires you ESC has a 5V regulator built in)

Connect all ESCs to the battery

##### MPU6050 -> Arduino Nano  
    Vcc -> 5V  
    GND -> GND  
    SCL -> A5
    SDA -> A4  

##### LoRa SX1276 -> Arduino Nano  
    Vcc -> 5V (Check if your module is 5V tolerant!)  
    GND -> GND  
    SPI BUS -> SPI BUS  
    SPI_CS -> D8  