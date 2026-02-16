#ifndef DRONE_RADIO_H_
#define DRONE_RADIO_H_
#include <Arduino.h>
#include <SPI.h>
#include "Defines.h"

#define RADIO_VER_REG 0x42
#define RADIO_OP_MODE_REG 0x01
#define RADIO_LR_MODE 0x80
#define RADIO_SLEEP_MODE 0x00
#define RADIO_STANDBY_MODE 0x01
#define RADIO_RX_1_MODE 0x06
#define RADIO_FREQ_REG 0x06
#define RADIO_FIFO_RX_REG 0x0f
#define RADIO_FIFO_TX_REG 0x0e
#define RADIO_LNA_REG 0x0c
#define RADIO_CONFIG_1_REG 0x1d
#define RADIO_CONFIG_2_REG 0x1e
#define RADIO_CONFIG_3_REG 0x26
#define RADIO_PA_DAC_REG 0x4d
#define RADIO_PA_CONFIG_REG 0x09
#define RADIO_OCP_REG 0x0b
#define RADIO_PAYLOAD_LEN_REG 0x22
#define RADIO_IRQ_REG 0x12
#define RADIO_FIFO_RX_CUR_REG 0x10
#define RADIO_FIFO_ADDR_REG 0x0d

// Minimal api for reading from a LoRa radio module
// Note: this has only been tested with the LoRa Sx1276 module
class RadioClass {
public:
    inline bool begin(uint8_t packetSize, uint8_t cs, uint8_t rst = -1) {
        m_csPin = cs;
        m_loadLen = packetSize;
        pinMode(m_csPin, OUTPUT);
        digitalWrite(m_csPin, HIGH);

        if (rst != -1) {
            digitalWrite(rst, LOW);
            delay(10);
            digitalWrite(rst, HIGH);
            delay(10);
        }

        SPI.begin();
        if (readReg(RADIO_VER_REG) != 0x12) return false;
        sleep();

        // Setup module frequency
        constexpr uint64_t freq = ((uint64_t)915E6 << 19) / 32000000;
        writeReg(RADIO_FREQ_REG, (uint8_t)(freq >> 16));
        writeReg(RADIO_FREQ_REG + 1, (uint8_t)(freq >> 8));
        writeReg(RADIO_FREQ_REG + 2, (uint8_t)(freq >> 0));

        // Set buffer addresses
        writeReg(RADIO_FIFO_RX_REG, 0);
        writeReg(RADIO_FIFO_TX_REG, 0);

        // Set LNA
        writeReg(RADIO_LNA_REG, readReg(RADIO_LNA_REG) | 0x03);

        // Set auto gain control
        writeReg(RADIO_CONFIG_3_REG, 0x04);

        // Set TX Power
        // Setting it to lowest as we don't transmit
        writeReg(RADIO_PA_DAC_REG, 0x84);
        writeReg(RADIO_OCP_REG, 0x2b);
        writeReg(RADIO_PA_CONFIG_REG, 0x80);

        standby();

        // Enable CRC
        writeReg(RADIO_CONFIG_2_REG, readReg(RADIO_CONFIG_2_REG) | 0x04);

        // Set signal bandwidth to 125e3 and enable implicit mode
        writeReg(RADIO_CONFIG_1_REG, (readReg(RADIO_CONFIG_1_REG) & 0x0f) | 0x71);

        // Set spread factor to 6
        writeReg(0x31, 0xc5);
        writeReg(0x37, 0x0c);
        writeReg(RADIO_CONFIG_2_REG, (readReg(RADIO_CONFIG_2_REG) & 0x0f) | 0x60);

        // Set payload size
        writeReg(RADIO_PAYLOAD_LEN_REG, m_loadLen);
        receive();
        return true;
    }

    inline bool read(uint8_t* buf) {
        uint8_t irq = readReg(RADIO_IRQ_REG);
        writeReg(RADIO_IRQ_REG, irq);

        // If receive completed and no crc errors
        if (irq & 0x40) {
            writeReg(RADIO_FIFO_ADDR_REG, readReg(RADIO_FIFO_RX_CUR_REG));
            if ((irq & 0x20) == 0) {
                for (uint8_t i = 0; i < m_loadLen; ++i)
                    buf[i] = readReg(0);
            }

            standby();
            return true;
        } // If we are not in receive mode swap to receive mode
        else if (readReg(RADIO_OP_MODE_REG) != RADIO_LR_MODE | RADIO_RX_1_MODE) {
            writeReg(RADIO_FIFO_ADDR_REG, 0);
            receive();
        }

        return false;
    }

private:
    uint8_t m_csPin;
    uint8_t m_loadLen;

    inline uint8_t useReg(uint8_t addr, uint8_t val) {
        digitalWrite(m_csPin, LOW);
        SPI.beginTransaction(SPISettings(8E6, MSBFIRST, SPI_MODE0));
        SPI.transfer(addr);
        uint8_t ret = SPI.transfer(val);
        SPI.endTransaction();
        digitalWrite(m_csPin, HIGH);
        return ret;
    }

    inline uint8_t readReg(uint8_t addr) {
        return useReg(addr & 0x7f, 0x00);
    }

    inline void writeReg(uint8_t addr, uint8_t value) {
        useReg(addr | 0x80, value);
    }

    inline void sleep() {
        writeReg(RADIO_OP_MODE_REG, RADIO_LR_MODE | RADIO_SLEEP_MODE);
    }

    inline void standby() {
        writeReg(RADIO_OP_MODE_REG, RADIO_LR_MODE | RADIO_STANDBY_MODE);
    }

    inline void receive() {
        writeReg(RADIO_OP_MODE_REG, RADIO_LR_MODE | RADIO_RX_1_MODE);
    }
};

extern RadioClass Radio;
#endif