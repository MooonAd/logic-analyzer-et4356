/*
 * ET4356 — ESP32 16-Channel Logic Analyzer Stimulus Generator
 *
 * Generates simultaneous 3.3V digital test patterns for Tang Nano 9K LA16:
 *   CH0  <- GPIO 16 : UART TX (115200 bps 8N1, sends "ET4356-LA16\r\n")
 *   CH1  <- GPIO 18 : SPI SCLK (Mode 0, 2 MHz)
 *   CH2  <- GPIO 23 : SPI MOSI (0xA5, 0x5A, 0x12, 0x34)
 *   CH3  <- GPIO 5  : SPI CS   (active-low)
 *   CH4  <- GPIO 22 : I2C SCL  (400 kHz, bit-banged deterministic frame)
 *   CH5  <- GPIO 21 : I2C SDA  (Addr 0x50 W + Data 0xDE, 0xAD)
 *   CH6  <- GPIO 4  : Sync Skew Pulse A (simultaneous register toggle with CH7..CH11!)
 *   CH7  <- GPIO 13 : Sync Skew Pulse B
 *   CH8  <- GPIO 14 : Sync Skew Pulse C
 *   CH9  <- GPIO 25 : Sync Skew Pulse D
 *   CH10 <- GPIO 26 : Sync Skew Pulse E
 *   CH11 <- GPIO 27 : Sync Skew Pulse F
 *   CH12 <- GPIO 32 : 4-bit Counter Bit 0
 *   CH13 <- GPIO 33 : 4-bit Counter Bit 1
 *   CH14 <- GPIO 19 : 4-bit Counter Bit 2
 *   CH15 <- GPIO 17 : 4-bit Counter Bit 3
 *
 * IMPORTANT: Always connect ESP32 GND to Tang Nano 9K GND!
 * All ESP32 GPIOs are 3.3V CMOS — safe to connect directly to Tang Nano 9K J5-5..20
 * OR through the two RevG5_8CH_Header protection PCBs.
 */

#include <Arduino.h>
#include <SPI.h>
#include "soc/gpio_struct.h"

// Protocol pins
static const int PIN_UART_TX = 16;
static const int PIN_SPI_CLK = 18;
static const int PIN_SPI_MOSI = 23;
static const int PIN_SPI_MISO = 12; // unused strap-safe input
static const int PIN_SPI_CS  = 5;
static const int PIN_I2C_SCL = 22;
static const int PIN_I2C_SDA = 21;

// 6 simultaneous skew-test pins (all < GPIO 32 -> single-cycle GPIO.out_w1ts write!)
static const int SKEW_PINS[6] = {4, 13, 14, 25, 26, 27};
static const uint32_t SKEW_MASK =
    (1UL << 4) | (1UL << 13) | (1UL << 14) | (1UL << 25) | (1UL << 26) | (1UL << 27);

// 4-bit counter pins (CH12..CH15)
static const int CNT_PINS[4] = {32, 33, 19, 17};

HardwareSerial UartGen(2);
SPIClass SpiGen(VSPI);

// Deterministic software I2C (~250 kHz) so it works even with no slave attached (shows NACK clearly)
static void i2c_delay() { delayMicroseconds(2); }

static void i2c_start() {
    digitalWrite(PIN_I2C_SDA, HIGH);
    digitalWrite(PIN_I2C_SCL, HIGH);
    i2c_delay();
    digitalWrite(PIN_I2C_SDA, LOW);
    i2c_delay();
    digitalWrite(PIN_I2C_SCL, LOW);
    i2c_delay();
}

static void i2c_stop() {
    digitalWrite(PIN_I2C_SDA, LOW);
    i2c_delay();
    digitalWrite(PIN_I2C_SCL, HIGH);
    i2c_delay();
    digitalWrite(PIN_I2C_SDA, HIGH);
    i2c_delay();
}

static void i2c_write_byte(uint8_t b, bool sim_ack) {
    for (int i = 7; i >= 0; --i) {
        digitalWrite(PIN_I2C_SDA, (b >> i) & 1);
        i2c_delay();
        digitalWrite(PIN_I2C_SCL, HIGH);
        i2c_delay();
        digitalWrite(PIN_I2C_SCL, LOW);
    }
    // 9th clock: simulate ACK (0) or NACK (1) cleanly on SDA
    digitalWrite(PIN_I2C_SDA, sim_ack ? LOW : HIGH);
    i2c_delay();
    digitalWrite(PIN_I2C_SCL, HIGH);
    i2c_delay();
    digitalWrite(PIN_I2C_SCL, LOW);
    digitalWrite(PIN_I2C_SDA, HIGH);
}

void setup() {
    Serial.begin(115200);
    Serial.println("ET4356 ESP32 16-Channel Stimulus Generator Ready");

    // UART2 on GPIO16 (TX)
    UartGen.begin(115200, SERIAL_8N1, -1, PIN_UART_TX);

    // SPI Mode 0, 2 MHz
    pinMode(PIN_SPI_CS, OUTPUT);
    digitalWrite(PIN_SPI_CS, HIGH);
    SpiGen.begin(PIN_SPI_CLK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SPI_CS);

    // I2C pins
    pinMode(PIN_I2C_SCL, OUTPUT);
    pinMode(PIN_I2C_SDA, OUTPUT);
    digitalWrite(PIN_I2C_SCL, HIGH);
    digitalWrite(PIN_I2C_SDA, HIGH);

    // Skew & counter pins
    for (int i = 0; i < 6; ++i) {
        pinMode(SKEW_PINS[i], OUTPUT);
        digitalWrite(SKEW_PINS[i], LOW);
    }
    for (int i = 0; i < 4; ++i) {
        pinMode(CNT_PINS[i], OUTPUT);
        digitalWrite(CNT_PINS[i], LOW);
    }
}

static uint8_t counter_val = 0;

void loop() {
    // 1. Burst of 10 simultaneous single-cycle skew edges across CH6..CH11
    for (int i = 0; i < 10; ++i) {
        GPIO.out_w1ts = SKEW_MASK;
        delayMicroseconds(1);
        GPIO.out_w1tc = SKEW_MASK;
        delayMicroseconds(1);
    }

    // 2. SPI transaction (Mode 0, 2 MHz): 0xA5, 0x5A, 0x12, 0x34
    SpiGen.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_SPI_CS, LOW);
    SpiGen.transfer(0xA5);
    SpiGen.transfer(0x5A);
    SpiGen.transfer(0x12);
    SpiGen.transfer(0x34);
    digitalWrite(PIN_SPI_CS, HIGH);
    SpiGen.endTransaction();

    // 3. I2C frame: START -> 0x50:W (ACK) -> 0xDE (ACK) -> 0xAD (ACK) -> STOP
    i2c_start();
    i2c_write_byte((0x50 << 1) | 0, true);
    i2c_write_byte(0xDE, true);
    i2c_write_byte(0xAD, true);
    i2c_stop();

    // 4. UART ASCII string
    UartGen.print("ET4356-LA16\r\n");

    // 5. Increment 4-bit parallel counter (CH12..CH15)
    counter_val = (counter_val + 1) & 0x0F;
    for (int i = 0; i < 4; ++i) {
        digitalWrite(CNT_PINS[i], (counter_val >> i) & 1);
    }

    delay(5); // Repeat burst every ~5 ms for easy triggering
}
