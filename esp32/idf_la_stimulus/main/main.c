/*
 * ET4356 — ESP-IDF v5.x 16-Channel Logic Analyzer Stimulus Generator (Multi-Profile v2.0)
 * Target: ESP32 (WROOM-32D / DevKitC, 3.3V CMOS) -> Tang Nano 9K J5-5..20
 *
 * Fixed Physical Wiring (NEVER need to move jumper wires to run blind tests!):
 *   CH0  <- GPIO 16 (Pin 25, J5-5 )
 *   CH1  <- GPIO 18 (Pin 26, J5-6 )
 *   CH2  <- GPIO 23 (Pin 27, J5-7 )
 *   CH3  <- GPIO  5 (Pin 28, J5-8 )
 *   CH4  <- GPIO 22 (Pin 29, J5-9 )
 *   CH5  <- GPIO 21 (Pin 30, J5-10)
 *   CH6  <- GPIO  4 (Pin 33, J5-11)
 *   CH7  <- GPIO 13 (Pin 34, J5-12)
 *   CH8  <- GPIO 14 (Pin 40, J5-13)
 *   CH9  <- GPIO 25 (Pin 35, J5-14)
 *   CH10 <- GPIO 26 (Pin 41, J5-15)
 *   CH11 <- GPIO 27 (Pin 42, J5-16)
 *   CH12 <- GPIO 32 (Pin 51, J5-17)
 *   CH13 <- GPIO 33 (Pin 53, J5-18)
 *   CH14 <- GPIO 19 (Pin 54, J5-19)
 *   CH15 <- GPIO 17 (Pin 55, J5-20)
 *   GND  <- GND     (J5-1 / J5-2)
 *
 * Runtime Profile Switcher via USB-Serial (UART0, 115200 8N1):
 *   Send '0' -> Profile 0 (Default Demo):
 *     CH0: UART 115200 8N1 ("ET4356-LA16\r\n")
 *     CH1..3: SPI Mode 0 2MHz (SCLK/MOSI/CS_L: A5 5A 12 34)
 *     CH4..5: I2C ~185kHz (0x50:W ACK, 0xDE ACK, 0xAD ACK)
 *     CH6..11: 6-pin simultaneous W1TS/W1TC skew burst
 *     CH12..15: 4-bit counter (10/20/40/80 ms)
 *
 *   Send '1' -> Profile 1 (Blind Permuted Multi-Protocol):
 *     CH0: PWM 20 kHz, 25% duty (LEDC hardware)
 *     CH1..2: I2C ~100kHz (SCL=CH1, SDA=CH2: 0x3C:W ACK, 0x42 ACK, 0x99 ACK)
 *     CH4: PWM 50 kHz, 75% duty (LEDC hardware)
 *     CH6: Manchester IEEE 802.3 100 kbps (A5 5A 3C C3)
 *     CH7: UART 57600 8E1 ("BLIND-57600\r\n")
 *     CH9..11: SPI Mode 2 (CPOL=1, CPHA=0) 1MHz (SCLK=CH9, MOSI=CH10, CS_L=CH11: C3 3C 99 66)
 *     CH14: Clock / PWM 100 kHz, 50% duty (LEDC hardware)
 *
 *   Send '2' -> Profile 2 (Blind Ambiguity & Edge-Case Stress):
 *     CH0: UART 115200 8N1 repeated 0xF0 x 6 (tests Auto-Baud & UART/PWM ambiguity)
 *     CH1..3: SPI Mode 0 ~250kHz Active-HIGH CS, constant 0x00 MOSI (SCLK=CH1, MOSI=CH2, CS_H=CH3)
 *     CH4..5: Short 1-byte I2C (START -> 0x20:W ACK -> STOP)
 *     CH6..8: SPI Mode 0 ~250kHz Active-LOW CS, constant 0xFF MOSI (SCLK=CH6, MOSI=CH7, CS_L=CH8)
 *     CH10: PWM 10 kHz, 30% duty (LEDC hardware)
 *     CH11: Clock / PWM 25 kHz, 50% duty (LEDC hardware)
 *
 *   Send '?' -> Print active profile line ("PROFILE=<n>")
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"

static const char *TAG = "LA16_STIM";

// Fixed GPIO mapping for CH0..CH15
static const gpio_num_t CH_PINS[16] = {
    GPIO_NUM_16, // CH0
    GPIO_NUM_18, // CH1
    GPIO_NUM_23, // CH2
    GPIO_NUM_5,  // CH3
    GPIO_NUM_22, // CH4
    GPIO_NUM_21, // CH5
    GPIO_NUM_4,  // CH6
    GPIO_NUM_13, // CH7
    GPIO_NUM_14, // CH8
    GPIO_NUM_25, // CH9
    GPIO_NUM_26, // CH10
    GPIO_NUM_27, // CH11
    GPIO_NUM_32, // CH12
    GPIO_NUM_33, // CH13
    GPIO_NUM_19, // CH14
    GPIO_NUM_17, // CH15
};

// Profile 0 masks (all < GPIO 32 -> atomic W1TS/W1TC)
#define SKEW_MASK ((1UL << 4) | (1UL << 13) | (1UL << 14) | (1UL << 25) | (1UL << 26) | (1UL << 27))

static int s_profile = 0;
static bool s_uart2_installed = false;
static spi_device_handle_t s_spi_dev = NULL;
static bool s_spi_bus_init = false;
static bool s_ledc_used[3] = {false, false, false};

// ---------------------------------------------------------------------------
// Generic Bit-Bang Helpers (deterministic, parameterised by GPIO pins)
// ---------------------------------------------------------------------------
static void i2c_bb_start(gpio_num_t scl, gpio_num_t sda, uint32_t half_us) {
    gpio_set_level(sda, 1);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(half_us);
    gpio_set_level(sda, 0);
    esp_rom_delay_us(half_us);
    gpio_set_level(scl, 0);
    esp_rom_delay_us(half_us);
}

static void i2c_bb_stop(gpio_num_t scl, gpio_num_t sda, uint32_t half_us) {
    gpio_set_level(sda, 0);
    esp_rom_delay_us(half_us);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(half_us);
    gpio_set_level(sda, 1);
    esp_rom_delay_us(half_us);
}

static void i2c_bb_write_byte(gpio_num_t scl, gpio_num_t sda, uint8_t byte, bool sim_ack, uint32_t half_us) {
    for (int i = 7; i >= 0; --i) {
        gpio_set_level(sda, (byte >> i) & 1);
        esp_rom_delay_us(half_us);
        gpio_set_level(scl, 1);
        esp_rom_delay_us(half_us);
        gpio_set_level(scl, 0);
    }
    gpio_set_level(sda, sim_ack ? 0 : 1);
    esp_rom_delay_us(half_us);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(half_us);
    gpio_set_level(scl, 0);
    gpio_set_level(sda, 1);
}

static void spi_bb_mode0_tx(gpio_num_t sclk, gpio_num_t mosi, gpio_num_t cs,
                            bool cs_active_high, const uint8_t *buf, size_t len, uint32_t half_us) {
    int cs_act = cs_active_high ? 1 : 0;
    int cs_idl = cs_active_high ? 0 : 1;
    gpio_set_level(sclk, 0);
    gpio_set_level(cs, cs_act);
    esp_rom_delay_us(half_us * 2);
    for (size_t b = 0; b < len; ++b) {
        uint8_t v = buf[b];
        for (int i = 7; i >= 0; --i) {
            gpio_set_level(mosi, (v >> i) & 1);
            esp_rom_delay_us(half_us);
            gpio_set_level(sclk, 1);
            esp_rom_delay_us(half_us);
            gpio_set_level(sclk, 0);
        }
    }
    esp_rom_delay_us(half_us * 2);
    gpio_set_level(cs, cs_idl);
}

static void manchester_ieee_tx(gpio_num_t pin, const uint8_t *buf, size_t len, uint32_t half_us) {
    // IEEE 802.3: bit 1 = 0->1 (rising mid-bit), bit 0 = 1->0 (falling mid-bit), MSB first
    for (size_t b = 0; b < len; ++b) {
        uint8_t v = buf[b];
        for (int i = 7; i >= 0; --i) {
            int bit = (v >> i) & 1;
            if (bit) {
                gpio_set_level(pin, 0);
                esp_rom_delay_us(half_us);
                gpio_set_level(pin, 1);
                esp_rom_delay_us(half_us);
            } else {
                gpio_set_level(pin, 1);
                esp_rom_delay_us(half_us);
                gpio_set_level(pin, 0);
                esp_rom_delay_us(half_us);
            }
        }
    }
    gpio_set_level(pin, 0);
}

// ---------------------------------------------------------------------------
// Peripheral Setup / Teardown for Clean Profile Switching
// ---------------------------------------------------------------------------
static void configure_pwm(int slot, gpio_num_t pin, uint32_t freq_hz, uint32_t duty_pct) {
    ledc_timer_t timer = (ledc_timer_t)slot;
    ledc_channel_t ch = (ledc_channel_t)slot;
    const ledc_timer_config_t tcfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num       = timer,
        .freq_hz         = freq_hz,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tcfg));
    uint32_t duty = (256 * duty_pct + 50) / 100;
    if (duty > 255) duty = 255;
    const ledc_channel_config_t ccfg = {
        .gpio_num   = pin,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = ch,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = timer,
        .duty       = duty,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ccfg));
    s_ledc_used[slot] = true;
}

static void configure_uart2(gpio_num_t tx_pin, int baud, uart_parity_t parity) {
    const uart_config_t cfg = {
        .baud_rate  = baud,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = parity,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_2, 256, 256, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_2, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_2, tx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    s_uart2_installed = true;
}

static void configure_spi3(gpio_num_t sclk, gpio_num_t mosi, gpio_num_t cs, int freq_hz, uint8_t mode) {
    const spi_bus_config_t buscfg = {
        .mosi_io_num     = mosi,
        .miso_io_num     = -1,
        .sclk_io_num     = sclk,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 32,
    };
    const spi_device_interface_config_t devcfg = {
        .clock_speed_hz = freq_hz,
        .mode           = mode,
        .spics_io_num   = cs,
        .queue_size     = 2,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_DISABLED));
    s_spi_bus_init = true;
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &devcfg, &s_spi_dev));
}

static void teardown_all_peripherals(void) {
    for (int i = 0; i < 3; ++i) {
        if (s_ledc_used[i]) {
            ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0);
            s_ledc_used[i] = false;
        }
    }
    if (s_uart2_installed) {
        uart_wait_tx_done(UART_NUM_2, pdMS_TO_TICKS(50));
        uart_driver_delete(UART_NUM_2);
        s_uart2_installed = false;
    }
    if (s_spi_dev != NULL) {
        spi_bus_remove_device(s_spi_dev);
        s_spi_dev = NULL;
    }
    if (s_spi_bus_init) {
        spi_bus_free(SPI3_HOST);
        s_spi_bus_init = false;
    }

    // Reset all 16 pins back to clean GPIO outputs LOW so GPIO Matrix has zero leftovers
    uint64_t mask = 0;
    for (int i = 0; i < 16; ++i) {
        gpio_reset_pin(CH_PINS[i]);
        mask |= (1ULL << CH_PINS[i]);
    }
    const gpio_config_t io_conf = {
        .pin_bit_mask = mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    for (int i = 0; i < 16; ++i) {
        gpio_set_level(CH_PINS[i], 0);
    }
}

static void activate_profile(int prof) {
    teardown_all_peripherals();
    s_profile = prof;

    if (prof == 0) {
        // Default Demo Profile (exact legacy pinout)
        gpio_set_level(CH_PINS[4], 1); // I2C SCL idle HIGH
        gpio_set_level(CH_PINS[5], 1); // I2C SDA idle HIGH
        configure_uart2(CH_PINS[0], 115200, UART_PARITY_DISABLE);
        configure_spi3(CH_PINS[1], CH_PINS[2], CH_PINS[3], 2 * 1000 * 1000, 0);
    } else if (prof == 1) {
        // Blind Permuted Multi-Protocol Profile
        gpio_set_level(CH_PINS[1], 1); // I2C SCL (CH1) idle HIGH
        gpio_set_level(CH_PINS[2], 1); // I2C SDA (CH2) idle HIGH
        configure_pwm(0, CH_PINS[0], 20000, 25);   // CH0: 20 kHz, 25% duty
        configure_pwm(1, CH_PINS[4], 50000, 75);   // CH4: 50 kHz, 75% duty
        configure_pwm(2, CH_PINS[14], 100000, 50); // CH14: 100 kHz, 50% duty
        configure_uart2(CH_PINS[7], 57600, UART_PARITY_EVEN); // CH7: 57600 8E1
        configure_spi3(CH_PINS[9], CH_PINS[10], CH_PINS[11], 1 * 1000 * 1000, 2); // Mode 2
    } else if (prof == 2) {
        // Blind Ambiguity & Edge-Case Stress Profile
        gpio_set_level(CH_PINS[3], 0); // SPI-A CS Active-HIGH -> idle LOW
        gpio_set_level(CH_PINS[2], 0); // SPI-A MOSI constant 0x00
        gpio_set_level(CH_PINS[4], 1); // I2C SCL idle HIGH
        gpio_set_level(CH_PINS[5], 1); // I2C SDA idle HIGH
        gpio_set_level(CH_PINS[8], 1); // SPI-B CS Active-LOW -> idle HIGH
        gpio_set_level(CH_PINS[7], 1); // SPI-B MOSI constant 0xFF
        configure_uart2(CH_PINS[0], 115200, UART_PARITY_DISABLE); // CH0: repeated 0xF0 x 6
        configure_pwm(0, CH_PINS[10], 10000, 30);  // CH10: 10 kHz, 30% duty
        configure_pwm(1, CH_PINS[11], 25000, 50);  // CH11: 25 kHz, 50% duty
    }

    printf("\nPROFILE=%d\n", s_profile);
    fflush(stdout);
    ESP_LOGI(TAG, "Switched to PROFILE=%d", s_profile);
}

static void init_console_uart0(void) {
    // Allow non-blocking reads on UART0 without breaking stdout/ESP_LOG
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0));
}

static void poll_console_commands(void) {
    uint8_t c = 0;
    while (uart_read_bytes(UART_NUM_0, &c, 1, 0) == 1) {
        if (c == '0') {
            activate_profile(0);
        } else if (c == '1') {
            activate_profile(1);
        } else if (c == '2') {
            activate_profile(2);
        } else if (c == '?') {
            printf("\nPROFILE=%d\n", s_profile);
            fflush(stdout);
        }
    }
}

void app_main(void) {
    init_console_uart0();
    activate_profile(0);

    const char *p0_uart_msg = "ET4356-LA16\r\n";
    const size_t p0_uart_len = strlen(p0_uart_msg);
    const uint8_t p0_spi_tx[4] = {0xA5, 0x5A, 0x12, 0x34};

    const char *p1_uart_msg = "BLIND-57600\r\n";
    const size_t p1_uart_len = strlen(p1_uart_msg);
    const uint8_t p1_spi_tx[4] = {0xC3, 0x3C, 0x99, 0x66};
    const uint8_t p1_manch_tx[4] = {0xA5, 0x5A, 0x3C, 0xC3};

    const uint8_t p2_uart_f0[6] = {0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xF0};
    const uint8_t p2_spi_00[2] = {0x00, 0x00};
    const uint8_t p2_spi_ff[2] = {0xFF, 0xFF};

    uint8_t counter_val = 0;

    while (1) {
        poll_console_commands();

        if (s_profile == 0) {
            // 1. 6-pin simultaneous skew burst (CH6..CH11)
            for (int i = 0; i < 10; ++i) {
                REG_WRITE(GPIO_OUT_W1TS_REG, SKEW_MASK);
                esp_rom_delay_us(1);
                REG_WRITE(GPIO_OUT_W1TC_REG, SKEW_MASK);
                esp_rom_delay_us(1);
            }
            // 2. SPI Mode 0 2MHz (CH1..3)
            spi_transaction_t t = {.length = 32, .tx_buffer = p0_spi_tx};
            ESP_ERROR_CHECK(spi_device_polling_transmit(s_spi_dev, &t));
            // 3. I2C 0x50:W DE AD (CH4..5)
            i2c_bb_start(CH_PINS[4], CH_PINS[5], 2);
            i2c_bb_write_byte(CH_PINS[4], CH_PINS[5], (0x50 << 1) | 0, true, 2);
            i2c_bb_write_byte(CH_PINS[4], CH_PINS[5], 0xDE, true, 2);
            i2c_bb_write_byte(CH_PINS[4], CH_PINS[5], 0xAD, true, 2);
            i2c_bb_stop(CH_PINS[4], CH_PINS[5], 2);
            // 4. UART 115200 8N1 (CH0)
            uart_write_bytes(UART_NUM_2, p0_uart_msg, p0_uart_len);
            // 5. 4-bit counter (CH12..15)
            counter_val = (counter_val + 1) & 0x0F;
            for (int i = 0; i < 4; ++i) {
                gpio_set_level(CH_PINS[12 + i], (counter_val >> i) & 1);
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        } else if (s_profile == 1) {
            // 1. SPI Mode 2 1MHz (CH9..11): C3 3C 99 66
            spi_transaction_t t = {.length = 32, .tx_buffer = p1_spi_tx};
            ESP_ERROR_CHECK(spi_device_polling_transmit(s_spi_dev, &t));
            esp_rom_delay_us(30);
            // 2. I2C ~100kHz (CH1=SCL, CH2=SDA): 0x3C:W ACK, 0x42 ACK, 0x99 ACK
            i2c_bb_start(CH_PINS[1], CH_PINS[2], 5);
            i2c_bb_write_byte(CH_PINS[1], CH_PINS[2], (0x3C << 1) | 0, true, 5);
            i2c_bb_write_byte(CH_PINS[1], CH_PINS[2], 0x42, true, 5);
            i2c_bb_write_byte(CH_PINS[1], CH_PINS[2], 0x99, true, 5);
            i2c_bb_stop(CH_PINS[1], CH_PINS[2], 5);
            esp_rom_delay_us(30);
            // 3. Manchester IEEE 802.3 100 kbps (CH6): A5 5A 3C C3
            manchester_ieee_tx(CH_PINS[6], p1_manch_tx, sizeof(p1_manch_tx), 5);
            esp_rom_delay_us(30);
            // 4. UART 57600 8E1 (CH7): "BLIND-57600\r\n"
            uart_write_bytes(UART_NUM_2, p1_uart_msg, p1_uart_len);
            vTaskDelay(pdMS_TO_TICKS(10));
        } else if (s_profile == 2) {
            // 1. SPI-A Active-HIGH CS + constant 0x00 MOSI (CH1=SCLK, CH2=MOSI, CH3=CS_H)
            spi_bb_mode0_tx(CH_PINS[1], CH_PINS[2], CH_PINS[3], true, p2_spi_00, sizeof(p2_spi_00), 2);
            esp_rom_delay_us(50);
            // 2. Short 1-byte I2C (CH4=SCL, CH5=SDA): START -> 0x20:W ACK -> STOP
            i2c_bb_start(CH_PINS[4], CH_PINS[5], 4);
            i2c_bb_write_byte(CH_PINS[4], CH_PINS[5], (0x20 << 1) | 0, true, 4);
            i2c_bb_stop(CH_PINS[4], CH_PINS[5], 4);
            esp_rom_delay_us(50);
            // 3. SPI-B Active-LOW CS + constant 0xFF MOSI (CH6=SCLK, CH7=MOSI, CH8=CS_L)
            spi_bb_mode0_tx(CH_PINS[6], CH_PINS[7], CH_PINS[8], false, p2_spi_ff, sizeof(p2_spi_ff), 2);
            esp_rom_delay_us(50);
            // 4. UART 115200 8N1 repeated 0xF0 x 6 (CH0)
            uart_write_bytes(UART_NUM_2, p2_uart_f0, sizeof(p2_uart_f0));
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}
