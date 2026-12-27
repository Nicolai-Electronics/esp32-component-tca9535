// SPDX-FileCopyrightText: 2026 Nicolai Electronics
// SPDX-License-Identifier: MIT

// Driver for the Texas Instruments TCA9535 16-bit I2C IO expander
//
// Pin numbering: pins 0 to 7 are port 0 (P00 to P07), pins 8 to 15 are port 1
// (P10 to P17). 16-bit values passed to and returned by this driver use the same
// numbering: bit n is pin n.
//
// The driver keeps a copy of the output, polarity inversion and configuration
// registers, so that single pins can be changed without reading the device first.
// The copies are loaded from the device by tca9535_initialize(); the driver does
// not reset the device to its power-on defaults (the TCA9535 has no reset pin and
// keeps its state while it is powered).
//
// Optionally an interrupt pin can be given. The driver then runs a task which
// reads the input ports after every falling edge on that pin (which also clears
// the interrupt in the device) and calls the interrupt callback with the new
// input state. The interrupt pin requires the GPIO ISR service to be installed
// (gpio_install_isr_service()) before tca9535_initialize() is called.
//
// All functions are thread safe. The callback runs on the task of the driver and
// may call the functions of this driver.

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "tca9535_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

// Pins
#define TCA9535_NUM_PINS 16

#define TCA9535_PIN_P00 0
#define TCA9535_PIN_P01 1
#define TCA9535_PIN_P02 2
#define TCA9535_PIN_P03 3
#define TCA9535_PIN_P04 4
#define TCA9535_PIN_P05 5
#define TCA9535_PIN_P06 6
#define TCA9535_PIN_P07 7
#define TCA9535_PIN_P10 8
#define TCA9535_PIN_P11 9
#define TCA9535_PIN_P12 10
#define TCA9535_PIN_P13 11
#define TCA9535_PIN_P14 12
#define TCA9535_PIN_P15 13
#define TCA9535_PIN_P16 14
#define TCA9535_PIN_P17 15

#define TCA9535_PIN_MASK(pin) ((uint16_t)(1U << (pin)))

// Defaults
#define TCA9535_DEFAULT_SPEED_HZ        100000
#define TCA9535_DEFAULT_TASK_STACK_SIZE 4096
#define TCA9535_DEFAULT_TIMEOUT_MS      100

typedef enum {
    TCA9535_DIRECTION_OUTPUT = 0,
    TCA9535_DIRECTION_INPUT  = 1,
} tca9535_direction_t;

// Types
struct tca9535_handle;

/// @brief Interrupt callback
/// @param handle Driver handle
/// @param inputs State of the input ports (bit n is pin n, after polarity inversion)
/// @param changed Pins of which the input state changed since the previous read by the driver
/// @param user_data User data pointer given to tca9535_set_interrupt_callback()
typedef void (*tca9535_cb_t)(struct tca9535_handle* handle, uint16_t inputs, uint16_t changed, void* user_data);

typedef struct {
    uint8_t     i2c_address;    // 7-bit I2C address, TCA9535_I2C_ADDRESS_BASE (0x20) to TCA9535_I2C_ADDRESS_MAX (0x27)
    uint32_t    scl_speed_hz;   // I2C clock frequency, at most 400 kHz (0: TCA9535_DEFAULT_SPEED_HZ)
    int         timeout_ms;     // I2C transaction timeout (0: TCA9535_DEFAULT_TIMEOUT_MS, -1: wait forever)
    gpio_num_t  interrupt_pin;  // GPIO connected to the INT output, or GPIO_NUM_NC to not use the interrupt
    UBaseType_t task_priority;  // Priority of the interrupt handling task
    uint32_t    task_stack_size;  // Stack size of the interrupt handling task (0: TCA9535_DEFAULT_TASK_STACK_SIZE)
} tca9535_config_t;

typedef struct tca9535_handle {
    // Configuration
    i2c_master_dev_handle_t dev_handle;
    gpio_num_t              interrupt_pin;
    int                     timeout_ms;

    // State
    SemaphoreHandle_t mutex;
    SemaphoreHandle_t interrupt_semaphore;
    TaskHandle_t      interrupt_handler_thread;
    volatile bool     task_stop;         // Set by tca9535_deinitialize() to stop the interrupt task
    TaskHandle_t      task_stop_waiter;  // Task notified when the interrupt task has stopped
    uint16_t          output;            // Copy of the output port registers
    uint16_t          polarity;          // Copy of the polarity inversion registers
    uint16_t          config;            // Copy of the configuration registers
    uint16_t          last_input;        // Input state at the previous read by the driver

    // Callback
    tca9535_cb_t volatile interrupt_callback;
    void* volatile interrupt_callback_user_data;
} tca9535_handle_t;

// Initialization

/// @brief Initialize the driver for a TCA9535 on an I2C bus
/// @param handle Handle to initialize, must stay valid until tca9535_deinitialize() is called
/// @param i2c_bus I2C bus the device is connected to
/// @param config Configuration
/// @return ESP_OK on success, ESP_ERR_NOT_FOUND if the device does not respond
esp_err_t tca9535_initialize(tca9535_handle_t* handle, i2c_master_bus_handle_t i2c_bus, tca9535_config_t const* config);

/// @brief Stop the interrupt task and release the I2C device and GPIO
esp_err_t tca9535_deinitialize(tca9535_handle_t* handle);

/// @brief Set the function called when the interrupt pin signals a change of the inputs
esp_err_t tca9535_set_interrupt_callback(tca9535_handle_t* handle, tca9535_cb_t callback, void* user_data);

// Inputs

/// @brief Read both input ports (this clears a pending interrupt)
esp_err_t tca9535_get_inputs(tca9535_handle_t* handle, uint16_t* out_inputs);

/// @brief Read the input state of a single pin (reads both ports, this clears a pending interrupt)
esp_err_t tca9535_get_input(tca9535_handle_t* handle, uint8_t pin, bool* out_level);

// Outputs

/// @brief Set the output registers of both ports (only affects pins configured as output)
esp_err_t tca9535_set_outputs(tca9535_handle_t* handle, uint16_t outputs);

/// @brief Change the output register bits of the pins in mask to the corresponding bits of value
esp_err_t tca9535_set_outputs_masked(tca9535_handle_t* handle, uint16_t mask, uint16_t value);

/// @brief Set the output register bit of a single pin
esp_err_t tca9535_set_output(tca9535_handle_t* handle, uint8_t pin, bool level);

/// @brief Get the output registers (the value written, not the pin level)
esp_err_t tca9535_get_outputs(tca9535_handle_t* handle, uint16_t* out_outputs);

// Direction

/// @brief Configure the direction of all pins (bit set: input, bit cleared: output)
esp_err_t tca9535_set_directions(tca9535_handle_t* handle, uint16_t input_mask);

/// @brief Configure the direction of a single pin
esp_err_t tca9535_set_direction(tca9535_handle_t* handle, uint8_t pin, tca9535_direction_t direction);

/// @brief Get the direction of all pins (bit set: input, bit cleared: output)
esp_err_t tca9535_get_directions(tca9535_handle_t* handle, uint16_t* out_input_mask);

// Polarity inversion

/// @brief Configure the polarity inversion of the input pins (bit set: inverted)
esp_err_t tca9535_set_polarity_inversion(tca9535_handle_t* handle, uint16_t inverted_mask);

/// @brief Get the polarity inversion of the input pins (bit set: inverted)
esp_err_t tca9535_get_polarity_inversion(tca9535_handle_t* handle, uint16_t* out_inverted_mask);

// Raw register access

/// @brief Read a register (TCA9535_REG_*)
esp_err_t tca9535_read_register(tca9535_handle_t* handle, uint8_t reg, uint8_t* out_value);

/// @brief Write a register (TCA9535_REG_*), keeps the copies of the driver up to date
esp_err_t tca9535_write_register(tca9535_handle_t* handle, uint8_t reg, uint8_t value);

#ifdef __cplusplus
}
#endif
