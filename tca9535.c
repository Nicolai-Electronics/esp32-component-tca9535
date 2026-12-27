// SPDX-FileCopyrightText: 2026 Nicolai Electronics
// SPDX-License-Identifier: MIT

#include "tca9535.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "tca9535_regs.h"

static char const TAG[] = "TCA9535";

// Time the interrupt task sleeps before checking the interrupt pin level by itself,
// in case a falling edge was missed and the INT output is stuck low
#define TCA9535_INTERRUPT_POLL_MS 1000

// Maximum number of consecutive input reads while the INT output stays low
#define TCA9535_INTERRUPT_MAX_READS 8

// Low level register access, the caller holds the mutex

static esp_err_t tca9535_read_reg8(tca9535_handle_t* handle, uint8_t reg, uint8_t* value) {
    return i2c_master_transmit_receive(handle->dev_handle, &reg, 1, value, 1, handle->timeout_ms);
}

static esp_err_t tca9535_write_reg8(tca9535_handle_t* handle, uint8_t reg, uint8_t value) {
    uint8_t buffer[2] = {reg, value};
    return i2c_master_transmit(handle->dev_handle, buffer, sizeof(buffer), handle->timeout_ms);
}

// Reads a register pair: the device continues with the port 1 register after the port 0 register
static esp_err_t tca9535_read_reg16(tca9535_handle_t* handle, uint8_t reg_port0, uint16_t* value) {
    uint8_t   buffer[2] = {0};
    esp_err_t res =
        i2c_master_transmit_receive(handle->dev_handle, &reg_port0, 1, buffer, sizeof(buffer), handle->timeout_ms);
    if (res == ESP_OK) {
        *value = (uint16_t)buffer[0] | ((uint16_t)buffer[1] << 8);
    }
    return res;
}

// Writes a register pair: the device continues with the port 1 register after the port 0 register
static esp_err_t tca9535_write_reg16(tca9535_handle_t* handle, uint8_t reg_port0, uint16_t value) {
    uint8_t buffer[3] = {reg_port0, (uint8_t)(value & 0xFF), (uint8_t)(value >> 8)};
    return i2c_master_transmit(handle->dev_handle, buffer, sizeof(buffer), handle->timeout_ms);
}

// Returns a pointer to the copy of the register pair a register belongs to, or NULL for the input ports
static uint16_t* tca9535_shadow_for_reg(tca9535_handle_t* handle, uint8_t reg) {
    switch (reg) {
        case TCA9535_REG_OUTPUT_PORT0:
        case TCA9535_REG_OUTPUT_PORT1:
            return &handle->output;
        case TCA9535_REG_POLARITY_PORT0:
        case TCA9535_REG_POLARITY_PORT1:
            return &handle->polarity;
        case TCA9535_REG_CONFIG_PORT0:
        case TCA9535_REG_CONFIG_PORT1:
            return &handle->config;
        default:
            return NULL;
    }
}

static void tca9535_shadow_update_byte(uint16_t* shadow, uint8_t reg, uint8_t value) {
    if (reg & 0x01) {
        *shadow = (*shadow & 0x00FF) | ((uint16_t)value << 8);
    } else {
        *shadow = (*shadow & 0xFF00) | value;
    }
}

// Writes a register pair and updates its copy, the caller holds the mutex
static esp_err_t tca9535_update_reg16(tca9535_handle_t* handle, uint8_t reg_port0, uint16_t* shadow, uint16_t value) {
    esp_err_t res = tca9535_write_reg16(handle, reg_port0, value);
    if (res == ESP_OK) {
        *shadow = value;
    }
    return res;
}

// Reads the input ports for the interrupt task and determines which pins changed
static esp_err_t tca9535_read_inputs_for_interrupt(tca9535_handle_t* handle, uint16_t* out_inputs,
                                                   uint16_t* out_changed) {
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    uint16_t  inputs = 0;
    esp_err_t res    = tca9535_read_reg16(handle, TCA9535_REG_INPUT_PORT0, &inputs);
    if (res == ESP_OK) {
        *out_changed       = inputs ^ handle->last_input;
        *out_inputs        = inputs;
        handle->last_input = inputs;
    }
    xSemaphoreGive(handle->mutex);
    return res;
}

// Interrupt handling

IRAM_ATTR static void tca9535_interrupt_handler(void* pvParameters) {
    tca9535_handle_t* handle                = (tca9535_handle_t*)pvParameters;
    BaseType_t        higher_priority_woken = pdFALSE;
    xSemaphoreGiveFromISR(handle->interrupt_semaphore, &higher_priority_woken);
    portYIELD_FROM_ISR(higher_priority_woken);
}

static void tca9535_interrupt_thread_entry(void* pvParameters) {
    tca9535_handle_t* handle = (tca9535_handle_t*)pvParameters;

    while (!handle->task_stop) {
        if (xSemaphoreTake(handle->interrupt_semaphore, pdMS_TO_TICKS(TCA9535_INTERRUPT_POLL_MS)) != pdTRUE) {
            // No edge seen: only read the device if the INT output is (stuck) low
            if (gpio_get_level(handle->interrupt_pin) != 0) {
                continue;
            }
        }

        if (handle->task_stop) {
            break;
        }

        // Reading the input ports releases the INT output. Keep reading while it stays low,
        // inputs that change during the read assert it again.
        for (uint8_t i = 0; i < TCA9535_INTERRUPT_MAX_READS; i++) {
            uint16_t  inputs  = 0;
            uint16_t  changed = 0;
            esp_err_t res     = tca9535_read_inputs_for_interrupt(handle, &inputs, &changed);
            if (res != ESP_OK) {
                ESP_LOGE(TAG, "Failed to read input ports: %s", esp_err_to_name(res));
                break;
            }

            tca9535_cb_t callback = handle->interrupt_callback;
            if (changed != 0 && callback != NULL) {
                callback(handle, inputs, changed, handle->interrupt_callback_user_data);
            }

            if (gpio_get_level(handle->interrupt_pin) != 0) {
                break;
            }
        }
    }

    TaskHandle_t waiter = handle->task_stop_waiter;
    if (waiter != NULL) {
        xTaskNotifyGive(waiter);
    }
    vTaskDelete(NULL);
}

// Initialization

static void tca9535_free(tca9535_handle_t* handle) {
    if (handle->interrupt_pin != GPIO_NUM_NC && handle->interrupt_semaphore != NULL) {
        gpio_isr_handler_remove(handle->interrupt_pin);
        gpio_set_intr_type(handle->interrupt_pin, GPIO_INTR_DISABLE);
    }
    if (handle->interrupt_semaphore != NULL) {
        vSemaphoreDelete(handle->interrupt_semaphore);
        handle->interrupt_semaphore = NULL;
    }
    if (handle->dev_handle != NULL) {
        i2c_master_bus_rm_device(handle->dev_handle);
        handle->dev_handle = NULL;
    }
    if (handle->mutex != NULL) {
        vSemaphoreDelete(handle->mutex);
        handle->mutex = NULL;
    }
}

esp_err_t tca9535_initialize(tca9535_handle_t* handle, i2c_master_bus_handle_t i2c_bus,
                             tca9535_config_t const* config) {
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "Handle is NULL");
    ESP_RETURN_ON_FALSE(i2c_bus, ESP_ERR_INVALID_ARG, TAG, "I2C bus handle is NULL");
    ESP_RETURN_ON_FALSE(config, ESP_ERR_INVALID_ARG, TAG, "Configuration is NULL");
    ESP_RETURN_ON_FALSE(
        config->i2c_address >= TCA9535_I2C_ADDRESS_BASE && config->i2c_address <= TCA9535_I2C_ADDRESS_MAX,
        ESP_ERR_INVALID_ARG, TAG, "Invalid I2C address 0x%02X", config->i2c_address);
    ESP_RETURN_ON_FALSE(config->scl_speed_hz <= TCA9535_I2C_MAX_SPEED_HZ, ESP_ERR_INVALID_ARG, TAG,
                        "I2C clock frequency above 400 kHz");
    ESP_RETURN_ON_FALSE(config->interrupt_pin == GPIO_NUM_NC || GPIO_IS_VALID_GPIO(config->interrupt_pin),
                        ESP_ERR_INVALID_ARG, TAG, "Invalid interrupt pin");

    memset(handle, 0, sizeof(tca9535_handle_t));
    handle->interrupt_pin = config->interrupt_pin;
    handle->timeout_ms    = (config->timeout_ms == 0) ? TCA9535_DEFAULT_TIMEOUT_MS : config->timeout_ms;

    esp_err_t res = i2c_master_probe(i2c_bus, config->i2c_address, handle->timeout_ms);
    if (res != ESP_OK) {
        return ESP_ERR_NOT_FOUND;
    }

    handle->mutex = xSemaphoreCreateMutex();
    if (handle->mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = config->i2c_address,
        .scl_speed_hz    = (config->scl_speed_hz == 0) ? TCA9535_DEFAULT_SPEED_HZ : config->scl_speed_hz,
    };
    res = i2c_master_bus_add_device(i2c_bus, &dev_cfg, &handle->dev_handle);
    if (res != ESP_OK) {
        handle->dev_handle = NULL;
        tca9535_free(handle);
        return res;
    }

    // Load the current register state, the device keeps it while powered
    res = tca9535_read_reg16(handle, TCA9535_REG_OUTPUT_PORT0, &handle->output);
    if (res == ESP_OK) res = tca9535_read_reg16(handle, TCA9535_REG_POLARITY_PORT0, &handle->polarity);
    if (res == ESP_OK) res = tca9535_read_reg16(handle, TCA9535_REG_CONFIG_PORT0, &handle->config);
    // Reading the input ports also releases a pending interrupt
    if (res == ESP_OK) res = tca9535_read_reg16(handle, TCA9535_REG_INPUT_PORT0, &handle->last_input);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read registers: %s", esp_err_to_name(res));
        tca9535_free(handle);
        return res;
    }

    if (handle->interrupt_pin != GPIO_NUM_NC) {
        // INT is an open-drain output, it needs an external pull-up resistor
        gpio_config_t int_pin_cfg = {
            .pin_bit_mask = BIT64(handle->interrupt_pin),
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_NEGEDGE,
        };
        res = gpio_config(&int_pin_cfg);
        if (res != ESP_OK) {
            tca9535_free(handle);
            return res;
        }

        handle->interrupt_semaphore = xSemaphoreCreateBinary();
        if (handle->interrupt_semaphore == NULL) {
            tca9535_free(handle);
            return ESP_ERR_NO_MEM;
        }

        res = gpio_isr_handler_add(handle->interrupt_pin, tca9535_interrupt_handler, (void*)handle);
        if (res != ESP_OK) {
            ESP_LOGE(TAG, "Failed to add interrupt handler (is the GPIO ISR service installed?)");
            vSemaphoreDelete(handle->interrupt_semaphore);
            handle->interrupt_semaphore = NULL;
            tca9535_free(handle);
            return res;
        }

        uint32_t stack_size =
            (config->task_stack_size == 0) ? TCA9535_DEFAULT_TASK_STACK_SIZE : config->task_stack_size;
        if (xTaskCreate(tca9535_interrupt_thread_entry, "tca9535", stack_size, (void*)handle, config->task_priority,
                        &handle->interrupt_handler_thread) != pdPASS) {
            handle->interrupt_handler_thread = NULL;
            tca9535_free(handle);
            return ESP_ERR_NO_MEM;
        }

        // Inputs that changed between the first read and enabling the interrupt pulled
        // INT low without an edge being seen: let the task check once
        xSemaphoreGive(handle->interrupt_semaphore);
    }

    return ESP_OK;
}

esp_err_t tca9535_deinitialize(tca9535_handle_t* handle) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");

    if (handle->interrupt_handler_thread != NULL) {
        ESP_RETURN_ON_FALSE(xTaskGetCurrentTaskHandle() != handle->interrupt_handler_thread, ESP_ERR_INVALID_STATE, TAG,
                            "Can not deinitialize from the interrupt callback");
        handle->task_stop_waiter = xTaskGetCurrentTaskHandle();
        handle->task_stop        = true;
        xSemaphoreGive(handle->interrupt_semaphore);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        handle->interrupt_handler_thread = NULL;
    }

    tca9535_free(handle);
    return ESP_OK;
}

esp_err_t tca9535_set_interrupt_callback(tca9535_handle_t* handle, tca9535_cb_t callback, void* user_data) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    handle->interrupt_callback           = NULL;
    handle->interrupt_callback_user_data = user_data;
    handle->interrupt_callback           = callback;
    xSemaphoreGive(handle->mutex);
    return ESP_OK;
}

// Inputs

esp_err_t tca9535_get_inputs(tca9535_handle_t* handle, uint16_t* out_inputs) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    ESP_RETURN_ON_FALSE(out_inputs, ESP_ERR_INVALID_ARG, TAG, "Output argument is NULL");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    // The previous state used by the interrupt task (last_input) is not updated here, so
    // that the interrupt callback still reports changes that this read acknowledged
    esp_err_t res = tca9535_read_reg16(handle, TCA9535_REG_INPUT_PORT0, out_inputs);
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t tca9535_get_input(tca9535_handle_t* handle, uint8_t pin, bool* out_level) {
    ESP_RETURN_ON_FALSE(pin < TCA9535_NUM_PINS, ESP_ERR_INVALID_ARG, TAG, "Invalid pin");
    ESP_RETURN_ON_FALSE(out_level, ESP_ERR_INVALID_ARG, TAG, "Output argument is NULL");
    uint16_t inputs = 0;
    ESP_RETURN_ON_ERROR(tca9535_get_inputs(handle, &inputs), TAG, "Failed to read input ports");
    *out_level = (inputs & TCA9535_PIN_MASK(pin)) != 0;
    return ESP_OK;
}

// Outputs

esp_err_t tca9535_set_outputs_masked(tca9535_handle_t* handle, uint16_t mask, uint16_t value) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    uint16_t  output = (handle->output & ~mask) | (value & mask);
    esp_err_t res    = tca9535_update_reg16(handle, TCA9535_REG_OUTPUT_PORT0, &handle->output, output);
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t tca9535_set_outputs(tca9535_handle_t* handle, uint16_t outputs) {
    return tca9535_set_outputs_masked(handle, 0xFFFF, outputs);
}

esp_err_t tca9535_set_output(tca9535_handle_t* handle, uint8_t pin, bool level) {
    ESP_RETURN_ON_FALSE(pin < TCA9535_NUM_PINS, ESP_ERR_INVALID_ARG, TAG, "Invalid pin");
    return tca9535_set_outputs_masked(handle, TCA9535_PIN_MASK(pin), level ? 0xFFFF : 0x0000);
}

esp_err_t tca9535_get_outputs(tca9535_handle_t* handle, uint16_t* out_outputs) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    ESP_RETURN_ON_FALSE(out_outputs, ESP_ERR_INVALID_ARG, TAG, "Output argument is NULL");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    *out_outputs = handle->output;
    xSemaphoreGive(handle->mutex);
    return ESP_OK;
}

// Direction

esp_err_t tca9535_set_directions(tca9535_handle_t* handle, uint16_t input_mask) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = tca9535_update_reg16(handle, TCA9535_REG_CONFIG_PORT0, &handle->config, input_mask);
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t tca9535_set_direction(tca9535_handle_t* handle, uint8_t pin, tca9535_direction_t direction) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    ESP_RETURN_ON_FALSE(pin < TCA9535_NUM_PINS, ESP_ERR_INVALID_ARG, TAG, "Invalid pin");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    uint16_t config = handle->config;
    if (direction == TCA9535_DIRECTION_INPUT) {
        config |= TCA9535_PIN_MASK(pin);
    } else {
        config &= ~TCA9535_PIN_MASK(pin);
    }
    esp_err_t res = tca9535_update_reg16(handle, TCA9535_REG_CONFIG_PORT0, &handle->config, config);
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t tca9535_get_directions(tca9535_handle_t* handle, uint16_t* out_input_mask) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    ESP_RETURN_ON_FALSE(out_input_mask, ESP_ERR_INVALID_ARG, TAG, "Output argument is NULL");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    *out_input_mask = handle->config;
    xSemaphoreGive(handle->mutex);
    return ESP_OK;
}

// Polarity inversion

esp_err_t tca9535_set_polarity_inversion(tca9535_handle_t* handle, uint16_t inverted_mask) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = tca9535_update_reg16(handle, TCA9535_REG_POLARITY_PORT0, &handle->polarity, inverted_mask);
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t tca9535_get_polarity_inversion(tca9535_handle_t* handle, uint16_t* out_inverted_mask) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    ESP_RETURN_ON_FALSE(out_inverted_mask, ESP_ERR_INVALID_ARG, TAG, "Output argument is NULL");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    *out_inverted_mask = handle->polarity;
    xSemaphoreGive(handle->mutex);
    return ESP_OK;
}

// Raw register access

esp_err_t tca9535_read_register(tca9535_handle_t* handle, uint8_t reg, uint8_t* out_value) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    ESP_RETURN_ON_FALSE(reg <= TCA9535_REG_LAST, ESP_ERR_INVALID_ARG, TAG, "Invalid register");
    ESP_RETURN_ON_FALSE(out_value, ESP_ERR_INVALID_ARG, TAG, "Output argument is NULL");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = tca9535_read_reg8(handle, reg, out_value);
    if (res == ESP_OK) {
        uint16_t* shadow = tca9535_shadow_for_reg(handle, reg);
        if (shadow != NULL) {
            tca9535_shadow_update_byte(shadow, reg, *out_value);
        }
    }
    xSemaphoreGive(handle->mutex);
    return res;
}

esp_err_t tca9535_write_register(tca9535_handle_t* handle, uint8_t reg, uint8_t value) {
    ESP_RETURN_ON_FALSE(handle && handle->mutex, ESP_ERR_INVALID_ARG, TAG, "Handle not initialized");
    ESP_RETURN_ON_FALSE(reg <= TCA9535_REG_LAST, ESP_ERR_INVALID_ARG, TAG, "Invalid register");
    ESP_RETURN_ON_FALSE(reg >= TCA9535_REG_OUTPUT_PORT0, ESP_ERR_INVALID_ARG, TAG, "Input ports are read only");
    xSemaphoreTake(handle->mutex, portMAX_DELAY);
    esp_err_t res = tca9535_write_reg8(handle, reg, value);
    if (res == ESP_OK) {
        uint16_t* shadow = tca9535_shadow_for_reg(handle, reg);
        if (shadow != NULL) {
            tca9535_shadow_update_byte(shadow, reg, value);
        }
    }
    xSemaphoreGive(handle->mutex);
    return res;
}
