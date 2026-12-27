# TCA9535 component

This component implements a driver for the Texas Instruments TCA9535 16-bit I2C IO expander
with interrupt output.

## Features

- All 16 pins usable as input or output, configured per pin or per 16-bit mask
- Polarity inversion of inputs
- Single-transaction 16-bit reads and writes of the register pairs
- Cached copies of the output, polarity and configuration registers, so single pins can be
  changed without a read-modify-write over I2C
- Optional interrupt handling: a task reads the inputs after every falling edge on the `INT`
  pin and calls a callback with the new input state and the pins that changed
- Raw register access
- Thread safe

Pin numbering: pins 0 to 7 are P00 to P07, pins 8 to 15 are P10 to P17. In 16-bit values,
bit n is pin n.

## Usage

```c
#include "tca9535.h"

static tca9535_handle_t expander;

static void on_change(tca9535_handle_t* handle, uint16_t inputs, uint16_t changed, void* user_data) {
    // inputs: current input state, changed: pins that changed since the previous read
}

void example(i2c_master_bus_handle_t i2c_bus) {
    gpio_install_isr_service(0);  // Needed when an interrupt pin is used

    tca9535_config_t config = {
        .i2c_address   = 0x20,  // A2 = A1 = A0 = GND
        .scl_speed_hz  = 400000,
        .interrupt_pin = GPIO_NUM_1,  // Or GPIO_NUM_NC
        .task_priority = 5,
    };
    ESP_ERROR_CHECK(tca9535_initialize(&expander, i2c_bus, &config));
    ESP_ERROR_CHECK(tca9535_set_interrupt_callback(&expander, on_change, NULL));

    // P00 to P07 inputs, P10 to P17 outputs
    ESP_ERROR_CHECK(tca9535_set_directions(&expander, 0x00FF));
    ESP_ERROR_CHECK(tca9535_set_output(&expander, TCA9535_PIN_P10, true));

    uint16_t inputs;
    ESP_ERROR_CHECK(tca9535_get_inputs(&expander, &inputs));
}
```

The driver does not reset the device on initialization: the TCA9535 has no reset pin and
keeps its registers while it is powered, so the current register state is loaded instead.
Configure the directions, outputs and polarity explicitly if the application depends on them.

The `INT` output of the TCA9535 is open drain and needs an external pull-up resistor.

## Add to project

The release versions of this project are uploaded to the [ESP component registry](https://components.espressif.com/).

You can add them to your project via `idf.py add-dependency`, e.g.

```
    idf.py add-dependency "nicolaielectronics/tca9535"
```

## License

The contents of this repository are made available under the terms of the MIT license, see
[LICENSE](LICENSE) for the full license text.
