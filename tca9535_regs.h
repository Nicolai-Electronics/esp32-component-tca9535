// SPDX-FileCopyrightText: 2026 Nicolai Electronics
// SPDX-License-Identifier: MIT

// Register map of the Texas Instruments TCA9535 16-bit I2C IO expander
// (datasheet SCPS201F, section 6.5.3 "Control Register and Command Byte")

#pragma once

// I2C address: 0b0100 A2 A1 A0
#define TCA9535_I2C_ADDRESS_BASE 0x20  // A2 = A1 = A0 = GND
#define TCA9535_I2C_ADDRESS_MAX  0x27  // A2 = A1 = A0 = VCC

// Maximum I2C clock frequency
#define TCA9535_I2C_MAX_SPEED_HZ 400000

// Register addresses (command byte)
//
// The registers come in pairs (port 0, port 1). After the first byte of a read or
// write, the device continues with the other register of the same pair, so a
// 16-bit value can be transferred in a single transaction starting at the port 0
// register.

#define TCA9535_REG_INPUT_PORT0    0x00  // Input port 0 (read only), reflects the pin levels
#define TCA9535_REG_INPUT_PORT1    0x01  // Input port 1 (read only), reflects the pin levels
#define TCA9535_REG_OUTPUT_PORT0   0x02  // Output port 0, default 0xFF
#define TCA9535_REG_OUTPUT_PORT1   0x03  // Output port 1, default 0xFF
#define TCA9535_REG_POLARITY_PORT0 0x04  // Polarity inversion port 0 (1 = inverted), default 0x00
#define TCA9535_REG_POLARITY_PORT1 0x05  // Polarity inversion port 1 (1 = inverted), default 0x00
#define TCA9535_REG_CONFIG_PORT0   0x06  // Configuration port 0 (1 = input, 0 = output), default 0xFF
#define TCA9535_REG_CONFIG_PORT1   0x07  // Configuration port 1 (1 = input, 0 = output), default 0xFF

#define TCA9535_REG_LAST TCA9535_REG_CONFIG_PORT1

// Power-on defaults
#define TCA9535_DEFAULT_OUTPUT   0xFFFF
#define TCA9535_DEFAULT_POLARITY 0x0000
#define TCA9535_DEFAULT_CONFIG   0xFFFF  // All pins are inputs
