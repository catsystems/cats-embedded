/// Copyright (C) 2020, 2026 Control and Telemetry Systems GmbH
///
/// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include "drivers/gpio.hpp"
#include "drivers/spi.hpp"
#include "util/log.h"

#include <cstdint>
#include <cstring>

namespace sensor {

class Lsm6dso32 {
 public:
  /** Constructor
   *
   * @param spi reference the the SPI interface @injected
   * @param cs reference the the chip select output pin @injected
   */
  Lsm6dso32(driver::Spi& spi, driver::OutputPin& cs) : m_spi{spi}, m_cs{cs} { m_cs.SetHigh(); }

  /** Initialize the sensor
   *
   * @return true on success
   */
  [[nodiscard]] bool Init() {
    uint8_t temp = 0U;
    // First check the WHO AM I register to determine if sensor responds
    if (!ReadRegister(static_cast<uint8_t>(Register::kWhoAmI), &temp, 1U) || temp != 0x6CU) {
      return false;
    }

    // Configure Accelerometer
    temp = static_cast<uint8_t>(ImuOdr::kOdr104Hz) | static_cast<uint8_t>(AccelerometerFs::kFs32G);
    if (!Configure(Register::kCtrl1Xl, temp)) {
      return false;
    }

    // Configure Gyroscope
    temp = static_cast<uint8_t>(ImuOdr::kOdr104Hz) | static_cast<uint8_t>(GyroscopeFs::kFs2000Dps);
    return Configure(Register::kCtrl2G, temp);
  }

  /** Read raw gyroscope data from the sensor
   *
   * @param data pointer to write the raw data to, needs to be of size 3!
   */
  [[nodiscard]] bool ReadGyroRaw(int16_t* data) {
    // The bit representation inside the imu is exactly the same order as the int16 data register, therefore we want to
    // reinterpret cast the data
    // NOLINTNEXTLINE
    return ReadRegister(static_cast<uint8_t>(Register::kOutXLG), reinterpret_cast<uint8_t*>(data), 6U);
  }

  /** Read raw accelerometer data from the sensor
   *
   * @param data pointer to write the raw data to, needs to be of size 3!
   */
  [[nodiscard]] bool ReadAccelRaw(int16_t* data) {
    // The bit representation inside the imu is exactly the same order as the int16 data register, therefore we want to
    // reinterpret cast the data
    // NOLINTNEXTLINE
    return ReadRegister(static_cast<uint8_t>(Register::kOutXLA), reinterpret_cast<uint8_t*>(data), 6U);
  }

 private:
  /** Read data from a register of the IMU
   *
   * @param reg register to read
   * @param data pointer to data to store
   * @param length length of read data
   */
  [[nodiscard]] bool ReadRegister(const uint8_t reg, uint8_t* const data, const size_t length) {
    // Set the read flag of the register
    uint8_t read_reg = reg | static_cast<uint8_t>(0x80U);
    // Read from the sensor
    m_cs.SetLow();
    const bool ok = m_spi.Transfer(&read_reg, 1U) && m_spi.Receive(data, length);
    m_cs.SetHigh();
    return ok;
  }

  /// Scoped sensor register enum
  enum class Register : uint8_t {
    kWhoAmI = 0x0F,
    kCtrl1Xl = 0x10,
    kCtrl2G = 0x11,
    kOutXLG = 0x22,
    kOutXLA = 0x28,
  };

  bool Configure(Register reg, uint8_t value) {
    uint8_t command[]{static_cast<uint8_t>(reg), value};
    m_cs.SetLow();
    const bool sent = m_spi.Transfer(command, sizeof(command));
    m_cs.SetHigh();
    uint8_t actual{};
    return sent && ReadRegister(command[0], &actual, 1U) && actual == value;
  }

  /// Scoped sensor output data rate enum
  enum class ImuOdr : uint8_t {
    kOdr1Hz6 = 0xB0,
    kOdr12Hz5 = 0x10,
    kOdr26Hz = 0x20,
    kOdr52Hz = 0x30,
    kOdr104Hz = 0x40,
    kOdr208Hz = 0x50,
    kOdr416Hz = 0x60,
    kOdr833Hz = 0x70,
    kOdr1kHz66 = 0x80,
    kOdr3kHz33 = 0x90,
    kOdr6kHz66 = 0xA0,
  };

  /// Scoped accelerometer full scale enum
  enum class AccelerometerFs : uint8_t {
    kFs4G = 0x00,
    kFs8G = 0x08,
    kFs16G = 0x0C,
    kFs32G = 0x04,
  };

  /// Scoped gyroscope full scale enum
  enum class GyroscopeFs : uint8_t {
    kFs250Dps = 0x00,
    kFs500Dps = 0x04,
    kFs1000Dps = 0x08,
    kFs2000Dps = 0x0C,
  };

  /// Reference to the spi interface
  driver::Spi& m_spi;
  /// Reference to the chip select pin
  driver::OutputPin& m_cs;
};

}  // namespace sensor
