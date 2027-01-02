#pragma once

#include <functional>

#include "base_peripheral.hpp"

namespace espp {
/**
 * Class for communicating with and controlling a MCP23X17 (23017, 23S17) GPIO
 * expander including interrupt configuration.
 *
 * \section mcp23x17_ex1 MCP23x17 Example
 * \snippet mcp23x17_example.cpp mcp23x17 example
 */
class Mcp23x17 : public BasePeripheral<> {
public:
  static constexpr uint8_t DEFAULT_ADDRESS =
      0b0100000; ///< Lower 3 bits are A2, A1, A0 pins on the chip.

  /**
   * The two GPIO ports the MCP23x17 has.
   */
  enum class Port {
    PORT0, ///< Port 0
    PORT1  ///< Port 1
  };

  /**
   * @brief Configuration information for the Mcp23x17.
   */
  struct Config {
    uint8_t device_address = DEFAULT_ADDRESS; ///< I2C address of this device.
    uint8_t port_0_direction_mask = 0x00;     ///< Direction mask (1 = input) for port 0 / A
    uint8_t port_0_interrupt_mask = 0x00;     ///< Interrupt mask (1 = interrupt) for port 0 / A
    uint8_t port_1_direction_mask = 0x00;     ///< Direction mask (1 = input) for port 1 / B
    uint8_t port_1_interrupt_mask = 0x00;     ///< Interrupt mask (1 = interrupt) for port 1 / B
    BasePeripheral::write_fn write;           ///< Function to write to the device.
    BasePeripheral::read_register_fn
        read_register;     ///< Function to read bytes at a register address from the device.
    bool auto_init = true; ///< True if the device should be initialized on
                           ///< construction.
    Logger::Verbosity log_level{Logger::Verbosity::WARN}; ///< Log verbosity for the component.
  };

  /**
   * @brief Construct the Mcp23x17 and configure it.
   * @param config Config structure for configuring the MCP23X17
   */
  explicit Mcp23x17(const Config &config)
      : BasePeripheral({.address = config.device_address,
                        .write = config.write,
                        .read_register = config.read_register},
                       "Mcp23x17", config.log_level)
      , port_0_direction_mask_(config.port_0_direction_mask)
      , port_0_interrupt_mask_(config.port_0_interrupt_mask)
      , port_1_direction_mask_(config.port_1_direction_mask)
      , port_1_interrupt_mask_(config.port_1_interrupt_mask) {
    if (config.auto_init) {
      std::error_code ec;
      initialize(ec); // logs an error
    }
  }

  /**
   * @brief Initialize the device.
   * @param ec Error code to set if there is an error.
   */
  void initialize(std::error_code &ec) {
    init(ec);
    if (ec) {
      logger_.error("Failed to initialize: {}", ec.message());
    }
  }

  /**
   * @brief Read the pin values on the provided port.
   * @param port The Port for which to read the pins
   * @param ec Error code to set if there is an error.
   * @return The pin values as an 8 bit mask.
   */
  uint8_t get_pins(Port port, std::error_code &ec) {
    auto addr = port == Port::PORT0 ? Registers::GPIOA : Registers::GPIOB;
    auto val = read_u8_from_register((uint8_t)addr, ec);
    if (ec) {
      logger_.error("Failed to read pins: {}", ec.message());
      return 0;
    }
    return val;
  }

  /**
   * @brief Read the pin values on both Port A and Port B.
   * @param ec Error code to set if an error occurs.
   * @return The pin values as a 16 bit mask (PA_0 lsb, PB_7 msb).
   */
  uint16_t get_pins(std::error_code &ec) {
    std::lock_guard<std::recursive_mutex> lock(base_mutex_);
    uint16_t p0 = read_u8_from_register((uint8_t)Registers::GPIOA, ec);
    if (ec)
      return 0;
    uint16_t p1 = read_u8_from_register((uint8_t)Registers::GPIOB, ec);
    if (ec)
      return 0;
    return (p1 << 8) | p0;
  }

  /**
   * @brief Set the pin values on the provided port.
   * @param port The Port for which to set the pin outputs.
   * @param output The pin values as an 8 bit mask to set.
   * @param ec Error code to set if there is an error.
   */
  void set_pins(Port port, uint8_t output, std::error_code &ec) {
    auto addr = port == Port::PORT0 ? Registers::GPIOA : Registers::GPIOB;
    write_u8_to_register((uint8_t)addr, output, ec);
  }

  /**
   * @brief Get the pin state at the time of interrupt for the provided port.
   * @param port The port for which to get the pin states at time of capture.
   * @param ec Error code to set if there is an error.
   * @return An 8 bit mask of pin values for the provided port.
   */
  uint8_t get_interrupt_capture(Port port, std::error_code &ec) {
    auto addr = port == Port::PORT0 ? Registers::INTCAPA : Registers::INTCAPB;
    auto val = read_u8_from_register((uint8_t)addr, ec);
    if (ec) {
      logger_.error("Failed to read interrupt capture: {}", ec.message());
      return 0;
    }
    return val;
  }

  /**
   * @brief Configure the provided pins to interrupt on change.
   * @param port The port associated with the provided pin mask.
   * @param mask The pin mask to configure for interrupt (1=interrupt).
   * @param ec Error code to set if there is an error.
   */
  void set_interrupt_on_change(Port port, uint8_t mask, std::error_code &ec) {
    logger_.debug("Setting interrupt on change for {} pins {}", (uint8_t)port, mask);
    std::lock_guard<std::recursive_mutex> lock(base_mutex_);
    // compare the pins with what they were before, and not with DEFVAL, as
    // set_interrupt_on_value() may have set them up (the chip keeps that as long
    // as it has power). All pins of the port, as GPINTEN is written for all too
    auto addr = port == Port::PORT0 ? Registers::INTCONA : Registers::INTCONB;
    write_u8_to_register((uint8_t)addr, 0, ec);
    if (ec) {
      logger_.error("Failed to set pin interrupt on change: {}", ec.message());
      return;
    }
    addr = port == Port::PORT0 ? Registers::GPINTENA : Registers::GPINTENB;
    write_u8_to_register((uint8_t)addr, mask, ec);
  }

  /**
   * @brief Configure the provided pins to interrupt on value.
   * @param port The port associated with the provided pin mask.
   * @param pin_mask The pin mask to configure for interrupt (1=interrupt).
   * @param val_mask The normal level of the pins. A pin interrupts while it has
   *        the opposite one.
   * @param ec Error code to set if there is an error.
   */
  void set_interrupt_on_value(Port port, uint8_t pin_mask, uint8_t val_mask, std::error_code &ec) {
    logger_.debug("Setting interrupt on value for {} pins {} to {}", (uint8_t)port, pin_mask,
                  val_mask);
    std::lock_guard<std::recursive_mutex> lock(base_mutex_);
    // set the pin to enable interrupt
    auto addr = port == Port::PORT0 ? Registers::GPINTENA : Registers::GPINTENB;
    write_u8_to_register((uint8_t)addr, pin_mask, ec);
    if (ec) {
      logger_.error("Failed to enable interrupt: {}", ec.message());
      return;
    }

    // set the pin to interrupt on comparison to defval register
    addr = port == Port::PORT0 ? Registers::INTCONA : Registers::INTCONB;
    write_u8_to_register((uint8_t)addr, pin_mask, ec);
    if (ec) {
      logger_.error("Failed to set pin interrupt on comparison: {}", ec.message());
      return;
    }

    // set the defval register to be the value to compare against
    addr = port == Port::PORT0 ? Registers::DEFVALA : Registers::DEFVALB;
    write_u8_to_register((uint8_t)addr, val_mask, ec);
    if (ec) {
      logger_.error("Failed to set defval: {}", ec.message());
      return;
    }
  }

  /**
   * @brief Set the i/o direction for the pins according to mask.
   * @param port The port associated with the provided pin mask.
   * @param mask The mask indicating direction (1 = input)
   * @param ec Error code to set if there is an error.
   */
  void set_direction(Port port, uint8_t mask, std::error_code &ec) {
    logger_.debug("Setting direction for {} to {}", (uint8_t)port, mask);
    auto addr = port == Port::PORT0 ? Registers::IODIRA : Registers::IODIRB;
    write_u8_to_register((uint8_t)addr, mask, ec);
  }

  /**
   * @brief Set the input polarity for the pins according to mask.
   * @param port The port associated with the provided polarity mask.
   * @param mask Polarity mask for the pins, 1 -> invert the pin value.
   * @param ec Error code to set if there is an error.
   */
  void set_input_polarity(Port port, uint8_t mask, std::error_code &ec) {
    logger_.debug("Setting input polarity for {} to {}", (uint8_t)port, mask);
    auto addr = port == Port::PORT0 ? Registers::IOPOLA : Registers::IOPOLB;
    write_u8_to_register((uint8_t)addr, mask, ec);
  }

  /**
   * @brief Set the internal pull up (100 Kohm) for the port's pins.
   * @param port The port associated with the provided pull up mask.
   * @param mask Mask indicating which pins should be pulled up (1).
   * @param ec Error code to set if there is an error.
   */
  void set_pull_up(Port port, uint8_t mask, std::error_code &ec) {
    logger_.debug("Setting pull-up for {} to {}", (uint8_t)port, mask);
    auto addr = port == Port::PORT0 ? Registers::GPPUA : Registers::GPPUB;
    write_u8_to_register((uint8_t)addr, mask, ec);
  }

  /**
   * @brief Configure the interrupt mirroring for the MCP23x17.
   * @param mirror True if the interrupt pins should be internally connected,
   *        false otherwise.
   * @param ec Error code to set if there is an error.
   */
  void set_interrupt_mirror(bool mirror, std::error_code &ec) {
    logger_.debug("Setting interrupt mirror: {}", mirror);
    auto addr = (uint8_t)Registers::IOCON;
    if (mirror) {
      set_bits_in_register(addr, (1 << (int)ConfigBit::MIRROR), ec);
    } else {
      clear_bits_in_register(addr, (1 << (int)ConfigBit::MIRROR), ec);
    }
  }

  /**
   * @brief Set the polarity of the interrupt pins.
   * @param active_high True if it should be active-high, false for
   *        active-low (default).
   * @param ec Error code to set if there is an error.
   */
  void set_interrupt_polarity(bool active_high, std::error_code &ec) {
    logger_.debug("Setting interrupt polarity: {}", active_high);
    auto addr = (uint8_t)Registers::IOCON;
    if (active_high) {
      set_bits_in_register(addr, (1 << (int)ConfigBit::INTPOL), ec);
    } else {
      clear_bits_in_register(addr, (1 << (int)ConfigBit::INTPOL), ec);
    }
  }

protected:
  /**
   * @brief Register map for the MCP23X17
   */
  enum class Registers : uint8_t {
    IODIRA = 0x00,   ///< Direction (port A) 1 = input, 0 = output
    IODIRB = 0x01,   ///< Direction (port B) 1 = input, 0 = output
    IOPOLA = 0x02,   ///< Input polarity (port A) 1 = invert pin value
    IOPOLB = 0x03,   ///< Input polarity (port B) 1 = invert pin value
    GPINTENA = 0x04, ///< Interrupt on change control (port A) 1 enables GPIO input for interrupt on
                     ///< change event
    GPINTENB = 0x05, ///< Interrupt on change control (port B) 1 enables GPIO input for interrupt on
                     ///< change event
    DEFVALA = 0x06,  ///< Default compare register for interrupt on change (port A) - if enabled via
                     ///< GPINTEN and INTCON to compare against DEFVAL, an opposite value on the
                     ///< associated pin will cause an interrupt to occur.
    DEFVALB = 0x07,  ///< Default compare register for interrupt on change (port B) - if enabled via
                     ///< GPINTEN and INTCON to compare against DEFVAL, an opposite value on the
                     ///< associated pin will cause an interrupt to occur.
    INTCONA = 0x08,  ///< How the pin value is compared for interrupt on change (port A) - 1 =
                     ///< compare against DEFVAL, 0 = compare against previous.
    INTCONB = 0x09,  ///< How the pin value is compared for interrupt on change (port B) - 1 =
                     ///< compare against DEFVAL, 0 = compare against previous.
    IOCON = 0x0A, ///< Bit mask of control flags for configuring the device. BANK | MIRROR | SEQOP |
                  ///< DISSLW | HAEN | ODR | INTPOL | ---
    IOCON_0 = 0x0B, ///< Same as IOCON
    GPPUA = 0x0C,   ///< GPIO Pull Up (port A) - 1 = internal pull up with 100kOhm
    GPPUB = 0x0D,   ///< GPIO Pull Up (port B) - 1 = internal pull up with 100kOhm
    INTFA = 0x0E,   ///< Interrupt flag (port A) Indicates which pin caused the interrupt
    INTFB = 0x0F,   ///< Interrupt flag (port B) Indicates which pin caused the interrupt
    INTCAPA = 0x10, ///< Interrupt capture (port A) - state of the pins when the interrupt occurred;
                    ///< remains until interrupt cleared via reading INTCAP or GPIO
    INTCAPB = 0x11, ///< Interrupt capture (port B) - state of the pins when the interrupt occurred;
                    ///< remains until interrupt cleared via reading INTCAP or GPIO
    GPIOA = 0x12,   ///< GPIO register (port A) - value of the port
    GPIOB = 0x13,   ///< GPIO register (port B) - value of the port
    OLATA = 0x14,   ///< Output latch register (port A)
    OLATB = 0x15,   ///< Output latch register (port B)
  };

  enum class ConfigBit : int {
    INTPOL = 1, ///< Polarity of the INT pins (0 (default) = active low, 1 = active high)
    ODR = 2,    ///< Configures INT pin as open-drain output (1 = open drain, 0 = active driver)
    HAEN = 3,   ///< Hardware address enable (MCP23S17 only) (1 = enabled)
    DISSLW = 4, ///< Slew rate control for SDA output (1 = disabled)
    SEQOP = 5,  ///< 0 (default) = address pointer increments
    MIRROR =
        6,    ///< 0 (default) = INT pins are not connected; 1 = INT pins are internally connected.
    BANK = 7, ///< 0 (default) = registers are in same bank / sequential addresses; 1 = registers
              ///< associated with each port are separated into different banks
  };

  void init(std::error_code &ec) {
    set_direction(Port::PORT0, port_0_direction_mask_, ec);
    if (ec)
      return;
    set_direction(Port::PORT1, port_1_direction_mask_, ec);
    if (ec)
      return;
    set_interrupt_on_change(Port::PORT0, port_0_interrupt_mask_, ec);
    if (ec)
      return;
    set_interrupt_on_change(Port::PORT1, port_1_interrupt_mask_, ec);
  }

  uint8_t port_0_direction_mask_;
  uint8_t port_0_interrupt_mask_;
  uint8_t port_1_direction_mask_;
  uint8_t port_1_interrupt_mask_;
};
} // namespace espp
