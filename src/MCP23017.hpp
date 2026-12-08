#ifndef I2CIP_MCP23017_H_
#define I2CIP_MCP23017_H_

#include <Arduino.h>

#include <I2CIP.h>

#include <DebugJson.h>

// #define MCP23018_BANK 1 // Uncomment if IOCON.BANK = 1
#define MCP23018_USE_OLAT 1 // Uncomment to use OLAT instead of GPIO for output

// Registers
#ifndef MCP23XXX_REGISTERS
#define MCP23XXX_REGISTERS 1
#ifdef MCP23018_BANK
#define MCP23XXX_IODIR    (uint8_t)0x00   //!< I/O direction register
#define MCP23XXX_IPOL     (uint8_t)0x01    //!< Input polarity register
#define MCP23XXX_GPINTEN  (uint8_t)0x02 //!< Interrupt-on-change control register
#define MCP23XXX_DEFVAL   (uint8_t)0x03 //!< Default compare register for interrupt-on-change
#define MCP23XXX_INTCON   (uint8_t)0x04 //!< Interrupt control register
#define MCP23XXX_IOCON    (uint8_t)0x05  //!< Configuration register
#define MCP23XXX_GPPU     (uint8_t)0x06   //!< Pull-up resistor configuration register
#define MCP23XXX_INTF     (uint8_t)0x07   //!< Interrupt flag register
#define MCP23XXX_INTCAP   (uint8_t)0x08 //!< Interrupt capture register
#define MCP23XXX_GPIO     (uint8_t)0x09   //!< Port register
#define MCP23XXX_OLAT     (uint8_t)0x0A   //!< Output latch register
#define I2CIP_MCP23017_BANKJUMP     (uint8_t)0xA
#else
#define MCP23XXX_IODIR    (uint8_t)0x00   //!< I/O direction register
#define MCP23XXX_IPOL     (uint8_t)0x02    //!< Input polarity register
#define MCP23XXX_GPINTEN  (uint8_t)0x04 //!< Interrupt-on-change control register
#define MCP23XXX_DEFVAL   (uint8_t)0x06 //!< Default compare register for interrupt-on-change
#define MCP23XXX_INTCON   (uint8_t)0x08 //!< Interrupt control register
#define MCP23XXX_IOCON    (uint8_t)0x0A  //!< Configuration register
#define MCP23XXX_GPPU     (uint8_t)0x0C   //!< Pull-up resistor configuration register
#define MCP23XXX_INTF     (uint8_t)0x0E   //!< Interrupt flag register
#define MCP23XXX_INTCAP   (uint8_t)0x10 //!< Interrupt capture register
#define MCP23XXX_GPIO     (uint8_t)0x12   //!< Port register
#define MCP23XXX_OLAT     (uint8_t)0x14   //!< Output latch register
#define I2CIP_MCP23017_BANKJUMP     (uint8_t)0x1
#endif
#endif

// #define I2CIP_MCP23017_SIZE     100   // MCP23017 size in bytes
#define I2CIP_MCP23XXX_ADDRESS     32    // MCP23017 address (0x20-0x27)
// #define I2CIP_MCP23017_TIMEOUT  1000   // If we're going to crash on a module ping fail, we should wait a bit

// #define I2CIP_MCP23017_ID       "MCP23017"
// #define I2CIP_MCP23017_USEPULLUPS true // Uncomment to enable pullups

class MCP23017;

// Future-Proofing ;)
// namespace ControlSystemsOS {
//   class Linker;
// }

// const char i2cip_mcp23017_id_progmem[] PROGMEM = {I2CIP_MCP23017_ID};

using namespace I2CIP;

typedef uint16_t i2cip_mcp23017_t;
typedef uint16_t i2cip_mcp23017_bitmask_t;

typedef enum { PIN_A0 = 0, PIN_A1 = 1, PIN_A2 = 2, PIN_A3 = 3, PIN_A4 = 4, PIN_A5 = 5, PIN_A6 = 6, PIN_A7 = 7, PIN_B0 = 8, PIN_B1 = 9, PIN_B2 = 10, PIN_B3 = 11, PIN_B4 = 12, PIN_B5 = 13, PIN_B6 = 14, PIN_B7 = 15 } i2cip_mcp23017_pinsel_t;

// Default/NOP behaviour: output all off (0, 0)

// class MCP23017_Pin : public IOInterface<i2cip_state_pin_t, i2cip_mcp23017_pinsel_t, i2cip_state_pin_t, i2cip_mcp23017_pinsel_t> {
//   I2CIP_INPUT_USE_TOSTRING(i2cip_state_pin_t, "%u");
//   I2CIP_INPUT_ADD_PRINTCACHE(i2cip_state_pin_t, value == PIN_UNDEF ? "???" : (value == PIN_ON ? "ON" : "OFF")); // Hack
//   private:
//     MCP23017* const mcp;
//     const i2cip_mcp23017_pinsel_t pin;
//     const i2cip_state_pin_t failsafe;
//     friend class MCP23017;
//     MCP23017_Pin(MCP23017* that, i2cip_mcp23017_pinsel_t pin, i2cip_state_pin_t failsafe = PIN_OFF) : IOInterface<i2cip_state_pin_t, i2cip_mcp23017_pinsel_t, i2cip_state_pin_t, i2cip_mcp23017_pinsel_t>(nullptr), pin(pin), mcp(that), failsafe(failsafe) { }
  
//   public:
//     static MCP23017_Pin* factory(MCP23017* that, i2cip_mcp23017_pinsel_t pin, i2cip_state_pin_t failsafe = PIN_OFF) { return new MCP23017_Pin(that, pin, failsafe); }
//     i2cip_errorlevel_t get(i2cip_state_pin_t& dest, const i2cip_mcp23017_pinsel_t& args) override;
//     i2cip_errorlevel_t set(const i2cip_state_pin_t& value, const i2cip_mcp23017_pinsel_t& args) override;

//     void clearCache(void) override { setCache(PIN_UNDEF); }
//     void resetFailsafe(void) override { setValue(failsafe); }
//     const i2cip_mcp23017_pinsel_t& getDefaultA(void) const override { return pin; }
//     const i2cip_mcp23017_pinsel_t& getDefaultB(void) const override { return pin; }
// };

class MCP23017 : public Device, public IOInterface<i2cip_mcp23017_t, i2cip_mcp23017_bitmask_t, i2cip_mcp23017_t, i2cip_mcp23017_bitmask_t> {
  I2CIP_DEVICE_CLASS_BUNDLE(MCP23017);

  I2CIP_OUTPUT_USE_FAILSAFE(i2cip_mcp23017_t, i2cip_mcp23017_bitmask_t);

  I2CIP_OUTPUT_USE_TOSTRING(i2cip_mcp23017_t, "0x%04X");

  I2CIP_INPUT_USE_RESET(i2cip_mcp23017_t, i2cip_mcp23017_bitmask_t);

  I2CIP_INPUT_USE_TOSTRING(i2cip_mcp23017_t, "%u"); // JSON-friendly

  I2CIP_INPUT_ADD_PRINTCACHE(i2cip_mcp23017_t, "0x%04X"); // HEX


  private:
    // MCP23017(i2cip_fqa_t fqa) : Device(fqa, i2cip_mcp23017_id_progmem, _id), IOInterface<i2cip_mcp23017_t, i2cip_mcp23017_bitmask_t, i2cip_mcp23017_t, i2cip_mcp23017_bitmask_t>((Device*)this) { }

    uint16_t readBuffer = 0x00;

    // MCP23017_Pin* pins[16] = { nullptr };

    // friend class MCP23017_Pin;

  // protected:
  i2cip_errorlevel_t getIODIR(i2cip_mcp23017_t& dest);
  i2cip_errorlevel_t setIODIR(const i2cip_mcp23017_t& value);

    // i2cip_errorlevel_t getGPPU(i2cip_mcp23017_t& dest);
    // i2cip_errorlevel_t setGPPU(const i2cip_mcp23017_t& value);
  public:
    MCP23017(i2cip_fqa_t fqa, const i2cip_id_t& id);

    ~MCP23017();

    // i2cip_errorlevel_t readContents(uint8_t* dest, size_t& num_read, size_t max_read = I2CIP_MCP23017_SIZE);

    /**
     * Read a section from MCP23017.
     * @param dest Destination heap (pointer reassigned, not overwritten)
     * @param args Number of bytes to read
     **/
    i2cip_errorlevel_t get(i2cip_mcp23017_t& dest, const i2cip_mcp23017_bitmask_t& args) override;
  
    /**
     * Write to a section of MCP23017.
     * @param value Value to write (null-terminated)
     * @param args Number of bytes to write
     **/
    i2cip_errorlevel_t set(const i2cip_mcp23017_t& value, const i2cip_mcp23017_bitmask_t& args) override;

    // MCP23017_Pin* operator[](i2cip_mcp23017_pinsel_t pin) { if (pins[pin] == nullptr) { pins[pin] = MCP23017_Pin::factory(this, pin); } return pins[pin]; }

    // static const char* getID() { return MCP23017::_id; }
};

// Frequency = (11 * LPM)
#define I2CIP_WATERFLOW_PULSES_PER_LPM (float(1)/11)
#define I2CIP_WATERFLOW_MASK_RESET 0b1000000000000000 // Pin 15 (GPB7)
#define I2CIP_WATERFLOW_MASK_PULSES 0xFF // Port A pins for pulse counting

class WaterFlow : public InputInterface<float, void*> {
  I2CIP_INPUT_USE_TOSTRING(float, "{\"flow\":%.2f}");
  I2CIP_INPUT_ADD_PRINTCACHE(float, "%.2f L/min");

  private:
    MCP23017* mcp;

    void resetPulses(void) {
      // Reset pulse count logic here
    }

  public:
    WaterFlow(MCP23017* mcp) : mcp(mcp) { }

    float pulsesToFlow(uint16_t pulses, float timeMinutes) {
      // Convert pulses to flow rate in L/min
      return pulses * I2CIP_WATERFLOW_PULSES_PER_LPM / timeMinutes;
    }

    i2cip_errorlevel_t pulseReset() {
      if (mcp == nullptr) return I2CIP::I2CIP_ERR_SOFT;

      i2cip_errorlevel_t errlev = mcp->set(I2CIP_WATERFLOW_MASK_RESET, I2CIP_WATERFLOW_MASK_RESET);
      I2CIP_ERR_BREAK(errlev);

      delayMicroseconds(10);

      errlev = mcp->set(0, I2CIP_WATERFLOW_MASK_RESET);
      return errlev;
    }

    i2cip_errorlevel_t get(float& dest, void* const& args = nullptr) override {
      if (mcp == nullptr) return I2CIP::I2CIP_ERR_SOFT;

      unsigned long now = millis();

      // Read pulse count from MCP23017 (example, actual implementation may vary)
      InputInterface<i2cip_mcp23017_t, i2cip_mcp23017_bitmask_t>* mcpInput = (InputInterface<i2cip_mcp23017_t, i2cip_mcp23017_bitmask_t>*)mcp;

      unsigned long lastRX = mcpInput->getLastRX();
      float minutes = (millis() - lastRX) / 1000.0 / 60.0;

      i2cip_mcp23017_bitmask_t mask = I2CIP_WATERFLOW_MASK_PULSES;
      i2cip_errorlevel_t errlev = mcpInput->get((const void*)&mask); // Read port A pins
      DebugJsonOut.println(I2CIP::deviceOperationMessage(this->mcp->getFQA(), this->mcp->getID(), errlev, millis() - now, String(mcpInput->getCache(), BIN).c_str()));
      I2CIP_ERR_BREAK(errlev);

      uint8_t pulses = mcpInput->getCache() & I2CIP_WATERFLOW_MASK_PULSES;

      errlev = pulseReset();
      I2CIP_ERR_BREAK(errlev);

      dest = pulsesToFlow(pulses, minutes);
      return errlev;
    }

    void* const& getDefaultA(void) const override {
      static void* defaultArgs = nullptr;
      return defaultArgs;
    }
};

#endif