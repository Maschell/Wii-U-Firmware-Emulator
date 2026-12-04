
#pragma once

#include "common/imagefile.h"
#include "hardware/i2c.h"

#include <cstdint>
#include <string>


class Hardware;


// 93C66 compatible serial EEPROM (Microwire, 256 x 16 bit) on the GPIO pins.
//
// With CS high the chip waits for a start bit (1) on DI, then takes a 2 bit
// opcode and an 8 bit address, all latched on the rising edge of SK. READ
// shifts out a dummy 0 and then the words from the address on, as long as
// SK keeps running (sequential read). WRITE, WRAL take 16 data bits; the
// programming cycle starts when CS goes low. After that, DO shows
// ready (1) / busy (0) while CS is high until the next start bit.
// Programming is instant here, so DO reads ready at once [V]. After power on
// writes are disabled until EWEN.
class SEEPROMController {
public:
	enum State {
		STANDBY,	// CS low
		START,		// CS high, waiting for the start bit
		COMMAND,	// receiving opcode and address
		READ,		// shifting out data
		WRITE,		// receiving data
		IGNORE		// rest of an instruction without data phase
	};
	
	SEEPROMController(const std::string &path, ImageFile::Mode mode);
	
	void reset();
	void set_cs(bool state);
	void clock();
	void write(bool value);
	bool read();
	
private:
	void handle_command();
	void program(int address, uint16_t value);
	
	State state;
	bool cs;
	bool din;
	bool dout;
	bool write_enable;
	bool ready;
	
	int bits;
	uint32_t shift;
	int command;
	int address;
	
	ImageFile image;
	uint16_t data[256];
};


// The 8 debug pins (GPIO 16-23). boot0, boot1 and IOSU put progress codes
// on them. minute uses them as a bit banged serial port [R: minute_minute
// source/serial.c]: per bit it writes the bit to pin 0, then the bit with
// the clock (pin 7) set; after 8 bits it writes 0x0F, 0x8F (end of byte).
// Bytes are its console text; 0 bytes are polls for serial input.
//
// Values that are not part of this protocol are logged as codes. The
// serial text is logged line by line, escape sequences removed.
class DebugPort {
public:
	void reset();
	void set(int bit, bool state);
	void update();

private:
	void receive(uint8_t byte);
	void flush();

	uint8_t value;
	uint8_t prev;
	int bits;
	uint8_t shift;
	bool escape;
	std::string line;
};


class GPIOGroup {
public:
	virtual void reset() = 0;
	virtual uint32_t read() = 0;
	virtual void write(int pin, bool state) = 0;

	// Called after all pins of one register write have been changed
	virtual void commit() {}
};


class GPIOCommon : public GPIOGroup {
public:
	enum Pin {
		PIN_EEPROM_CS = 10,
		PIN_EEPROM_SK = 11,
		PIN_EEPROM_DO = 12,
		PIN_EEPROM_DI = 13,
		PIN_DEBUG0 = 16,
		PIN_DEBUG1 = 17,
		PIN_DEBUG2 = 18,
		PIN_DEBUG3 = 19,
		PIN_DEBUG4 = 20,
		PIN_DEBUG5 = 21,
		PIN_DEBUG6 = 22,
		PIN_DEBUG7 = 23,
		PIN_TOUCAN = 31
	};

	GPIOCommon(const std::string &seeprom_path, ImageFile::Mode seeprom_mode);

	void reset();
	
	uint32_t read();
	void write(int pin, bool state);
	void commit();

private:
	SEEPROMController seeprom;
	DebugPort debug;
};


class GPIOLatte : public GPIOGroup {
public:
	enum Pin {
	};
	
	GPIOLatte(HDMIController *hdmi);
	
	void reset();
	
	uint32_t read();
	void write(int pin, bool state);
	
private:
	HDMIController *hdmi;
};


class GPIOController {
public:
	enum Register {
		LT_GPIOE_OUT = 0,
		LT_GPIOE_DIR = 4,
		LT_GPIOE_IN = 8,
		LT_GPIOE_INTLVL = 0xC,
		LT_GPIOE_INTFLAG = 0x10,
		LT_GPIOE_INTMASK = 0x14,
		LT_GPIOE_INMIR = 0x18,
		
		LT_GPIO_ENABLE = 0x1C,
		LT_GPIO_OUT = 0x20,
		LT_GPIO_DIR = 0x24,
		LT_GPIO_IN = 0x28,
		LT_GPIO_INTLVL = 0x2C,
		LT_GPIO_INTFLAG = 0x30,
		LT_GPIO_INTMASK = 0x34,
		LT_GPIO_INMIR = 0x38,
		LT_GPIO_OWNER = 0x3C
	};
	
	GPIOController(GPIOGroup *group);
	
	void reset();
	void update();
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
	bool check_interrupts(bool ppc);
	
private:
	uint32_t gpio_enable;
	uint32_t gpio_out;
	uint32_t gpio_dir;
	uint32_t gpio_intlvl;
	uint32_t gpio_intflag;
	uint32_t gpio_intmask;
	uint32_t gpio_owner;
	
	GPIOGroup *group;
};
