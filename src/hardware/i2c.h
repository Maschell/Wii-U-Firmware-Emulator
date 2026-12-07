
#pragma once

#include "common/buffer.h"

#include <atomic>
#include <string>
#include <vector>

#include <cstdint>


class Hardware;


class I2CDevice {
public:
	virtual void reset() = 0;
	
	virtual void write(int slave, Buffer data) = 0;
	virtual void read(int slave, uint8_t *data, size_t size) = 0;
};


class SMCController : public I2CDevice {
public:
	// System event flags (SMC register 0x41)
	enum Event {
		EVENT_EJECT = 0x20,
		EVENT_POWER = 0x40
	};
	
	void reset();
	
	// A short press of the POWER or EJECT button: the SMC latches the event
	// until it is read. Safe to call from another thread (debugger).
	void press_button(Event event);
	
	void write(int slave, Buffer data);
	void read(int slave, uint8_t *data, size_t size);
	
private:
	std::atomic<uint8_t> system_event_flag;
	uint8_t usb_control;
	uint8_t power_failure_state;
	uint8_t wifi_reset;
	uint8_t data;
};


// The HDMI transmitter (Panasonic MN864718 [R: WiiUBrew Motherboard]) on
// the PPC I2C bus. Slave 0x38: status and interrupts, 0x3D: commands
// (DDC), 0x3E: the buffer that a DDC read fills. edid_path: the EDID of the
// connected TV (empty = no TV).
class HDMIController : public I2CDevice {
public:
	HDMIController(const std::string &edid_path);

	void reset();

	void write(int slave, Buffer data);
	void read(int slave, uint8_t *data, size_t size);

	bool check_interrupts();

private:
	void read_value(int slave, uint8_t *data, size_t size);
	void write_command(uint8_t reg, const uint8_t *values, size_t size);
	void ddc_read();
	uint8_t interrupt_summary();

	Buffer edid;

	uint8_t data;
	uint8_t interrupt_info[7];

	uint8_t command[0x10]; // 0x3D:0x80-0x8F
	uint8_t ddc_buffer[0x100];
	uint8_t ddc_offset;
};


class I2CController {
public:
	enum Register {
		I2C_CLOCK = 0,
		I2C_WRITE_DATA = 4,
		I2C_WRITE_CTRL = 8,
		I2C_READ_DATA = 0xC,
		I2C_INT_MASK = 0x10,
		I2C_INT_STATE = 0x14
	};
	
	I2CController(I2CDevice *device, bool espresso);
	
	void reset();
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
	bool check_interrupts();
	
private:
	void process_write();
	void trigger_interrupt(int type);
	
	I2CDevice *device;
	bool espresso;

	uint32_t clock;
	uint32_t writeval;
	
	uint32_t int_mask;
	uint32_t int_state;
	
	std::vector<uint8_t> writebuf;
	std::vector<uint8_t> readbuf;
	uint32_t readoffs;
};
