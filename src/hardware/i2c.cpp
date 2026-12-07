
#include "hardware/i2c.h"
#include "common/exceptions.h"
#include "common/fileutils.h"
#include "common/logger.h"
#include <cstring>


void SMCController::reset() {
	system_event_flag = 0;
	usb_control = 0;
	power_failure_state = 0;
	wifi_reset = 0;
	data = 0;
}

void SMCController::press_button(Event event) {
	system_event_flag |= event;
}

void SMCController::read(int slave, uint8_t *data, size_t size) {
	if (slave != 0x50) {
		Logger::warning("Invalid smc slave: %i", slave);
		return;
	}
	
	if (size == 1) {
		data[0] = this->data;
	}
	else {
		Logger::warning("Invalid smc read size: %i", size);
	}
}

void SMCController::write(int slave, Buffer data) {
	if (slave != 0x50) {
		Logger::warning("Invalid smc slave: %i", slave);
		return;
	}
	
	if (data.size() == 1) {
		uint8_t cmd = data.get()[0];
		if (cmd == 0x0) Logger::info("ODD power set to: on");
		else if (cmd == 0x10) Logger::info("ON indicator set to: on");
		else if (cmd == 0x13) Logger::info("ON indicator set to: pulse");
		else if (cmd == 0x1F) Logger::info("OFF indicator set to: pulse");
		else if (cmd == 0x20) Logger::info("BTRST set to: pulse");
		else if (cmd == 0x40) {
			// Program revision [R: wiiubrew Hardware/SMC]. minute reads it
			// before the event flag and ignores the buttons if it is 0 or
			// 0xFF (smc_get_events).
			this->data = 0xC5;
		}
		else if (cmd == 0x41) {
			// Cleared on read [R: wafel_recovery_setup prompt.c, checked on
			// the console]. The SMC also raises an interrupt for a new
			// event; it is not emulated yet, IOSU polls the register [V].
			this->data = system_event_flag.exchange(0);
		}
		else if (cmd == 0x43) this->data = usb_control;
		else if (cmd == 0x45) this->data = power_failure_state;
		else if (cmd == 0x46) this->data = wifi_reset;
		else {
			Logger::warning("Unknown smc write: %s", data.hexstring());
		}
	}
	else if (data.size() == 2) {
		uint8_t cmd = data.get()[0];
		uint8_t value = data.get()[1];
		if (cmd == 0x43) usb_control = value;
		else if (cmd == 0x46) wifi_reset = value;
		else {
			Logger::warning("Unknown smc write: %s", data.hexstring());
		}
	}
	else {
		Logger::warning("Unknown smc write: %s", data.hexstring());
	}
}


HDMIController::HDMIController(const std::string &edid_path) {
	if (!edid_path.empty()) {
		edid = FileUtils::load(edid_path);
		if (edid.size() == 0 || edid.size() % 0x80 != 0) {
			runtime_error("%s must be a multiple of 128 bytes", edid_path);
		}
		Logger::info("HDMI: TV connected, EDID %s (%i blocks)", edid_path, edid.size() / 0x80);
	}
}

void HDMIController::reset() {
	memset(interrupt_info, 0, sizeof(interrupt_info));
	memset(command, 0, sizeof(command));
	memset(ddc_buffer, 0, sizeof(ddc_buffer));
	ddc_offset = 0;

	data = 0;
}

void HDMIController::read(int slave, uint8_t *data, size_t size) {
	memset(data, 0, size);
	read_value(slave, data, size);
	Logger::trace("HDMI read 0x%02X: %s", slave, Buffer(data, size, Buffer::CreateCopy).hexstring());
}

void HDMIController::read_value(int slave, uint8_t *data, size_t size) {
	if (slave == 0x3E) {
		// [RE] tve.rpl FUN_02002398 reads the EDID block from here after the
		// DDC read finished, in 64-byte parts with a 1-byte register select
		// before each. [V] the register address counts up and wraps at 0x100.
		for (size_t i = 0; i < size; i++) {
			data[i] = ddc_buffer[ddc_offset++];
		}
	}
	else if (size == 1) {
		if (slave == 0x38) {
			data[0] = this->data;
		}
		else {
			Logger::warning("Unknown hdmi read slave: %i", slave);
		}
	}
	else {
		Logger::warning("Invalid hdmi read size: %i", size);
	}
}

void HDMIController::write(int slave, Buffer data) {
	Logger::trace("HDMI write 0x%02X: %s", slave, data.hexstring());
	if (data.size() == 0) {
		Logger::warning("Empty hdmi write");
		return;
	}

	uint8_t cmd = data.get()[0];
	if (slave == 0x3D && cmd >= 0x80 && cmd + data.size() - 1 <= 0x90) {
		write_command(cmd, data.get() + 1, data.size() - 1);
	}
	else if (slave == 0x3E && data.size() == 1) {
		ddc_offset = cmd;
	}
	else if (data.size() == 1) {
		if (slave == 0x38 && cmd == 0x90) this->data = interrupt_summary();
		else if (slave == 0x38 && cmd > 0x90 && cmd < 0x97) this->data = interrupt_info[cmd - 0x90];
		else if (slave == 0x38 && cmd == 0x08) {
			// [RE] tve.rpl: bit 3 is the hotplug state (FUN_02009310,
			// FUN_0200ba20), bit 4 is tested before the EDID is read
			// (FUN_020095b4, FUN_0200d15c). [V] bit 4 = receiver sense; both
			// follow the TV.
			this->data = edid.size() ? 0x18 : 0;
		}
		else {
			Logger::warning("Unknown hdmi write: %s", data.hexstring());
		}
	}
	else if (data.size() == 2) {
		uint8_t value = data.get()[1];
		if (slave == 0x38 && cmd == 0x07) reset();
		else if (slave == 0x38 && cmd == 0x98) {} // Interrupt control
		else if (slave == 0x38 && cmd == 0x11) {
			// [RE] tve.rpl FUN_02017148 (TVE mode set, analog output): writes
			// 0x95 here and then polls 0x96 without a timeout until the bits
			// 0x14 are set; the only other write (FUN_02017668, 0x04) is not
			// waited for. [V] the bits 0x04 and 0x10 of this register start
			// something that reports completion in the same bits of 0x96;
			// completion is immediate (no timing known).
			interrupt_info[6] |= value & 0x14;
		}
		else if (slave == 0x38 && cmd > 0x90 && cmd < 0x97) {
			// [RE] FUN_02017148 (0x96) and the interrupt handler FUN_020054ac
			// (0x91-0x96) write the value they read back.
			// [V] write 1 to clear, as for an interrupt status register.
			interrupt_info[cmd - 0x90] &= ~value;
		}
		else {
			Logger::warning("Unknown hdmi write: %s", data.hexstring());
		}
	}
	else {
		Logger::warning("Unknown hdmi write: %s", data.hexstring());
	}
}

// Command registers 0x3D:0x80-0x8F. [RE] tve.rpl writes a command to 0x83
// (FUN_02002244 as the last byte of a block write to 0x80-0x83, the states of
// FUN_02001fdc as a single write) or to 0x89, then waits for the interrupt
// with 0x94 bits 6-7 and takes 0x95 as the result (FUN_020054ac,
// FUN_020051d4: 0 = success). [V] every command finishes at once and
// successfully; only the DDC read (0x82) is modeled.
void HDMIController::write_command(uint8_t reg, const uint8_t *values, size_t size) {
	for (size_t i = 0; i < size; i++) {
		uint8_t addr = reg + i;
		command[addr - 0x80] = values[i];
		if (addr == 0x83 || addr == 0x89) {
			if (addr == 0x83 && values[i] == 0x82) ddc_read();
			interrupt_info[4] |= 0xC0;
			interrupt_info[5] = 0;
		}
	}
}

// DDC read of the TV's EDID into the buffer on slave 0x3E. [RE] tve.rpl
// FUN_02003468 builds the command: 0x80 = EDID block / 2 (E-DDC segment),
// 0x81 bit 7 = the odd block (offset 0x80 in the segment), 0x82 = length - 1
// (0x7F); FUN_02002244 writes it. 0x81 bit 3 is set in some cases, its
// meaning is unknown. [V] the data lands at the same offset in the buffer
// (tve reads 0x00-0xFF after reading both blocks of segment 0); bytes
// beyond the EDID read as 0xFF (no device answers).
void HDMIController::ddc_read() {
	uint32_t segment = command[0];
	uint32_t offset = command[1] & 0x80;
	uint32_t length = command[2] + 1;
	for (uint32_t i = 0; i < length; i++) {
		uint32_t pos = segment * 0x100 + offset + i;
		uint8_t value = 0xFF;
		if (pos < edid.size()) value = edid.get()[pos];
		ddc_buffer[(offset + i) & 0xFF] = value;
	}
	if (!edid.size()) {
		Logger::warning("HDMI: DDC read without a TV");
	}
}

// [RE] tve.rpl FUN_020054ac: bit n of 0x90 says that register 0x90 + n
// (n = 1-6) has pending bits. 0x96 is left out [V]: FUN_02017148 polls it
// with the interrupt off, and nothing showed that it raises one.
uint8_t HDMIController::interrupt_summary() {
	uint8_t summary = 0;
	for (int n = 1; n < 6; n++) {
		if (interrupt_info[n]) summary |= 1 << n;
	}
	return summary;
}

bool HDMIController::check_interrupts() {
	return interrupt_summary() != 0;
}


I2CController::I2CController(I2CDevice *device, bool espresso) {
	this->device = device;
	this->espresso = espresso;
}

void I2CController::reset() {
	clock = 0;
	writeval = 0;
	
	int_mask = 0;
	int_state = 0;
	
	writebuf.clear();
	readbuf.clear();
	
	device->reset();
}

uint32_t I2CController::read(uint32_t addr) {
	switch (addr) {
		case I2C_CLOCK: return clock;
		case I2C_WRITE_DATA: return writeval;
		case I2C_READ_DATA:
			if (readoffs == -1) {
				readoffs++;
				return readbuf.size() << 16;
			}
			return readbuf.at(readoffs++);
		case I2C_WRITE_CTRL: return 0;
		case I2C_INT_MASK: return int_mask;
		case I2C_INT_STATE: return int_state;
	}
	
	Logger::warning("Unknown i2c read: 0x%X", addr);
	return 0;
}

void I2CController::write(uint32_t addr, uint32_t value) {
	if (addr == I2C_CLOCK) clock = value;
	else if (addr == I2C_WRITE_DATA) writeval = value;
	else if (addr == I2C_WRITE_CTRL) {
		if (value & 1) {
			writebuf.push_back(writeval & 0xFF);
			if (writeval & 0x100) {
				process_write();
				writebuf.clear();
			}
		}
	}
	else if (addr == I2C_INT_MASK) {
		int_mask = value;
	}
	else if (addr == I2C_INT_STATE) int_state &= ~value;
	else {
		Logger::warning("Unknown i2c write: 0x%X (0x%08X)", addr, value);
	}
}

void I2CController::process_write() {
	Buffer data(&writebuf[0], writebuf.size(), Buffer::CreateCopy);
	
	bool read = writebuf[0] & 1;
	int slave = writebuf[0] >> 1;
	
	Buffer payload = data.slice(1, data.size());
	
	if (read) {
		readoffs = espresso ? 0 : -1;
		
		readbuf.resize(payload.size());
		
		device->read(slave, &readbuf[0], readbuf.size());

		trigger_interrupt(espresso ? 5 : 0);
	}
	else {
		device->write(slave, payload);
		trigger_interrupt(espresso ? 6 : 1);
	}
}

void I2CController::trigger_interrupt(int type) {
	int_state |= 1 << type;
}

bool I2CController::check_interrupts() {
	return int_state & int_mask;
}
