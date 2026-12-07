
#include "common/logger.h"
#include "common/exceptions.h"
#include "common/endian.h"
#include "common/stringutils.h"
#include "hardware/gpio.h"
#include "hardware.h"


SEEPROMController::SEEPROMController(const std::string &path, ImageFile::Mode mode) :
	image(path, mode, sizeof(uint16_t))
{
	if (image.get_size() != sizeof(data)) {
		runtime_error("%s must be %i bytes", path, sizeof(data));
	}
}

void SEEPROMController::reset() {
	image.read(0, data, sizeof(data));
	
	state = STANDBY;
	cs = false;
	din = false;
	dout = false;
	write_enable = false;
	ready = false;
	
	bits = 0;
	shift = 0;
	command = 0;
	address = 0;
}

void SEEPROMController::set_cs(bool state) {
	if (state && !cs) {
		this->state = START;
		dout = ready;
	}
	else if (!state && cs) {
		this->state = STANDBY;
		dout = false;
	}
	cs = state;
}

void SEEPROMController::write(bool state) {
	din = state;
}

bool SEEPROMController::read() {
	return dout;
}

void SEEPROMController::clock() {
	if (state == START) {
		if (din) {
			ready = false;
			dout = false;
			state = COMMAND;
			bits = 10;
			shift = 0;
		}
	}
	else if (state == COMMAND) {
		shift = (shift << 1) | din;
		if (--bits == 0) {
			handle_command();
		}
	}
	else if (state == READ) {
		if (bits == 0) {
			shift = Endian::swap16(data[address]);
			address = (address + 1) & 0xFF;
			bits = 16;
		}
		dout = (shift >> --bits) & 1;
	}
	else if (state == WRITE) {
		shift = (shift << 1) | din;
		if (--bits == 0) {
			if (command == 1) {
				program(address, shift);
			}
			else {
				for (int i = 0; i < 0x100; i++) {
					program(i, shift);
				}
			}
			state = IGNORE;
		}
	}
}

void SEEPROMController::handle_command() {
	int opcode = shift >> 8;
	address = shift & 0xFF;
	command = opcode;
	
	if (opcode == 2) { // READ
		dout = false; // dummy bit
		bits = 0;
		state = READ;
	}
	else if (opcode == 1) { // WRITE
		bits = 16;
		shift = 0;
		state = WRITE;
	}
	else if (opcode == 3) { // ERASE
		program(address, 0xFFFF);
		state = IGNORE;
	}
	else {
		int sub = address >> 6;
		if (sub == 0) write_enable = false; // EWDS
		else if (sub == 3) write_enable = true; // EWEN
		else if (sub == 2) { // ERAL
			for (int i = 0; i < 0x100; i++) {
				program(i, 0xFFFF);
			}
		}
		else { // WRAL
			command = 4;
			bits = 16;
			shift = 0;
			state = WRITE;
			return;
		}
		state = IGNORE;
	}
}

void SEEPROMController::program(int address, uint16_t value) {
	if (write_enable) {
		data[address] = Endian::swap16(value);
		image.write(address * sizeof(uint16_t), &data[address], sizeof(uint16_t));
		ready = true;
	}
}


void DebugPort::reset() {
	value = 0;
	prev = 0;
	bits = 0;
	shift = 0;
	escape = false;
	line.clear();
}

void DebugPort::set(int bit, bool state) {
	if (state) value |= 1 << bit;
	else value &= ~(1 << bit);
}

void DebugPort::update() {
	if (value == prev) return;

	uint8_t low = value & 0x7F;
	if (low <= 1 || low == 0x0F) {
		// Serial: data is taken on the rising edge of the clock
		if ((value & 0x80) && !(prev & 0x80)) {
			if (low <= 1) {
				shift = (shift << 1) | low;
				bits++;
			}
			else {
				if (bits == 8) receive(shift);
				bits = 0;
				shift = 0;
			}
		}
	}
	else {
		Logger::info("Debug port: 0x%02X", value);
	}
	prev = value;
}

void DebugPort::receive(uint8_t byte) {
	if (byte == 0 || byte == '\r') return;
	if (escape) {
		// ESC [ parameters, ended by a letter
		if ((byte >= 'A' && byte <= 'Z') || (byte >= 'a' && byte <= 'z')) {
			escape = false;
		}
		return;
	}
	if (byte == 0x1B) {
		escape = true;
		return;
	}
	if (byte == '\n') {
		flush();
		return;
	}
	if (byte >= 0x20 && byte < 0x7F) {
		line += (char)byte;
	}
	else {
		line += StringUtils::format("\\x%02x", byte);
	}
	if (line.size() >= 256) flush();
}

void DebugPort::flush() {
	if (!line.empty()) {
		Logger::info("Debug serial: %s", line);
		line.clear();
	}
}


GPIOCommon::GPIOCommon(const std::string &seeprom_path, ImageFile::Mode seeprom_mode) :
	seeprom(seeprom_path, seeprom_mode) {}

void GPIOCommon::reset() {
	seeprom.reset();
	debug.reset();
}

void GPIOCommon::commit() {
	debug.update();
}

uint32_t GPIOCommon::read() {
	return seeprom.read() << PIN_EEPROM_DI;
}

void GPIOCommon::write(int pin, bool state) {
	if (pin == PIN_EEPROM_CS) seeprom.set_cs(state);
	else if (pin == PIN_EEPROM_SK) {
		if (state) seeprom.clock();
	}
	else if (pin == PIN_EEPROM_DO) seeprom.write(state);
	else if (pin >= PIN_DEBUG0 && pin <= PIN_DEBUG7) debug.set(pin - PIN_DEBUG0, state);
	else if (pin == PIN_TOUCAN) {}
	else {
		Logger::warning("Unknown common gpio pin write: %i (%b)", pin, state);
	}
}


GPIOLatte::GPIOLatte(HDMIController *hdmi) {
	this->hdmi = hdmi;
}

void GPIOLatte::reset() {}

uint32_t GPIOLatte::read() {
	// The HDMI interrupt line (pin 4) is active low [V]: IOSU leaves
	// INTLVL bit 4 at 0 (interrupt while the pin is low) and its handler
	// then reads the interrupt summary 0x38:0x90. With an active high
	// line the handler only ran while nothing was pending.
	return hdmi->check_interrupts() ? 0 : 1 << 4;
}

void GPIOLatte::write(int pin, bool state) {
	Logger::warning("Unknown latte gpio pin write: %i (%b)", pin, state);
}


GPIOController::GPIOController(GPIOGroup *group) {
	this->group = group;
}

void GPIOController::reset() {
	gpio_enable = 0;
	gpio_out = 0;
	gpio_dir = 0;
	gpio_intlvl = 0;
	gpio_intflag = 0;
	gpio_intmask = 0;
	gpio_owner = 0;
	
	group->reset();
}

uint32_t GPIOController::read(uint32_t addr) {
	switch (addr) {
		case LT_GPIOE_OUT: return gpio_out & gpio_owner;
		case LT_GPIOE_DIR: return gpio_dir & gpio_owner;
		case LT_GPIOE_INTLVL: return gpio_intlvl & gpio_owner;
		case LT_GPIOE_INTFLAG: return gpio_intflag & gpio_owner;
		case LT_GPIOE_INTMASK: return gpio_intmask & gpio_owner;
		
		case LT_GPIO_ENABLE: return gpio_enable;
		case LT_GPIO_OUT: return gpio_out;
		case LT_GPIO_DIR: return gpio_dir;
		case LT_GPIO_IN: return group->read() & ~gpio_dir;
		case LT_GPIO_INTLVL: return gpio_intlvl;
		case LT_GPIO_INTFLAG: return gpio_intflag;
		case LT_GPIO_INTMASK: return gpio_intmask;
		case LT_GPIO_OWNER: return gpio_owner;
	}
	
	Logger::warning("Unknown gpio memory read: 0x%08X", addr);
	return 0;
}

void GPIOController::write(uint32_t addr, uint32_t value) {
	if (addr == LT_GPIOE_OUT) {
		uint32_t mask = gpio_dir & gpio_enable & gpio_owner;
		for (int i = 0; i < 32; i++) {
			if (mask & (1 << i)) {
				if ((value & (1 << i)) != (gpio_out & (1 << i))) {
					group->write(i, (value >> i) & 1);
				}
			}
		}
		gpio_out = (gpio_out & ~gpio_owner) | (value & gpio_owner);
		group->commit();
	}
	else if (addr == LT_GPIOE_DIR) gpio_dir = (gpio_dir & ~gpio_owner) | (value & gpio_owner);
	else if (addr == LT_GPIOE_INTLVL) gpio_intlvl = (gpio_intlvl & ~gpio_owner) | (value & gpio_owner);
	else if (addr == LT_GPIOE_INTFLAG) gpio_intflag &= ~(value & gpio_owner);
	else if (addr == LT_GPIOE_INTMASK) gpio_intmask = (gpio_intmask & ~gpio_owner) | (value & gpio_owner);
	
	else if (addr == LT_GPIO_ENABLE) gpio_enable = value;
	else if (addr == LT_GPIO_OUT) {
		uint32_t mask = gpio_dir & gpio_enable & ~gpio_owner;
		for (int i = 0; i < 32; i++) {
			if (mask & (1 << i)) {
				if ((value & (1 << i)) != (gpio_out & (1 << i))) {
					group->write(i, (value >> i) & 1);
				}
			}
		}
		gpio_out = (gpio_out & gpio_owner) | (value & ~gpio_owner);
		group->commit();
	}
	else if (addr == LT_GPIO_DIR) gpio_dir = (gpio_dir & gpio_owner) | (value & ~gpio_owner);
	else if (addr == LT_GPIO_INTLVL) gpio_intlvl = (gpio_intlvl & gpio_owner) | (value & ~gpio_owner);
	else if (addr == LT_GPIO_INTFLAG) gpio_intflag &= ~value;
	else if (addr == LT_GPIO_INTMASK) gpio_intmask = (gpio_intmask & gpio_owner) | (value & ~gpio_owner);
	else if (addr == LT_GPIO_OWNER) gpio_owner = value;
	else {
		Logger::warning("Unknown gpio memory write: 0x%08X", addr);
	}
}

void GPIOController::update() {
	gpio_intflag |= ~(gpio_intlvl ^ group->read());
}

bool GPIOController::check_interrupts(bool ppc) {
	uint32_t owner = ppc ? gpio_owner : ~gpio_owner;
	return gpio_intflag & gpio_intmask & owner;
}
