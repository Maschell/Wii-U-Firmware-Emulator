
#include "hardware/nand.h"

#include "common/logger.h"

#include "physicalmemory.h"

#include <cstring>


void NANDBank::prepare(PhysicalMemory *physmem, ImageFile *slc, ImageFile *slccmpt) {
	this->physmem = physmem;
	this->slc = slc;
	this->slccmpt = slccmpt;
}

void NANDBank::reset() {
	ctrl = 0;
	config = 0;
	addr1 = 0;
	addr2 = 0;
	databuf = 0;
	eccbuf = 0;
	
	pagenum = 0;
	pageoff = 0;
	
	file = slccmpt;
}

void NANDBank::set_bank(bool cmpt) {
	file = cmpt ? slccmpt : slc;
}

uint32_t NANDBank::read(uint32_t addr) {
	switch (addr) {
		case NAND_CTRL: return ctrl;
		case NAND_DATABUF: return databuf;
		case NAND_ECCBUF: return eccbuf;
	}
	
	Logger::warning("Unknown nand bank read: 0x%X", addr);
	return 0;
}

void NANDBank::write(uint32_t addr, uint32_t value) {
	if (addr == NAND_CTRL) {
		// Bit 31 is busy, bit 29 error [R: minute_minute source/nand.c].
		// Both are status bits: commands finish at once here and never
		// fail. minute writes 0x7FFFFFFF before every command and checks
		// bit 29 in its interrupt handler and after a read.
		ctrl = value & ~0xA0000000;
		if (value & 0x80000000) {
			process_ctrl(ctrl);
		}
	}
	else if (addr == NAND_CONFIG) config = value;
	else if (addr == NAND_ADDR1) addr1 = value;
	else if (addr == NAND_ADDR2) addr2 = value;
	else if (addr == NAND_DATABUF) databuf = value;
	else if (addr == NAND_ECCBUF) eccbuf = value;
	else {
		Logger::warning("Unknown nand bank write: 0x%X (0x%08X)", addr, value);
	}
}

void NANDBank::parse_addr(int flags) {
	if (flags & 1) pageoff = (pageoff & 0x700) | (addr1 & 0x0FF);
	if (flags & 2) pageoff = (pageoff & 0x0FF) | (addr1 & 0x700);
	if (flags & 4) pagenum = (pagenum & 0xFFFF00) | (addr2 & 0x0000FF);
	if (flags & 8) pagenum = (pagenum & 0xFF00FF) | (addr2 & 0x00FF00);
	if (flags & 16) pagenum = (pagenum & 0x00FFFF) | (addr2 & 0xFF0000);
}

void NANDBank::process_config() {
	process_ctrl(config);
	config &= ~0x80000000;
}

void NANDBank::process_ctrl(uint32_t value) {
	int addrmask = (value >> 24) & 0x1F;
	int command = (value >> 16) & 0xFF;
	int length = value & 0xFFF;
	
	parse_addr(addrmask);
	
	process_command(command, length);
	
	if (value & 0x40000000) {
		interrupt = true;
	}
}

void NANDBank::process_command(int command, int length) {
	if (command == 0x00) {} // Read (1st cycle)
	else if (command == 0x10) {} // Page program confirm
	else if (command == 0x30) { // Read (2nd cycle)
		uint64_t pagebase = (uint64_t)pagenum * NANDController::PAGE_SIZE;
		uint8_t page[0x840 + 0x800];
		if (length == 0x40) {
			if (!check_page(0x840)) return;
			file->read(pagebase + 0x800, page, 0x40);
			physmem->write(databuf, page, 0x40);
		}
		else if (length == 0x840) {
			if (!check_page(0x840 + pageoff)) return;
			file->read(pagebase, page, 0x840 + pageoff);

			physmem->write(eccbuf, page + 0x800, 0x40);
			physmem->write(eccbuf ^ 0x40, page + 0x830, 0x10);

			physmem->write(databuf, page + pageoff, 0x800 - pageoff);
			physmem->write(databuf + 0x800 - pageoff, page + 0x840, pageoff);
		}
		else {
			Logger::warning("Read command has invalid size: 0x%X", length);
		}
	}
	else if (command == 0x60) {} // Block erase (1st cycle)
	else if (command == 0x70) { // Read status
		char data[0x40];
		memset(data, 0, sizeof(data));
		physmem->write(databuf, data, 0x40);
	}
	else if (command == 0x80) { // Page program
		uint64_t pagebase = (uint64_t)pagenum * NANDController::PAGE_SIZE;
		if (!check_page(0x840 + pageoff)) return;
		uint8_t data[0x800];
		physmem->read(databuf, data, 0x800);
		file->write(pagebase + pageoff, data, 0x800 - pageoff);
		file->write(pagebase + 0x840, data + 0x800 - pageoff, pageoff);
	}
	else if (command == 0x85) { // Copy-back program
		uint64_t pagebase = (uint64_t)pagenum * NANDController::PAGE_SIZE;
		if (!check_page(0x840)) return;
		uint8_t spare[0x40];
		physmem->read(databuf, spare, 0x40);
		file->write(pagebase + 0x800, spare, 0x40);
	}
	else if (command == 0x90) { // Read ID
		physmem->write<uint16_t>(databuf, 0xECDC);
	}
	else if (command == 0xD0) { // Block erase (2nd cycle)
		erase_block();
	}
	else if (command == 0xFF) { // Reset
		// Resets the flash chip, not the controller: the bank that was
		// selected before stays selected. minute selects the bank and
		// then sends this command [R: minute_minute nand_reset].
	}
	else {
		Logger::warning("Unknown nand command: 0x%02X", command);
	}
}

// Checks that 'length' bytes from the start of the current page are inside
// the NAND
bool NANDBank::check_page(uint32_t length) {
	if (!file->is_in_range((uint64_t)pagenum * NANDController::PAGE_SIZE, length)) {
		Logger::warning("NAND access beyond the end of the flash: page 0x%X, offset 0x%X", pagenum, pageoff);
		return false;
	}
	return true;
}

// Erases the block (64 pages) that contains the current page: all bytes,
// spare area included, become 0xFF. Pages that are erased already are not
// written again, so erasing a blank flash does not grow its overlay.
void NANDBank::erase_block() {
	uint32_t first = pagenum & ~63u;
	uint8_t page[NANDController::PAGE_SIZE];
	uint8_t erased[NANDController::PAGE_SIZE];
	memset(erased, 0xFF, sizeof(erased));
	for (uint32_t i = first; i < first + 64; i++) {
		uint64_t pagebase = (uint64_t)i * NANDController::PAGE_SIZE;
		if (!file->is_in_range(pagebase, sizeof(page))) {
			Logger::warning("NAND erase beyond the end of the flash: page 0x%X", i);
			return;
		}
		file->read(pagebase, page, sizeof(page));
		if (memcmp(page, erased, sizeof(page)) != 0) {
			file->write(pagebase, erased, sizeof(erased));
		}
	}
}

bool NANDBank::check_interrupts() {
	bool ints = interrupt;
	interrupt = false;
	return ints;
}


NANDController::NANDController(PhysicalMemory *physmem, const std::string &slc_path,
	const std::string &slccmpt_path, ImageFile::Mode mode, bool blank) :
	slc(slc_path, mode, PAGE_SIZE, blank ? FLASH_SIZE : 0, 0xFF),
	slccmpt(slccmpt_path, mode, PAGE_SIZE, blank ? FLASH_SIZE : 0, 0xFF)
{
	main.prepare(physmem, &slc, &slccmpt);
	for (int i = 0; i < 8; i++) {
		banks[i].prepare(physmem, &slc, &slccmpt);
	}
}

void NANDController::reset() {
	bank = 0;
	bank_ctrl = 0;
	
	main.reset();
	for (int i = 0; i < 8; i++) {
		banks[i].reset();
	}
}

uint32_t NANDController::read(uint32_t addr) {
	switch (addr) {
		case NAND_BANK: return bank;
		case NAND_BANK_CTRL: return bank_ctrl;
		case NAND_INT_MASK: return 0;
	}
	
	if (NAND_MAIN_START <= addr && addr < NAND_MAIN_END) return main.read(addr - NAND_MAIN_START);
	
	Logger::warning("Unknown nand read: 0x%X", addr);
	return 0;
}

void NANDController::write(uint32_t addr, uint32_t value) {
	if (addr == NAND_BANK) {
		bank = value;
		bool cmpt = !(value & 2);
		main.set_bank(cmpt);
		for (int i = 0; i < 8; i++) {
			banks[i].set_bank(cmpt);
		}
	}
	else if (addr == NAND_BANK_CTRL) {
		bank_ctrl = value & ~0x80000000;
		if (value & 0x80000000) {
			int num = (value >> 16) & 0xFF;
			for (int i = 0; i < num; i++) {
				banks[i].process_config();
			}
		}
	}
	else if (NAND_MAIN_START <= addr && addr < NAND_MAIN_END) {
		main.write(addr - NAND_MAIN_START, value);
	}
	else if (NAND_BANKS_START <= addr && addr < NAND_BANKS_END) {
		addr -= NAND_BANKS_START;
		banks[addr / 0x18].write(addr % 0x18, value);
	}
	else {
		Logger::warning("Unknown nand write: 0x%X (0x%08X)", addr, value);
	}
}

bool NANDController::check_interrupts() {
	if (main.check_interrupts()) return true;
	for (int i = 0; i < 8; i++) {
		if (banks[i].check_interrupts()) return true;
	}
	return false;
}
