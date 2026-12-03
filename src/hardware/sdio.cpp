
#include "hardware/sdio.h"
#include "common/logger.h"
#include "common/memorymappedfile.h"
#include "common/exceptions.h"
#include "common/platform.h"
#include "physicalmemory.h"
#include "hardware.h"

#include <cstring>

SDIOCard::SDIOCard() : csd() {
	csd.csd_structure = 1; // version 2
	csd.taac = 0xE; // 1 ms
	csd.nsac = 0;
	csd.tran_speed = 0x32; // 25 Mbit/s
	csd.ccc = 0x5B5;
	csd.read_bl_len = 0x9; // 512 bytes
	csd.read_bl_partial = 0;
	csd.write_blk_misalign = 0;
	csd.read_blk_misalign = 0;
	csd.dsr_imp = 0;
	csd.csize_hi = 0;
	csd.csize_lo = 0;
	csd.erase_blk_enable = 0x1;
	csd.sector_size = 0x7F; // 128 blocks
	csd.wp_grp_size = 0;
	csd.wp_grp_enable = 0;
	csd.r2w_factor = 0x2; // x4
	csd.write_bl_len = 0x9; // 512 bytes
	csd.write_grp_enable = 0;
	csd.file_format_grp = 0;
	csd.copy = 0;
	csd.perm_write_protect = 0;
	csd.twp_write_protect = 0;
	csd.file_format = 0;
	csd.crc = 0x01;
}

SDIOCard::~SDIOCard() {}

MLCCard::MLCCard() {
	if (!platform_file_size("files/mlc.bin", &size)) {
		runtime_error("Failed to open \"files/mlc.bin\"");
	}

	is_32gb = size >= 0x1DB800000;

	csd.csize_lo = is_32gb ? 0xFFFF : 0x3FFF;

	// 32GB consoles use different eMMC chips with slightly different sizes,
	// so the dump is mapped with its real size.
	data = memory_mapped_file_open("files/mlc.bin", size);
}

MLCCard::~MLCCard() {
	memory_mapped_file_close(data, size);
}

Buffer MLCCard::read(uint64_t offset, uint32_t length) {
	if (offset >= size || length > size - offset) {
		// [HACK] The eMMC would report OUT_OF_RANGE. The current dump is
		// incomplete, so reads past its end return zeros until a complete
		// dump is available.
		Logger::warning("MLC read beyond end of dump: offset 0x%X, size 0x%X", offset, length);
		Buffer buffer(length);
		memset(buffer.get(), 0, length);
		if (offset < size) {
			memcpy(buffer.get(), data + offset, size - offset);
		}
		return buffer;
	}
	return Buffer(data + offset, length, Buffer::CreateCopy);
}


bool SDIOCard::write(uint64_t offset, const uint8_t *data, uint32_t size) {
	Logger::warning("Unsupported sdio card write (offset 0x%X, size 0x%X)", offset, size);
	return false;
}


Buffer DummyCard::read(uint64_t offset, uint32_t size) {
	Logger::warning("Unknown sdio controller read");
	return Buffer(size);
}


uint8_t SDIOCardInfo[] = {
	0x22, 0x04, 0x00, 0xFF, 0xFF, 0x32, 0xFF, 0x00
};

// R1 card status error bits
static const uint32_t R1_OUT_OF_RANGE = 1u << 31;
static const uint32_t R1_BLOCK_LEN_ERROR = 1 << 29;
static const uint32_t R1_WP_VIOLATION = 1 << 26;
static const uint32_t R1_ILLEGAL_COMMAND = 1 << 22;


SDIOController::SDIOController(PhysicalMemory *physmem, SDIOCard *card) {
	this->physmem = physmem;
	this->card = card;
}

SDIOController::~SDIOController() {
	card->flush();
	delete card;
}

void SDIOController::reset() {
	argument = 0;
	transfer_mode = 0;
	command = 0;
	result0 = 0;
	result1 = 0;
	result2 = 0;
	result3 = 0;
	control = 0;
	clock_control = 0;
	timeout_control = 0;
	int_status = 0;
	int_enable = 0;
	int_signal = 0;
	capabilities = 0;

	state = STATE_IDLE;
	app_cmd = false;

	bus_width = 0;
	cd_disable = 0;

	card_errors = 0;
	predefined_count = 0;
}

uint32_t SDIOController::read(uint32_t addr) {
	switch (addr) {
		case SDIO_COMMAND: return (command << 16) | transfer_mode;
		case SDIO_RESPONSE0: return result0;
		case SDIO_RESPONSE1: return result1;
		case SDIO_RESPONSE2: return result2;
		case SDIO_RESPONSE3: return result3;
		case SDIO_STATE: return present_state();
		case SDIO_CONTROL: return control;
		case SDIO_CLOCK_CONTROL: return clock_control | (timeout_control << 16);
		case SDIO_INT_STATUS: return int_status;
		case SDIO_INT_ENABLE: return int_enable;
		case SDIO_INT_SIGNAL: return int_signal;
		case SDIO_CAPABILITIES_HI: return capabilities >> 32;
	}

	Logger::warning("Unknown sdio read: 0x%X", addr);
	return 0;
}

void SDIOController::write(uint32_t addr, uint32_t value) {
	if (addr == SDIO_DMA_ADDRESS) dma_addr = value;
	else if (addr == SDIO_BLOCK_SIZE) {
		block_size = value & 0xFFF;
		block_count = value >> 16;
	}
	else if (addr == SDIO_ARGUMENT) argument = value;
	else if (addr == SDIO_COMMAND) {
		transfer_mode = value & 0xFFFF;
		command = value >> 16;

		result0 = 0;
		result1 = 0;
		result2 = 0;
		result3 = 0;

		int index = (command >> 8) & 0x3F;
		if (app_cmd) {
			process_app_command(index);
			app_cmd = false;
		}
		else {
			process_command(index);
		}

		int_status |= 3;
	}
	else if (addr == SDIO_CONTROL) control = value;
	else if (addr == SDIO_CLOCK_CONTROL) {
		clock_control = value & 0xFFFF;
		if (clock_control & 1) {
			clock_control |= 2;
		}
		timeout_control = (value >> 16) & 0xFF;

		int software_reset = (value >> 24) & 0xFF;
		if (software_reset & 1) {
			reset();
		}
	}
	else if (addr == SDIO_INT_STATUS) int_status &= value ^ 0xFFFFFF;
	else if (addr == SDIO_INT_ENABLE) {
		int_enable = value;
	}
	else if (addr == SDIO_INT_SIGNAL) {
		int_signal = value;
	}
	else {
		Logger::warning("Unknown sdio write: 0x%X (0x%08X)", addr, value);
	}
}

// Present state register (SD host controller spec): card inserted, stable,
// card detect pin, DAT/CMD lines high; bit 19 is the write protect pin
// (1 = writable).
uint32_t SDIOController::present_state() {
	if (!card->is_present()) return 0;
	return 0x01F70000 | (card->is_write_protected() ? 0 : 0x80000);
}

// R1 card status: error bits of the last command, current state,
// READY_FOR_DATA
uint32_t SDIOController::card_status() {
	uint32_t status = card_errors | (state << 9) | 0x100;
	card_errors = 0;
	return status;
}

// Number of blocks of a multiple block transfer: the count set by CMD23,
// otherwise the block count register.
uint32_t SDIOController::transfer_blocks() {
	if (predefined_count) {
		uint32_t count = predefined_count;
		predefined_count = 0;
		return count;
	}
	if (!(transfer_mode & 2)) {
		// Without block count enable the transfer only ends with CMD12,
		// which can not be modeled with one SDMA copy.
		Logger::warning("SDIO: multiple block transfer without block count enable, using the block count register");
	}
	return block_count;
}

void SDIOController::read_blocks(uint32_t count) {
	Logger::trace("SDIO read: block 0x%X, count %i, dma 0x%08X", argument, count, dma_addr);
	uint64_t offset = (uint64_t)argument << 9;
	uint32_t length = count * block_size;
	if (block_size != 512) {
		Logger::warning("SDIO read with unsupported block size %i", block_size);
		card_errors |= R1_BLOCK_LEN_ERROR;
	}
	else if (!card->is_in_range(offset, length)) {
		Logger::warning("SDIO read out of range: block 0x%X, count %i", argument, count);
		card_errors |= R1_OUT_OF_RANGE;
	}
	else {
		physmem->write(dma_addr, card->read(offset, length));
	}
	result0 = card_status();
}

void SDIOController::write_blocks(uint32_t count) {
	Logger::trace("SDIO write: block 0x%X, count %i, dma 0x%08X", argument, count, dma_addr);
	uint64_t offset = (uint64_t)argument << 9;
	uint32_t length = count * block_size;
	if (block_size != 512) {
		Logger::warning("SDIO write with unsupported block size %i", block_size);
		card_errors |= R1_BLOCK_LEN_ERROR;
	}
	else if (card->is_write_protected()) {
		card_errors |= R1_WP_VIOLATION;
	}
	else if (!card->is_in_range(offset, length)) {
		Logger::warning("SDIO write out of range: block 0x%X, count %i", argument, count);
		card_errors |= R1_OUT_OF_RANGE;
	}
	else {
		Buffer data = physmem->read(dma_addr, length);
		if (card->write(offset, data.get(), length)) {
			card->flush();
		}
		else {
			card_errors |= R1_WP_VIOLATION;
		}
	}
	result0 = card_status();
}

void SDIOController::send_data(const uint8_t *data, uint32_t size) {
	physmem->write(dma_addr, data, size);
}

bool SDIOController::has_data() {
	return command & 0x20;
}

void SDIOController::process_app_command(int command) {
	if (command == SET_BUS_WIDTH) {
		bus_width = argument & 3;
		result0 = card_status() | 0x20;
	}
	else if (command == SD_STATUS) {
		if (has_data()) {
			uint8_t status[64] = {};
			status[0] = bus_width == 2 ? 0x80 : 0; // DAT_BUS_WIDTH
			send_data(status, sizeof(status));
		}
		result0 = card_status() | 0x20;
	}
	else if (command == SD_SEND_OP_COND) {
		result0 = 0x300000;
		if (argument & result0) {
			result0 |= 0xC0000000;
		}
	}
	else if (command == SET_CLR_CARD_DETECT) {
		result0 = card_status() | 0x20;
	}
	else if (command == SEND_SCR) {
		uint8_t scr[8];
		if (!card->get_scr(scr)) {
			Logger::warning("SDIO: SEND_SCR to a card without SCR");
			card_errors |= R1_ILLEGAL_COMMAND;
		}
		else if (has_data()) {
			send_data(scr, sizeof(scr));
		}
		result0 = card_status() | 0x20;
	}
	else {
		Logger::warning("Unknown sdio app command: %i", command);
	}
}

void SDIOController::process_command(int command) {
	if (command == GO_IDLE_STATE) {
		state = STATE_IDLE;
	}
	else if (command == ALL_SEND_CID) {}
	else if (command == SEND_RELATIVE_ADDR) result0 = 0x400;
	else if (command == IO_SEND_OP_COND) {
		int_status |= 0x8000;
	}
	else if (command == SWITCH_FUNC) {
		if (has_data()) {
			// Switch function status: group 1 supports default and high
			// speed, all other groups only the default function
			uint8_t status[64] = {
				0x00, 0x64, 0x80, 0x01, 0x80, 0x01, 0x80, 0x01,
				0x80, 0x01, 0x80, 0x01, 0x80, 0x03
			};
			uint32_t selection = 0;
			for (int group = 0; group < 6; group++) {
				int function = (argument >> (group * 4)) & 0xF;
				if (function == 0xF) function = 0;
				else if (function != 0 && !(group == 0 && function == 1)) {
					function = 0xF;
				}
				selection |= function << (group * 4);
			}
			status[14] = selection >> 16;
			status[15] = selection >> 8;
			status[16] = selection;
			status[17] = 1; // data structure version
			send_data(status, sizeof(status));
			result0 = card_status();
		}
	}
	else if (command == SELECT_CARD) {
		state = STATE_STBY;
		result0 = card_status();
	}
	else if (command == SEND_IF_COND) result0 = argument & 0xFFF;
	else if (command == SEND_CSD) {
		result3 = (card->csd.data[0] >> 8) | (card->csd.data[3] << 24);
		result2 = (card->csd.data[1] >> 8) | (card->csd.data[0] << 24);
		result1 = (card->csd.data[2] >> 8) | (card->csd.data[1] << 24);
		result0 = (card->csd.data[3] >> 8) | (card->csd.data[2] << 24);
	}
	else if (command == STOP_TRANSMISSION) {
		card->flush();
		result0 = card_status();
	}
	else if (command == SEND_STATUS) {
		state = STATE_TRAN;
		result0 = card_status();
	}
	else if (command == SET_BLOCKLEN) {
		result0 = card_status();
	}
	else if (command == READ_SINGLE_BLOCK) read_blocks(1);
	else if (command == READ_MULTIPLE_BLOCK) read_blocks(transfer_blocks());
	else if (command == SET_BLOCK_COUNT) {
		predefined_count = argument & 0xFFFF;
		result0 = card_status();
	}
	else if (command == WRITE_BLOCK) write_blocks(1);
	else if (command == WRITE_MULTIPLE_BLOCK) write_blocks(transfer_blocks());
	else if (command == IO_RW_DIRECT) {
		int function = (argument >> 28) & 7;
		int address = (argument >> 9) & 0x1FFFF;
		if (argument >> 31) {
			write_register(function, address, argument & 0xFF);
			if ((argument >> 27) & 1) {
				result0 = read_register(function, address);
			}
		}
		else {
			result0 = read_register(function, address);
		}
	}
	else if (command == APP_CMD) {
		result0 = 0x20;
		app_cmd = true;
	}
	else {
		Logger::warning("Unknown sdio command: %i", command);
	}
}

uint8_t SDIOController::read_register(int function, int address) {
	if (function == 0) {
		switch (address) {
			case 7: return bus_width | (cd_disable << 7);
			case 9: return 0;
			case 10: return 0x10;
			case 11: return 0;
			case 19: return 1;
		}
		
		if (address >= 0x1000 && address < 0x1000 + sizeof(SDIOCardInfo)) {
			return SDIOCardInfo[address - 0x1000];
		}
	}
	
	Logger::warning("Unknown sdio register read: %i %i", function, address);
	return 0;
}

void SDIOController::write_register(int function, int address, uint8_t value) {
	if (function == 0) {
		if (address == 6) {}
		else if (address == 7) {
			bus_width = value & 3;
			cd_disable = value >> 7;
		}
		else {
			Logger::warning("Unknown sdio register write: %i %i (%i)", function, address, value);
		}
	}
	else {
		Logger::warning("Unknown sdio register write: %i %i (%i)", function, address, value);
	}
}

bool SDIOController::check_interrupts() {
	return int_status & int_enable & int_signal;
}
