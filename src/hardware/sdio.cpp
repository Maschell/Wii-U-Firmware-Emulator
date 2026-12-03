
#include "hardware/sdio.h"
#include "hardware/sdimage.h"
#include "common/logger.h"
#include "common/memorymappedfile.h"
#include "physicalmemory.h"
#include "hardware.h"

#include <cstdio>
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
	FILE* f = fopen("files/mlc.bin", "rb");
	if (!f) {
		runtime_error("Failed to open \"files/mlc.bin\"");
	}
	// 64-bit seek/tell: the dump is larger than 4 GiB (and long is 32 bits on Windows)
#ifdef _WIN32
	_fseeki64(f, 0, SEEK_END);
	size = _ftelli64(f);
#else
	fseeko(f, 0, SEEK_END);
	size = ftello(f);
#endif
	fclose(f);

	is_32gb = size >= 0x1DB800000;

	csd.csize_lo = is_32gb ? 0xFFFF : 0x3FFF;

	// 32GB consoles use different eMMC chips with slightly different sizes,
	// so map the dump as it is instead of assuming a fixed size.
	data = memory_mapped_file_open("files/mlc.bin", size);
}

MLCCard::~MLCCard() {
	memory_mapped_file_close(data, size);
}

Buffer MLCCard::read(uint64_t offset, uint32_t length) {
	if (offset >= size || length > size - offset) {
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

SDIOController::SDIOController(PhysicalMemory *physmem, Type type) {
	this->physmem = physmem;
	this->type = type;
	
	if (type == TYPE_MLC) card = new MLCCard();
	else if (type == TYPE_SD && !SDOptions::image.empty()) {
		card = new SDImageCard(SDOptions::image, SDOptions::mode);
	}
	else {
		card = new DummyCard();
	}
}

SDIOController::~SDIOController() {
	card->flush();
	delete card;
}

bool SDIOController::is_sd_card() {
	return type == TYPE_SD && card->isPresent();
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
	if (is_sd_card()) {
		switch (addr) {
			// Present state: card inserted, stable, card detect pin,
			// DAT/CMD lines high; bit 19 = write protect pin (1 = writable)
			case SDIO_STATE: return 0x01F70000 | (card->isWriteProtected() ? 0 : 0x80000);
			case SDIO_INT_ENABLE: return int_enable;
			case SDIO_INT_SIGNAL: return int_signal;
		}
	}

	switch (addr) {
		case SDIO_COMMAND: return (command << 16) | transfer_mode;
		case SDIO_RESPONSE0: return result0;
		case SDIO_RESPONSE1: return result1;
		case SDIO_RESPONSE2: return result2;
		case SDIO_RESPONSE3: return result3;
		case SDIO_STATE: return 0;
		case SDIO_CONTROL: return control;
		case SDIO_CLOCK_CONTROL: return clock_control | (timeout_control << 16);
		case SDIO_INT_STATUS: return int_status;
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

// R1 card status error bits
static const uint32_t R1_OUT_OF_RANGE = 1u << 31;
static const uint32_t R1_BLOCK_LEN_ERROR = 1 << 29;
static const uint32_t R1_WP_VIOLATION = 1 << 26;

static const int SD_LOGGED_TRANSFERS = 20;
static int sd_transfer_count = 0;

uint32_t SDIOController::card_status() {
	uint32_t status = card_errors | (state << 9) | 0x100; // READY_FOR_DATA
	card_errors = 0;
	return status;
}

uint32_t SDIOController::transfer_blocks() {
	if (predefined_count) {
		uint32_t count = predefined_count;
		predefined_count = 0;
		return count;
	}
	if (transfer_mode & 2) return block_count; // block count enable
	return 1;
}

static void log_sd_transfer(const char *type, uint32_t argument, uint32_t count, uint32_t dma_addr, uint16_t block_size) {
	if (sd_transfer_count < SD_LOGGED_TRANSFERS) {
		Logger::warning(
			"SD %s: block 0x%X, count %i, dma 0x%08X, block size %i, sdma boundary %i",
			std::string(type), argument, count, dma_addr, block_size & 0xFFF, (block_size >> 12) & 7
		);
		if (++sd_transfer_count == SD_LOGGED_TRANSFERS) {
			Logger::warning("SD: further transfers are not logged");
		}
	}
}

void SDIOController::read_blocks(uint32_t count) {
	log_sd_transfer("read", argument, count, dma_addr, block_size);
	uint64_t offset = (uint64_t)argument << 9; // SDHC: block addressing
	uint32_t length = count * 512;
	if ((block_size & 0xFFF) != 512) {
		Logger::warning("SD read with unsupported block size %i", block_size & 0xFFF);
		card_errors |= R1_BLOCK_LEN_ERROR;
	}
	else if (!card->isInRange(offset, length)) {
		Logger::warning("SD read out of range: block 0x%X, count %i", argument, count);
		card_errors |= R1_OUT_OF_RANGE;
	}
	else {
		physmem->write(dma_addr, card->read(offset, length));
	}
	result0 = card_status();
}

void SDIOController::write_blocks(uint32_t count) {
	log_sd_transfer("write", argument, count, dma_addr, block_size);
	uint64_t offset = (uint64_t)argument << 9;
	uint32_t length = count * 512;
	if ((block_size & 0xFFF) != 512) {
		Logger::warning("SD write with unsupported block size %i", block_size & 0xFFF);
		card_errors |= R1_BLOCK_LEN_ERROR;
	}
	else if (card->isWriteProtected()) {
		card_errors |= R1_WP_VIOLATION;
	}
	else if (!card->isInRange(offset, length)) {
		Logger::warning("SD write out of range: block 0x%X, count %i", argument, count);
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

void SDIOController::process_app_command(int command) {
	if (is_sd_card()) {
		bool data = this->command & 0x20;
		if (command == SEND_SCR) {
			// SD spec 2.0, SDHC security, 1 and 4 bit bus
			uint8_t scr[8] = {0x02, 0x35, 0, 0, 0, 0, 0, 0};
			if (data) send_data(scr, sizeof(scr));
			result0 = card_status() | 0x20;
			return;
		}
		if (command == SD_STATUS) {
			uint8_t status[64] = {};
			status[0] = bus_width == 2 ? 0x80 : 0; // DAT_BUS_WIDTH
			if (data) send_data(status, sizeof(status));
			result0 = card_status() | 0x20;
			return;
		}
		if (command == SET_CLR_CARD_DETECT) {
			result0 = card_status() | 0x20;
			return;
		}
	}

	if (command == SET_BUS_WIDTH) {
		bus_width = argument & 3;
		result0 = (state << 9) | 0x120;
	}
	else if (command == SD_STATUS) result0 = (state << 9) | 0x120;
	else if (command == SD_SEND_OP_COND) {
		result0 = 0x300000;
		if (argument & result0) {
			result0 |= 0xC0000000;
		}
	}
	else {
		Logger::warning("Unknown sdio app command: %i", command);
	}
}

void SDIOController::process_command(int command) {
	if (is_sd_card()) {
		bool data = this->command & 0x20;
		switch (command) {
			case READ_SINGLE_BLOCK:
				read_blocks(1);
				return;
			case READ_MULTIPLE_BLOCK:
				read_blocks(transfer_blocks());
				return;
			case WRITE_BLOCK:
				write_blocks(1);
				return;
			case WRITE_MULTIPLE_BLOCK:
				write_blocks(transfer_blocks());
				return;
			case SET_BLOCK_COUNT:
				predefined_count = argument & 0xFFFF;
				result0 = card_status();
				return;
			case STOP_TRANSMISSION:
				card->flush();
				result0 = card_status();
				return;
			case SEND_STATUS:
				state = STATE_TRAN;
				result0 = card_status();
				return;
			case SWITCH_FUNC:
				if (data) {
					// Switch function status: group 1 supports default and
					// high speed, all other groups only the default function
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
				}
				result0 = card_status();
				return;
		}
	}

	if (command == GO_IDLE_STATE) {
		state = STATE_IDLE;
	}
	else if (command == ALL_SEND_CID) {}
	else if (command == SEND_RELATIVE_ADDR) result0 = 0x400;
	else if (command == IO_SEND_OP_COND) {
		int_status |= 0x8000;
	}
	else if (command == SWITCH_FUNC) {}
	else if (command == SELECT_CARD) {
		state = STATE_STBY;
		result0 = (state << 9) | 0x100;
	}
	else if (command == SEND_IF_COND) result0 = argument & 0xFFF;
	else if (command == SEND_CSD) {
		result3 = (card->csd.data[0] >> 8) | (card->csd.data[3] << 24);
		result2 = (card->csd.data[1] >> 8) | (card->csd.data[0] << 24);
		result1 = (card->csd.data[2] >> 8) | (card->csd.data[1] << 24);
		result0 = (card->csd.data[3] >> 8) | (card->csd.data[2] << 24);
	}
	else if (command == SEND_STATUS) {
		state = STATE_TRAN;
		result0 = (state << 9) | 0x100;
	}
	else if (command == SET_BLOCKLEN) {
		result0 = (state << 9) | 0x100;
	}
	else if (command == READ_MULTIPLE_BLOCK) {
		Buffer data = card->read((uint64_t)argument << 9, block_count * block_size);
		physmem->write(dma_addr, data);
	}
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
