
#include "hardware/sdio.h"
#include "common/logger.h"
#include "common/exceptions.h"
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

// 32GB consoles use different eMMC chips with slightly different sizes, so
// the dump is used with its real size.
//
// The card does not implement flush(): the controller calls it after every
// write command, and an fsync of the large overlay each time would slow the
// emulation down. Written data is in the host's page cache immediately (it
// survives a crash or kill of the emulator) and is synced on exit.
// A blank eMMC reads zeros (the erased state of the 32 GB console's chip is
// not checked [V]).
MLCCard::MLCCard(const std::string &path, ImageFile::Mode mode, bool blank) :
	image(path, mode, 512, blank ? BLANK_SIZE_32GB : 0, 0)
{
	is_32gb = image.get_size() >= 0x1DB800000;

	csd.csize_lo = is_32gb ? 0xFFFF : 0x3FFF;
}

Buffer MLCCard::read(uint64_t offset, uint32_t length) {
	Buffer buffer(length);
	if (!image.is_in_range(offset, length)) {
		// [HACK] The eMMC would report OUT_OF_RANGE. The current dump is
		// incomplete, so reads past its end return zeros until a complete
		// dump is available.
		Logger::warning("MLC read beyond end of dump: offset 0x%X, size 0x%X", offset, length);
		memset(buffer.get(), 0, length);
		uint64_t size = image.get_size();
		if (offset < size) {
			image.read(offset, buffer.get(), size - offset);
		}
		return buffer;
	}
	image.read(offset, buffer.get(), length);
	return buffer;
}

bool MLCCard::write(uint64_t offset, const uint8_t *data, uint32_t length) {
	if (!image.is_in_range(offset, length)) {
		// Past the end of the incomplete dump (see read), nothing to write
		// into
		Logger::warning("MLC write beyond end of dump ignored: offset 0x%X, size 0x%X", offset, length);
		return false;
	}
	return image.write(offset, data, length);
}


bool SDIOCard::write(uint64_t offset, const uint8_t *data, uint32_t size) {
	Logger::warning("Unsupported sdio card write (offset 0x%X, size 0x%X)", offset, size);
	return false;
}


Buffer DummyCard::read(uint64_t offset, uint32_t size) {
	Logger::warning("Unknown sdio controller read");
	return Buffer(size);
}


// R1 card status error bits
static const uint32_t R1_OUT_OF_RANGE = 1u << 31;
static const uint32_t R1_BLOCK_LEN_ERROR = 1 << 29;
static const uint32_t R1_WP_VIOLATION = 1 << 26;
static const uint32_t R1_ILLEGAL_COMMAND = 1 << 22;

// R5 response (CMD52/CMD53): IO_CURRENT_STATE = CMD, and the ERROR flag
static const uint32_t R5_STATE_CMD = 0x1000;
static const uint32_t R5_ERROR = 0x800;

// Normal and error interrupt status bits
static const uint32_t INT_COMMAND_COMPLETE = 1 << 0;
static const uint32_t INT_TRANSFER_COMPLETE = 1 << 1;
static const uint32_t INT_BUFFER_WRITE_READY = 1 << 4;
static const uint32_t INT_BUFFER_READ_READY = 1 << 5;
static const uint32_t INT_CARD = 1 << 8;
static const uint32_t INT_ERROR = 1 << 15;
static const uint32_t INT_COMMAND_TIMEOUT = 1 << 16;


SDIOController::SDIOController(PhysicalMemory *physmem, SDIOCard *card) {
	this->physmem = physmem;
	this->card = card;
}

SDIOController::~SDIOController() {
	card->flush();
	delete card;
}

void SDIOController::reset() {
	card->reset();
	reset_host();
}

// Software reset of the host controller (clock control register); the card
// keeps its state
void SDIOController::reset_host() {
	dma_addr = 0;
	block_size = 0;
	block_count = 0;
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

	// Timeout and base clock 48 MHz, 1024 byte blocks, high speed, SDMA,
	// suspend/resume, 3.3 V; no ADMA. Host controller version 1.00, maximum
	// current 4 mA at 3.3 V [RE: register values of all four controllers on
	// a retail console; IOS-NET sdstd_start_clock 123666cc only accepts a
	// timeout clock of 48 MHz].
	capabilities = 0x01E130B0;

	pio_buffer.clear();
	pio_offset = 0;
	pio_read = false;
	pio_memory = false;
	pio_card_offset = 0;
	pio_function = 0;
	pio_address = 0;
	pio_increment = false;

	state = STATE_IDLE;
	app_cmd = false;

	bus_width = 0;
	cd_disable = 0;

	card_errors = 0;
	predefined_count = 0;
}

uint32_t SDIOController::read(uint32_t addr) {
	switch (addr) {
		case SDIO_DMA_ADDRESS: return dma_addr;
		case SDIO_BLOCK_SIZE: return block_size | (block_count << 16);
		case SDIO_ARGUMENT: return argument;
		case SDIO_COMMAND: return (command << 16) | transfer_mode;
		case SDIO_RESPONSE0: return result0;
		case SDIO_RESPONSE1: return result1;
		case SDIO_RESPONSE2: return result2;
		case SDIO_RESPONSE3: return result3;
		case SDIO_STATE: return present_state();
		case SDIO_CONTROL: return control;
		case SDIO_CLOCK_CONTROL: return clock_control | (timeout_control << 16);
		case SDIO_BUFFER_DATA: return read_buffer();
		case SDIO_INT_STATUS: return interrupt_status();
		case SDIO_INT_ENABLE: return int_enable;
		case SDIO_INT_SIGNAL: return int_signal;
		case SDIO_CAPABILITIES: return (uint32_t)capabilities;
		case SDIO_CAPABILITIES_HI: return capabilities >> 32;
		case SDIO_MAX_CURRENT: return 1;
		case SDIO_VERSION: return 0;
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
		bool io_command = index == IO_SEND_OP_COND || index == IO_RW_DIRECT || index == IO_RW_EXTENDED;
		if (io_command && !card->is_io_card()) {
			// Only SDIO cards answer the I/O commands
			int_status |= INT_COMMAND_TIMEOUT;
		}
		else if (app_cmd) {
			process_app_command(index);
			app_cmd = false;
			int_status |= INT_COMMAND_COMPLETE | INT_TRANSFER_COMPLETE;
		}
		else {
			process_command(index);
			int_status |= INT_COMMAND_COMPLETE;
			// A PIO transfer completes when the last byte went through the
			// buffer data port
			if (index != IO_RW_EXTENDED && pio_offset >= pio_buffer.size()) {
				int_status |= INT_TRANSFER_COMPLETE;
			}
		}
	}
	else if (addr == SDIO_BUFFER_DATA) write_buffer(value);
	else if (addr == SDIO_CONTROL) control = value;
	else if (addr == SDIO_CLOCK_CONTROL) {
		clock_control = value & 0xFFFF;
		if (clock_control & 1) {
			clock_control |= 2;
		}
		timeout_control = (value >> 16) & 0xFF;

		int software_reset = (value >> 24) & 0xFF;
		if (software_reset & 1) {
			reset_host();
		}
	}
	else if (addr == SDIO_INT_STATUS) int_status &= ~value; // write 1 to clear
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
	uint32_t state = 0x01F70000 | (card->is_write_protected() ? 0 : 0x80000);
	if (pio_offset < pio_buffer.size()) {
		// DAT line active, read or write transfer active, buffer enabled
		state |= 6 | (pio_read ? 0xA00 : 0x500);
	}
	return state;
}

// The card interrupt status follows the interrupt line of the card while it
// is enabled (SD host controller spec), it can not be cleared by the host.
// Bit 15 (error interrupt) is not a latch of its own: it is set while any
// bit of the error interrupt status (upper 16 bits) is set and clears with
// them (SD host controller spec). boot0 relies on this: after CMD5 times out
// on a memory card it only clears the timeout bit and then checks bit 15
// on the next command (0xFFFF0F8C).
uint32_t SDIOController::interrupt_status() {
	uint32_t status = int_status & ~INT_ERROR;
	if (status >> 16) {
		status |= INT_ERROR;
	}
	if ((int_enable & INT_CARD) && card->io_interrupt()) {
		status |= INT_CARD;
	}
	return status;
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
	else if (transfer_mode & 1) {
		physmem->write(dma_addr, card->read(offset, length));
		count_blocks(count);
	}
	else {
		// Without DMA enable the host reads the data through the buffer
		// data port (boot0 does this, 0xFFFF143C)
		Buffer data = card->read(offset, length);
		start_memory_pio(true, offset);
		pio_buffer.assign(data.get(), data.get() + length);
		int_status |= INT_BUFFER_READ_READY;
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
	else if (transfer_mode & 1) {
		Buffer data = physmem->read(dma_addr, length);
		if (card->write(offset, data.get(), length)) {
			card->flush();
		}
		else {
			card_errors |= R1_WP_VIOLATION;
		}
		count_blocks(count);
	}
	else {
		start_memory_pio(false, offset);
		pio_buffer.assign(length, 0);
		int_status |= INT_BUFFER_WRITE_READY;
	}
	result0 = card_status();
}

// With block count enable the host controller counts the block count
// register down for every block it transferred (SD host controller spec);
// boot0 checks that it reached 0 after a read (0xFFFF1514).
void SDIOController::count_blocks(uint32_t blocks) {
	if (transfer_mode & 2) {
		block_count = blocks < block_count ? block_count - blocks : 0;
	}
}

void SDIOController::start_memory_pio(bool read, uint64_t offset) {
	pio_read = read;
	pio_memory = true;
	pio_card_offset = offset;
	pio_offset = 0;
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
	else if (command == SEND_RELATIVE_ADDR) {
		// R6: new RCA and card status bits; an I/O only card is not in a
		// memory card state [V: status 0 for the I/O card]
		result0 = card->relative_address() << 16;
		if (!card->is_io_card()) {
			result0 |= 0x400;
		}
	}
	else if (command == IO_SEND_OP_COND) {
		// R4: the card is always ready (power up finished)
		result0 = 0x80000000 | card->io_op_cond();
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
		if (card->is_io_card()) {
			// An I/O only card reports state 15 (I/O mode) and nothing else
			// [RE: IOS-NET sdstd_client_init 12368108 expects exactly 0x1E00]
			result0 = 0x1E00;
		}
		else {
			result0 = card_status();
		}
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
	else if (command == IO_RW_DIRECT) io_rw_direct();
	else if (command == IO_RW_EXTENDED) io_rw_extended();
	else if (command == APP_CMD) {
		result0 = 0x20;
		app_cmd = true;
	}
	else {
		Logger::warning("Unknown sdio command: %i", command);
	}
}

// CMD52: one byte, written and/or read back (RAW flag)
void SDIOController::io_rw_direct() {
	bool write = argument >> 31;
	int function = (argument >> 28) & 7;
	bool read_after_write = (argument >> 27) & 1;
	uint32_t address = (argument >> 9) & 0x1FFFF;
	uint8_t data = argument & 0xFF;

	bool ok = true;
	if (write) {
		ok = card->io_write(function, address, false, &data, 1);
	}
	if (ok && (!write || read_after_write)) {
		ok = card->io_read(function, address, false, &data, 1);
	}
	else if (write) {
		data = 0;
	}
	result0 = ok ? R5_STATE_CMD | data : R5_STATE_CMD | R5_ERROR;
}

// CMD53: the data goes through the buffer data port (PIO). A read fetches
// the bytes from the card now; a write gives them to the card once the host
// has written all of them.
void SDIOController::io_rw_extended() {
	bool write = argument >> 31;
	bool block_mode = (argument >> 27) & 1;
	uint32_t count = argument & 0x1FF;

	uint32_t size;
	if (block_mode) {
		if (count == 0) {
			Logger::warning("SDIO: CMD53 with an infinite block count is not supported");
		}
		size = count * block_size;
	}
	else {
		size = count ? count : 512;
	}

	pio_function = (argument >> 28) & 7;
	pio_increment = (argument >> 26) & 1;
	pio_address = (argument >> 9) & 0x1FFFF;
	pio_read = !write;
	pio_memory = false;
	pio_buffer.assign(size, 0);
	pio_offset = 0;
	result0 = R5_STATE_CMD;
	
	if (size == 0) return;

	if (pio_read) {
		if (!card->io_read(pio_function, pio_address, pio_increment, pio_buffer.data(), size)) {
			result0 |= R5_ERROR;
		}
		int_status |= INT_BUFFER_READ_READY;
	}
	else {
		int_status |= INT_BUFFER_WRITE_READY;
	}
}

// During a PIO transfer the buffer becomes ready again after every block
// of the block size register
static bool end_of_block(uint32_t offset, uint32_t block_size) {
	return block_size && offset % block_size == 0;
}

// The buffer data port carries the bytes in little endian order
uint32_t SDIOController::read_buffer() {
	if (!pio_read || pio_offset >= pio_buffer.size()) {
		return 0;
	}

	uint32_t value = 0;
	for (int i = 0; i < 4 && pio_offset < pio_buffer.size(); i++) {
		value |= (uint32_t)pio_buffer[pio_offset++] << (i * 8);
	}

	if (pio_memory && end_of_block(pio_offset, block_size)) {
		count_blocks(1);
	}
	if (pio_offset >= pio_buffer.size()) {
		pio_buffer.clear();
		pio_offset = 0;
		int_status |= INT_TRANSFER_COMPLETE;
	}
	else if (end_of_block(pio_offset, block_size)) {
		int_status |= INT_BUFFER_READ_READY;
	}
	return value;
}

void SDIOController::write_buffer(uint32_t value) {
	if (pio_read || pio_offset >= pio_buffer.size()) {
		Logger::warning("SDIO: buffer data port write without a write transfer");
		return;
	}

	for (int i = 0; i < 4 && pio_offset < pio_buffer.size(); i++) {
		pio_buffer[pio_offset++] = value >> (i * 8);
	}
	if (pio_memory && end_of_block(pio_offset, block_size)) {
		count_blocks(1);
	}

	if (pio_offset >= pio_buffer.size()) {
		if (pio_memory) {
			if (card->write(pio_card_offset, pio_buffer.data(), pio_buffer.size())) {
				card->flush();
			}
			else {
				card_errors |= R1_WP_VIOLATION;
			}
		}
		else {
			card->io_write(pio_function, pio_address, pio_increment, pio_buffer.data(), pio_buffer.size());
		}
		pio_buffer.clear();
		pio_offset = 0;
		int_status |= INT_TRANSFER_COMPLETE;
	}
	else if (end_of_block(pio_offset, block_size)) {
		int_status |= INT_BUFFER_WRITE_READY;
	}
}

bool SDIOController::check_interrupts() {
	return interrupt_status() & int_enable & int_signal;
}
