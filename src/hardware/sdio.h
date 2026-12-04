
#pragma once

#include "common/buffer.h"
#include "common/imagefile.h"

#include <vector>
#include <cstdint>


class PhysicalMemory;


class SDIOCard {
public:
	SDIOCard();
	virtual ~SDIOCard();
	
	virtual Buffer read(uint64_t offset, uint32_t size) = 0;

	// Writes whole 512 byte blocks; returns false if nothing was written
	// (write protected, out of range or not supported by the card).
	virtual bool write(uint64_t offset, const uint8_t *data, uint32_t size);
	virtual void flush() {}

	// Card detect and write protect pins of the slot
	virtual bool is_present() { return false; }
	virtual bool is_write_protected() { return true; }
	
	virtual bool is_in_range(uint64_t offset, uint32_t size) { return true; }
	
	// SD configuration register (ACMD51), only SD memory cards have one
	virtual bool get_scr(uint8_t *scr) { return false; }

	// SDIO cards (I/O functions). A card without I/O functions does not
	// answer CMD5, CMD52 and CMD53.
	virtual bool is_io_card() { return false; }

	// R4 response of IO_SEND_OP_COND without the ready bit: number of
	// functions, memory present, OCR
	virtual uint32_t io_op_cond() { return 0; }

	// Relative card address that the card publishes with CMD3
	virtual uint16_t relative_address() { return 0; }

	// Data of CMD52 and CMD53. The address is the 17 bit register address of
	// the function, 'increment' the OP code of CMD53 (incrementing instead of
	// fixed address). They return false if the card rejects the access.
	virtual bool io_read(int function, uint32_t address, bool increment, uint8_t *data, uint32_t size) { return false; }
	virtual bool io_write(int function, uint32_t address, bool increment, const uint8_t *data, uint32_t size) { return false; }

	// Level of the interrupt line (DAT1) of the card
	virtual bool io_interrupt() { return false; }

	// Power on reset of the card
	virtual void reset() {}

	union CardSpecificData {
		struct {
			uint32_t tran_speed : 8;
			uint32_t nsac : 8;
			uint32_t taac : 8;
			uint32_t reserved0 : 6;
			uint32_t csd_structure : 2;

			uint32_t csize_hi : 6;
			uint32_t reserved1 : 6;
			uint32_t dsr_imp : 1;
			uint32_t read_blk_misalign : 1;
			uint32_t write_blk_misalign : 1;
			uint32_t read_bl_partial : 1;
			uint32_t read_bl_len : 4;
			uint32_t ccc : 12;

			uint32_t wp_grp_size : 7;
			uint32_t sector_size : 7;
			uint32_t erase_blk_enable : 1;
			uint32_t reserved2 : 1;
			uint32_t csize_lo : 16;

			uint32_t crc : 8;
			uint32_t reserved5 : 2;
			uint32_t file_format : 2;
			uint32_t twp_write_protect : 1;
			uint32_t perm_write_protect : 1;
			uint32_t copy : 1;
			uint32_t file_format_grp : 1;
			uint32_t reserved4 : 5;
			uint32_t write_grp_enable : 1;
			uint32_t write_bl_len : 4;
			uint32_t r2w_factor : 3;
			uint32_t reserved3 : 2;
			uint32_t wp_grp_enable : 1;
		} __attribute__((packed));
		uint32_t data[4];
	};
	CardSpecificData csd;
};


// The eMMC with the MLC file system, backed by the console's mlc.bin
class MLCCard : public SDIOCard {
public:
	// Size of the eMMC of a 32 GB console
	static const uint64_t BLANK_SIZE_32GB = 31268536320;

	// path: the dump (Options::consoleFile); blank: an empty eMMC instead
	// of the dump (Options::blankStorage)
	MLCCard(const std::string &path, ImageFile::Mode mode, bool blank);

	Buffer read(uint64_t offset, uint32_t size);
	bool write(uint64_t offset, const uint8_t *data, uint32_t size);

	// Soldered to the board: always present, no write protect switch.
	// IOSU's eMMC driver checks the write protect pin level in the present
	// state register before every write.
	bool is_present() { return true; }
	bool is_write_protected() { return false; }

private:
	bool is_32gb;
	ImageFile image;
};


class DummyCard : public SDIOCard {
public:
	Buffer read(uint64_t offset, uint32_t size);
};


class SDIOController {
public:
	enum Register {
		SDIO_DMA_ADDRESS = 0,
		SDIO_BLOCK_SIZE = 4,
		SDIO_ARGUMENT = 8,
		SDIO_COMMAND = 0xC,
		SDIO_RESPONSE0 = 0x10,
		SDIO_RESPONSE1 = 0x14,
		SDIO_RESPONSE2 = 0x18,
		SDIO_RESPONSE3 = 0x1C,
		SDIO_STATE = 0x24,
		SDIO_CONTROL = 0x28,
		SDIO_CLOCK_CONTROL = 0x2C,
		SDIO_INT_STATUS = 0x30,
		SDIO_INT_ENABLE = 0x34,
		SDIO_BUFFER_DATA = 0x20,
		SDIO_INT_SIGNAL = 0x38,
		SDIO_CAPABILITIES = 0x40,
		SDIO_CAPABILITIES_HI = 0x44,
		SDIO_MAX_CURRENT = 0x48,
		SDIO_VERSION = 0xFC
	};
	
	enum Command {
		GO_IDLE_STATE = 0,
		ALL_SEND_CID = 2,
		SEND_RELATIVE_ADDR = 3,
		IO_SEND_OP_COND = 5,
		SWITCH_FUNC = 6,
		SELECT_CARD = 7,
		SEND_IF_COND = 8,
		SEND_CSD = 9,
		STOP_TRANSMISSION = 12,
		SEND_STATUS = 13,
		SET_BLOCKLEN = 16,
		READ_SINGLE_BLOCK = 17,
		READ_MULTIPLE_BLOCK = 18,
		SET_BLOCK_COUNT = 23,
		WRITE_BLOCK = 24,
		WRITE_MULTIPLE_BLOCK = 25,
		IO_RW_DIRECT = 52,
		IO_RW_EXTENDED = 53,
		APP_CMD = 55
	};
	
	enum AppCommand {
		SET_BUS_WIDTH = 6,
		SD_STATUS = 13,
		SD_SEND_OP_COND = 41,
		SET_CLR_CARD_DETECT = 42,
		SEND_SCR = 51
	};
	
	enum State {
		STATE_IDLE = 0,
		STATE_READY = 1,
		STATE_IDENT = 2,
		STATE_STBY = 3,
		STATE_TRAN = 4,
		STATE_DATA = 5,
		STATE_RCV = 6,
		STATE_PRG = 7,
		STATE_DIS = 8
	};
	
	// The controller owns the card
	SDIOController(PhysicalMemory *physmem, SDIOCard *card);
	~SDIOController();
	
	void reset();
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
	bool check_interrupts();
	
private:
	void reset_host();
	void process_app_command(int command);
	void process_command(int command);
	
	void io_rw_direct();
	void io_rw_extended();
	uint32_t read_buffer();
	void write_buffer(uint32_t value);
	uint32_t interrupt_status();
	
	// Block transfers via SDMA
	void read_blocks(uint32_t count);
	void write_blocks(uint32_t count);
	void start_memory_pio(bool read, uint64_t offset);
	void count_blocks(uint32_t blocks);
	void send_data(const uint8_t *data, uint32_t size);
	uint32_t transfer_blocks();
	uint32_t card_status();
	uint32_t present_state();
	bool has_data();
	
	uint32_t card_errors; // error bits for the next R1 response
	uint32_t predefined_count; // CMD23
	
	PhysicalMemory *physmem;
	SDIOCard *card;
	
	State state;
	bool app_cmd;
	
	uint32_t dma_addr;
	uint16_t block_size;
	uint16_t block_count;
	uint32_t argument;
	uint16_t transfer_mode;
	uint16_t command;
	uint32_t result0;
	uint32_t result1;
	uint32_t result2;
	uint32_t result3;
	uint32_t control;
	uint16_t clock_control;
	uint8_t timeout_control;
	uint32_t int_status;
	uint32_t int_enable;
	uint32_t int_signal;
	uint64_t capabilities;

	// Programmed I/O through the buffer data port (CMD53, or block reads
	// and writes without DMA enable): the bytes of the transfer and the
	// position of the next one
	std::vector<uint8_t> pio_buffer;
	uint32_t pio_offset;
	bool pio_read;
	bool pio_memory; // a block transfer of a memory card at pio_card_offset
	uint64_t pio_card_offset;
	int pio_function;
	uint32_t pio_address;
	bool pio_increment;

	int bus_width;
	int cd_disable;
};
