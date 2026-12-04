
#pragma once

#include "common/imagefile.h"

#include <cstdint>


class PhysicalMemory;


class NANDBank {
public:
	enum Register {
		NAND_CTRL = 0,
		NAND_CONFIG = 4,
		NAND_ADDR1 = 8,
		NAND_ADDR2 = 0xC,
		NAND_DATABUF = 0x10,
		NAND_ECCBUF = 0x14
	};
	
	void prepare(PhysicalMemory *physmem, ImageFile *slc, ImageFile *slccmpt);
	void reset();
	
	void set_bank(bool cmpt);
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
	void process_config();
	
	bool check_interrupts();
	
private:
	void parse_addr(int flags);
	
	void process_ctrl(uint32_t value);
	void process_command(int command, int length);
	bool check_page(uint32_t length);
	void erase_block();
	
	bool interrupt;
	
	uint32_t ctrl;
	uint32_t config;
	uint32_t addr1;
	uint32_t addr2;
	uint32_t databuf;
	uint32_t eccbuf;
	
	uint32_t pagenum;
	uint32_t pageoff;
	
	ImageFile *slc;
	ImageFile *slccmpt;

	ImageFile *file;
	
	PhysicalMemory *physmem;
};


class NANDController {
public:
	enum Register {
		NAND_BANK = 0xD010018,
		NAND_BANK_CTRL = 0xD010030,
		NAND_INT_MASK = 0xD010034,
		
		NAND_MAIN_START = 0xD010000,
		NAND_MAIN_END = 0xD010018,
		
		NAND_BANKS_START = 0xD010040,
		NAND_BANKS_END = 0xD010100
	};
	
	// A page has 0x800 bytes of data and 0x40 bytes of spare area
	static const uint32_t PAGE_SIZE = 0x840;

	// Size of the SLC and of the SLCCMPT (0x40000 pages)
	static const uint64_t FLASH_SIZE = 0x21000000;

	// slc_path, slccmpt_path: the dumps (Options::consoleFile); blank:
	// erased flash instead of the dumps (Options::blankStorage)
	NANDController(PhysicalMemory *physmem, const std::string &slc_path,
		const std::string &slccmpt_path, ImageFile::Mode mode, bool blank);
	
	void reset();
	
	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);
	
	bool check_interrupts();
	
private:
	uint32_t bank;
	uint32_t bank_ctrl;
	
	NANDBank main;
	NANDBank banks[8];
	
	ImageFile slc;
	ImageFile slccmpt;
};
