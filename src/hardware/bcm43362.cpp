#include "hardware/bcm43362.h"
#include "common/logger.h"

#include <algorithm>
#include <cstdio>
#include <cstring>


// Function 0 (CCCR) registers
enum CCCRRegister {
	CCCR_REVISION = 0x00,
	CCCR_SD_REVISION = 0x01,
	CCCR_IO_ENABLE = 0x02,
	CCCR_IO_READY = 0x03,
	CCCR_INT_ENABLE = 0x04,
	CCCR_INT_PENDING = 0x05,
	CCCR_IO_ABORT = 0x06,
	CCCR_BUS_INTERFACE = 0x07,
	CCCR_CARD_CAPABILITY = 0x08,
	CCCR_CIS_POINTER = 0x09,
	CCCR_BUS_SUSPEND = 0x0C,
	CCCR_FUNCTION_SELECT = 0x0D,
	CCCR_EXEC_FLAGS = 0x0E,
	CCCR_READY_FLAGS = 0x0F,
	CCCR_BLOCK_SIZE = 0x10,
	CCCR_POWER_CONTROL = 0x12,
	CCCR_BUS_SPEED = 0x13
};

// Function basic registers, at 0x100 * function
enum FBRRegister {
	FBR_INTERFACE_CODE = 0x00,
	FBR_CIS_POINTER = 0x09,
	FBR_BLOCK_SIZE = 0x10
};

// Function 1 registers of the SDIO core [R: Broadcom sbsdio.h]
enum Function1Register {
	SBSDIO_WATERMARK = 0x10008,
	SBSDIO_DEVICE_CTL = 0x10009,
	SBSDIO_FUNC1_SBADDRLOW = 0x1000A,
	SBSDIO_FUNC1_SBADDRMID = 0x1000B,
	SBSDIO_FUNC1_SBADDRHIGH = 0x1000C,
	SBSDIO_FUNC1_FRAMECTRL = 0x1000D,
	SBSDIO_FUNC1_CHIPCLKCSR = 0x1000E,
	SBSDIO_FUNC1_SDIOPULLUP = 0x1000F,
	SBSDIO_FUNC1_MESBUSYCTRL = 0x1001D,
	SBSDIO_FUNC1_WAKEUPCTRL = 0x1001E,
	SBSDIO_FUNC1_SLEEPCSR = 0x1001F
};

// SBSDIO_FUNC1_CHIPCLKCSR bits
static const uint8_t CLKCSR_FORCE_ALP = 0x01;
static const uint8_t CLKCSR_FORCE_HT = 0x02;
static const uint8_t CLKCSR_ALP_AVAIL_REQ = 0x08;
static const uint8_t CLKCSR_HT_AVAIL_REQ = 0x10;
static const uint8_t CLKCSR_ALP_AVAIL = 0x40;
static const uint8_t CLKCSR_HT_AVAIL = 0x80;

// SBSDIO_FUNC1_FRAMECTRL bits
static const uint8_t SFC_RF_TERM = 0x01;

// A function 1 address below 0x8000 goes through the backplane window. With
// bit 15 set the access is a 32 bit (or 16 bit) register access.
static const uint32_t SBSDIO_SB_OFT_ADDR_MASK = 0x7FFF;
static const uint32_t SBSDIO_SB_ACCESS_2_4B_FLAG = 0x8000;

// Backplane addresses
static const uint32_t SI_ENUM_BASE = 0x18000000;
static const uint32_t SI_WRAPPER_BASE = 0x18100000;
static const uint32_t SI_CORE_SIZE = 0x1000;
static const uint32_t EROM_BASE = 0x18107000; // [V]

// The firmware runs from SOCRAM at backplane address 0. 240 KiB [RE: dhd
// bus->ramsize on a retail console].
static const uint32_t RAM_SIZE = 0x3C000;

// ChipCommon registers
enum ChipCommonRegister {
	CC_CHIPID = 0x000,
	CC_CAPABILITIES = 0x004,
	CC_CORECONTROL = 0x008,
	CC_CHIPSTATUS = 0x02C,
	CC_GPIOPULLUP = 0x058,
	CC_GPIOPULLDOWN = 0x05C,
	CC_CAPABILITIES_EXT = 0x0AC,
	CC_EROMPTR = 0x0FC,
	CC_PMUCONTROL = 0x600,
	CC_PMUCAPABILITIES = 0x604,
	CC_PMUSTATUS = 0x608,
	CC_RES_STATE = 0x60C,
	CC_RES_PENDING = 0x610,
	CC_MIN_RES_MASK = 0x618,
	CC_MAX_RES_MASK = 0x61C,
	CC_PMUWATCHDOG = 0x634,
	CC_CHIPCONTROL_ADDR = 0x650,
	CC_CHIPCONTROL_DATA = 0x654,
	CC_REGCONTROL_ADDR = 0x658,
	CC_REGCONTROL_DATA = 0x65C,
	CC_PLLCONTROL_ADDR = 0x660,
	CC_PLLCONTROL_DATA = 0x664
};

// Registers of every core
static const uint32_t CORE_CLK_CTL_ST = 0x1E0;
static const uint32_t CCS_ALP_AVAIL = 0x10000;
static const uint32_t CCS_HT_AVAIL = 0x20000;

// SDIO device core registers [R: Broadcom sbsdpcmdev.h]
enum SDIODRegister {
	SDIOD_CORECONTROL = 0x000,
	SDIOD_CORESTATUS = 0x004,
	SDIOD_INTSTATUS = 0x020,
	SDIOD_HOSTINTMASK = 0x024,
	SDIOD_INTMASK = 0x028,
	SDIOD_SBINTSTATUS = 0x02C,
	SDIOD_SBINTMASK = 0x030,
	SDIOD_TOSBMAILBOX = 0x040,
	SDIOD_TOHOSTMAILBOX = 0x044,
	SDIOD_TOSBMAILBOXDATA = 0x048,
	SDIOD_TOHOSTMAILBOXDATA = 0x04C
};

// SOCRAM registers
enum SOCRAMRegister {
	SOCRAM_COREINFO = 0x00,
	SOCRAM_BANKIDX = 0x10,
	SOCRAM_BANKINFO = 0x40
};

// [V] three banks of 80 KiB give the RAM size
static const uint32_t SOCRAM_BANKS = 3;
static const uint32_t SOCRAM_BANK_SIZE = 80 * 1024;

// Wrapper registers (AI DMP)
enum WrapperRegister {
	AI_IOCTRL = 0x408,
	AI_IOSTATUS = 0x500,
	AI_RESETCTRL = 0x800,
	AI_RESETSTATUS = 0x804
};

static const uint32_t SICF_CLOCK_EN = 1;
static const uint32_t SICF_FGC = 2;
static const uint32_t AIRC_RESET = 1;


// Identification of the cores as the driver read them from the EROM of a
// retail console (CIA/CIB words): manufacturer, core id, revision and the
// numbers of master/slave ports and wrappers.
struct CoreInfo {
	uint32_t cia;
	uint32_t cib;
	uint32_t base;
	uint32_t size;
	uint32_t wrapper;
};

static const CoreInfo CORES[] = {
	{0x4BF80001, 0x27004211, 0x18000000, 0x1000, 0x18100000}, // ChipCommon rev 39
	{0x4BF81201, 0x19004211, 0x18001000, 0x1000, 0x18101000}, // 802.11 rev 25
	{0x4BF82901, 0x0A004211, 0x18002000, 0x1000, 0x18102000}, // SDIO device rev 10
	{0x4BF82A01, 0x03004211, 0x18003000, 0x1000, 0x18103000}, // ARM Cortex-M3 rev 3
	{0x4BF80E01, 0x08080401, 0x18004000, 0x1000, 0x18104000}, // SOCRAM rev 8
	{0x43B13501, 0x00080201, 0x18100000, 0xA000, 0x18106000}  // ARM default slave
};

// EROM entries [R: Broadcom aiutils.c ai_scan, sbchipc.h]
static const uint32_t ER_VALID = 1;
static const uint32_t ER_MP = 2;
static const uint32_t ER_ADD = 4;
static const uint32_t ER_END = 0xE;
static const uint32_t AD_ST_SLAVE = 0x00;
static const uint32_t AD_ST_MWRAP = 0xC0;
static const uint32_t AD_ST_SWRAP = 0x80;
static const uint32_t AD_SZ_4K = 0x00;
static const uint32_t AD_SZ_SZD = 0x30;

static void add_address(std::vector<uint32_t> &erom, uint32_t base, uint32_t size, int port, uint32_t type) {
	if (size == 0x1000) {
		erom.push_back(base | (port << 8) | type | AD_SZ_4K | ER_ADD | ER_VALID);
	}
	else {
		erom.push_back(base | (port << 8) | type | AD_SZ_SZD | ER_ADD | ER_VALID);
		erom.push_back(size);
	}
}

static std::vector<uint32_t> build_erom() {
	std::vector<uint32_t> erom;
	for (const CoreInfo &core : CORES) {
		int nmp = (core.cib >> 4) & 0x1F;
		int nsp = (core.cib >> 9) & 0x1F;
		int nmw = (core.cib >> 14) & 0x1F;
		int nsw = (core.cib >> 19) & 0x1F;

		erom.push_back(core.cia);
		erom.push_back(core.cib);
		for (int i = 0; i < nmp; i++) {
			erom.push_back((i << 4) | ER_MP | ER_VALID);
		}
		add_address(erom, core.base, core.size, 0, AD_ST_SLAVE);
		if (nsp > 1) {
			// Second slave port of the SOCRAM: the memory itself
			add_address(erom, 0, RAM_SIZE, 1, AD_ST_SLAVE);
		}
		if (nmw) {
			add_address(erom, core.wrapper, 0x1000, 0, AD_ST_MWRAP);
		}
		if (nsw) {
			add_address(erom, core.wrapper, 0x1000, nsp == 1 ? 0 : 1, AD_ST_SWRAP);
		}
	}
	erom.push_back(ER_END | ER_VALID);
	return erom;
}


// CIS of the card [V: contents; the pointers 0x1070 (common), 0x1000
// (function 1) and 0x1038 (function 2) are from a retail console]. Broadcom
// vendor id 0x02D0, card id 0xA962.
static const uint32_t CIS_FUNCTION1 = 0x1000;
static const uint32_t CIS_FUNCTION2 = 0x1038;
static const uint32_t CIS_COMMON = 0x1070;

static const uint8_t CIS_FUNCTION1_DATA[] = {
	0x21, 0x02, 0x0C, 0x00, // FUNCID: SDIO
	0x22, 0x2A, 0x01, // FUNCE, function 1
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00,
	0xFF
};

static const uint8_t CIS_FUNCTION2_DATA[] = {
	0x21, 0x02, 0x0C, 0x00, // FUNCID: SDIO
	0x22, 0x2A, 0x01, // FUNCE, function 2
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00,
	0xFF
};

static const uint8_t CIS_COMMON_DATA[] = {
	0x20, 0x04, 0xD0, 0x02, 0x62, 0xA9, // MANFID: 0x02D0, 0xA962
	0x21, 0x02, 0x0C, 0x00, // FUNCID: SDIO
	0x22, 0x04, 0x00, 0x00, 0x02, 0x32, // FUNCE: block size 512, 25 MHz
	0xFF
};


BCM43362Card::BCM43362Card() {
	erom = build_erom();
	ram.resize(RAM_SIZE);
	reset();
}

void BCM43362Card::reset() {
	memset(ram.data(), 0, ram.size());

	// SDIO interface

	io_enable = 0;
	int_enable = 0;
	bus_interface = 0;
	bus_speed = 0;
	for (int i = 0; i < 3; i++) {
		block_size[i] = 0;
	}

	sbaddr = 0;
	clock_csr = 0;
	pullup = 0;
	watermark = 0;
	device_control = 0;
	mes_busy_control = 0;
	wakeup_control = 0;
	sleep_csr = 0;

	reset_backplane();
}

// Power on and watchdog reset of the chip. A watchdog reset does not reset
// the SDIO interface: the driver selects this in pmucontrol before it starts
// the watchdog [RE: IOS-NET dhdsdio_bus_reset 123529a4]. The RAM keeps its
// contents.
void BCM43362Card::reset_backplane() {
	// [V] All cores have their clock enabled and are out of reset
	for (int i = 0; i < CORE_COUNT; i++) {
		wrappers[i].ioctrl = SICF_CLOCK_EN;
		wrappers[i].resetctrl = 0;
	}

	pmu_control = 0;
	min_res_mask = 0;
	max_res_mask = 0;
	gpio_pullup = 0;
	gpio_pulldown = 0;
	chip_control_addr = 0;
	pll_control_addr = 0;
	regulator_control_addr = 0;
	for (uint32_t &value : chip_control) value = 0;
	for (uint32_t &value : pll_control) value = 0;
	for (uint32_t &value : regulator_control) value = 0;

	sdiod_core_control = 0;
	sdiod_int_status = 0;
	sdiod_host_int_mask = 0;
	sdiod_int_mask = 0;
	sdiod_sb_int_mask = 0;
	sdiod_to_sb_mailbox_data = 0;
	sdiod_to_host_mailbox_data = 0;

	socram_bank_index = 0;

	firmware_running = false;
	nvram.clear();
	memset(mac_address, 0, sizeof(mac_address));
	frames.clear();
	frame_offset = 0;
	tx_sequence = 0;
	rx_sequence = 0;
}

Buffer BCM43362Card::read(uint64_t offset, uint32_t size) {
	Logger::warning("BCM43362: memory card read");
	return Buffer(size);
}

// R4: two I/O functions, no memory; OCR 2.7 - 3.6 V [V]
uint32_t BCM43362Card::io_op_cond() {
	return (2 << 28) | 0xFF8000;
}

// [RE: retail console, sdioh_info rca = 1]
uint16_t BCM43362Card::relative_address() {
	return 1;
}

bool BCM43362Card::io_read(int function, uint32_t address, bool increment, uint8_t *data, uint32_t size) {
	if (function == 0) {
		for (uint32_t i = 0; i < size; i++) {
			data[i] = read_cccr(address + (increment ? i : 0));
		}
		return true;
	}

	if (function == 1) {
		if (address >= 0x10000) {
			for (uint32_t i = 0; i < size; i++) {
				data[i] = read_function1(address + (increment ? i : 0));
			}
			return true;
		}

		uint32_t base = backplane_address(address);
		if ((address & SBSDIO_SB_ACCESS_2_4B_FLAG) && (size == 4 || size == 2)) {
			uint32_t value = read_backplane(base, size);
			for (uint32_t i = 0; i < size; i++) {
				data[i] = value >> (i * 8);
			}
		}
		else {
			for (uint32_t i = 0; i < size; i++) {
				data[i] = read_backplane(base + (increment ? i : 0), 1);
			}
		}
		return true;
	}

	if (function == 2) {
		read_frames(data, size);
		return true;
	}

	Logger::warning("BCM43362: read from function %i (address 0x%X, size %i)", function, address, size);
	memset(data, 0, size);
	return false;
}

bool BCM43362Card::io_write(int function, uint32_t address, bool increment, const uint8_t *data, uint32_t size) {
	if (function == 0) {
		for (uint32_t i = 0; i < size; i++) {
			write_cccr(address + (increment ? i : 0), data[i]);
		}
		return true;
	}

	if (function == 1) {
		if (address >= 0x10000) {
			for (uint32_t i = 0; i < size; i++) {
				write_function1(address + (increment ? i : 0), data[i]);
			}
			return true;
		}

		uint32_t base = backplane_address(address);
		if ((address & SBSDIO_SB_ACCESS_2_4B_FLAG) && (size == 4 || size == 2)) {
			uint32_t value = 0;
			for (uint32_t i = 0; i < size; i++) {
				value |= (uint32_t)data[i] << (i * 8);
			}
			write_backplane(base, value, size);
		}
		else {
			for (uint32_t i = 0; i < size; i++) {
				write_backplane(base + (increment ? i : 0), data[i], 1);
			}
		}
		return true;
	}

	if (function == 2) {
		receive_frame(data, size);
		return true;
	}

	Logger::warning("BCM43362: write to function %i (address 0x%X, size %i)", function, address, size);
	return false;
}

// The SDIO core interrupts the host through function 1
bool BCM43362Card::io_interrupt() {
	bool function1 = sdiod_int_status & sdiod_host_int_mask;
	return (int_enable & 1) && (int_enable & 2) && function1;
}

uint8_t BCM43362Card::read_cccr(uint32_t address) {
	if (address >= CIS_FUNCTION1 && address < CIS_FUNCTION1 + sizeof(CIS_FUNCTION1_DATA)) {
		return CIS_FUNCTION1_DATA[address - CIS_FUNCTION1];
	}
	if (address >= CIS_FUNCTION2 && address < CIS_FUNCTION2 + sizeof(CIS_FUNCTION2_DATA)) {
		return CIS_FUNCTION2_DATA[address - CIS_FUNCTION2];
	}
	if (address >= CIS_COMMON && address < CIS_COMMON + sizeof(CIS_COMMON_DATA)) {
		return CIS_COMMON_DATA[address - CIS_COMMON];
	}

	if (address >= 0x100 && address < 0x300) {
		int function = address >> 8;
		uint32_t cis = function == 1 ? CIS_FUNCTION1 : CIS_FUNCTION2;
		switch (address & 0xFF) {
			case FBR_INTERFACE_CODE: return 0; // [V] no standard interface
			case FBR_CIS_POINTER: return cis & 0xFF;
			case FBR_CIS_POINTER + 1: return cis >> 8;
			case FBR_CIS_POINTER + 2: return cis >> 16;
			case FBR_BLOCK_SIZE: return block_size[function];
			case FBR_BLOCK_SIZE + 1: return block_size[function] >> 8;
		}
	}

	switch (address) {
		case CCCR_REVISION: return 0x32; // [V] SDIO 2.00, CCCR 3.0
		case CCCR_SD_REVISION: return 0x02; // [V] SD physical layer 2.00
		case CCCR_IO_ENABLE: return io_enable;
		case CCCR_IO_READY: {
			// Function 1 is ready at once, function 2 once the firmware runs
			uint8_t ready = io_enable & 2;
			if (firmware_running) ready |= io_enable & 4;
			return ready;
		}
		case CCCR_INT_ENABLE: return int_enable;
		case CCCR_INT_PENDING: return io_interrupt() ? 2 : 0;
		case CCCR_BUS_INTERFACE: return bus_interface;
		case CCCR_CARD_CAPABILITY: return 0x13; // [V] SMB, SDC, S4MI
		case CCCR_CIS_POINTER: return CIS_COMMON & 0xFF;
		case CCCR_CIS_POINTER + 1: return CIS_COMMON >> 8;
		case CCCR_CIS_POINTER + 2: return CIS_COMMON >> 16;
		case CCCR_BLOCK_SIZE: return block_size[0];
		case CCCR_BLOCK_SIZE + 1: return block_size[0] >> 8;
		case CCCR_BUS_SPEED: return bus_speed | 1; // supports high speed
	}

	Logger::warning("Unknown BCM43362 CCCR read: 0x%X", address);
	return 0;
}

void BCM43362Card::write_cccr(uint32_t address, uint8_t value) {
	if (address >= 0x100 && address < 0x300) {
		int function = address >> 8;
		uint32_t offset = address & 0xFF;
		if (offset == FBR_BLOCK_SIZE) {
			block_size[function] = (block_size[function] & 0xFF00) | value;
			return;
		}
		if (offset == FBR_BLOCK_SIZE + 1) {
			block_size[function] = (block_size[function] & 0xFF) | (value << 8);
			return;
		}
	}

	switch (address) {
		case CCCR_IO_ENABLE: io_enable = value & 6; return;
		case CCCR_INT_ENABLE: int_enable = value & 7; return;
		case CCCR_IO_ABORT: return;
		case CCCR_BUS_INTERFACE: bus_interface = value & 0x83; return;
		case CCCR_BLOCK_SIZE: block_size[0] = (block_size[0] & 0xFF00) | value; return;
		case CCCR_BLOCK_SIZE + 1: block_size[0] = (block_size[0] & 0xFF) | (value << 8); return;
		case CCCR_BUS_SPEED: bus_speed = value & 2; return;
	}

	Logger::warning("Unknown BCM43362 CCCR write: 0x%X (0x%02X)", address, value);
}

uint8_t BCM43362Card::read_function1(uint32_t address) {
	switch (address) {
		case SBSDIO_WATERMARK: return watermark;
		case SBSDIO_DEVICE_CTL: return device_control;
		case SBSDIO_FUNC1_SBADDRLOW: return sbaddr >> 8;
		case SBSDIO_FUNC1_SBADDRMID: return sbaddr >> 16;
		case SBSDIO_FUNC1_SBADDRHIGH: return sbaddr >> 24;
		case SBSDIO_FUNC1_FRAMECTRL: return 0;
		case SBSDIO_FUNC1_CHIPCLKCSR: {
			// [V] The clocks are available as soon as they are requested
			uint8_t value = clock_csr;
			if (clock_csr & (CLKCSR_FORCE_ALP | CLKCSR_ALP_AVAIL_REQ | CLKCSR_FORCE_HT | CLKCSR_HT_AVAIL_REQ)) {
				value |= CLKCSR_ALP_AVAIL;
			}
			if (clock_csr & (CLKCSR_FORCE_HT | CLKCSR_HT_AVAIL_REQ)) {
				value |= CLKCSR_HT_AVAIL;
			}
			return value;
		}
		case SBSDIO_FUNC1_SDIOPULLUP: return pullup;
		case SBSDIO_FUNC1_MESBUSYCTRL: return mes_busy_control;
		case SBSDIO_FUNC1_WAKEUPCTRL: return wakeup_control;
		case SBSDIO_FUNC1_SLEEPCSR: return sleep_csr;
	}
	Logger::warning("Unknown BCM43362 function 1 read: 0x%X", address);
	return 0;
}

void BCM43362Card::write_function1(uint32_t address, uint8_t value) {
	switch (address) {
		case SBSDIO_WATERMARK: watermark = value; return;
		case SBSDIO_DEVICE_CTL: device_control = value; return;
		case SBSDIO_FUNC1_SBADDRLOW: sbaddr = (sbaddr & 0xFFFF0000) | ((value & 0x80) << 8); return;
		case SBSDIO_FUNC1_SBADDRMID: sbaddr = (sbaddr & 0xFF00FFFF) | (value << 16); return;
		case SBSDIO_FUNC1_SBADDRHIGH: sbaddr = (sbaddr & 0x00FFFFFF) | (value << 24); return;
		case SBSDIO_FUNC1_FRAMECTRL:
			if ((value & SFC_RF_TERM) && !frames.empty()) {
				// The host stops reading the current frame
				frames.pop_front();
				frame_offset = 0;
			}
			return;
		case SBSDIO_FUNC1_CHIPCLKCSR: clock_csr = value & 0x3F; return;
		case SBSDIO_FUNC1_SDIOPULLUP: pullup = value; return;
		case SBSDIO_FUNC1_MESBUSYCTRL: mes_busy_control = value; return;
		case SBSDIO_FUNC1_WAKEUPCTRL: wakeup_control = value; return;
		case SBSDIO_FUNC1_SLEEPCSR: sleep_csr = value; return;
	}
	Logger::warning("Unknown BCM43362 function 1 write: 0x%X (0x%02X)", address, value);
}

uint32_t BCM43362Card::backplane_address(uint32_t address) {
	return sbaddr | (address & SBSDIO_SB_OFT_ADDR_MASK);
}

// Registers are 32 bit wide; a narrower access reads or writes the part of
// the register at its address [V].
uint32_t BCM43362Card::read_backplane(uint32_t address, int size) {
	if (address < RAM_SIZE) {
		uint32_t value = 0;
		for (int i = 0; i < size && address + i < RAM_SIZE; i++) {
			value |= (uint32_t)ram[address + i] << (i * 8);
		}
		return value;
	}

	uint32_t value = 0;
	uint32_t aligned = address & ~3;
	if (address >= EROM_BASE && address < EROM_BASE + erom.size() * 4) {
		value = erom[(aligned - EROM_BASE) / 4];
	}
	else if (address >= SI_ENUM_BASE && address < SI_ENUM_BASE + CORE_COUNT * SI_CORE_SIZE) {
		int core = (address - SI_ENUM_BASE) / SI_CORE_SIZE;
		value = read_core(core, aligned & (SI_CORE_SIZE - 1));
	}
	else if (address >= SI_WRAPPER_BASE && address < SI_WRAPPER_BASE + CORE_COUNT * SI_CORE_SIZE) {
		int core = (address - SI_WRAPPER_BASE) / SI_CORE_SIZE;
		value = read_wrapper(core, aligned & (SI_CORE_SIZE - 1));
	}
	else {
		Logger::warning("Unknown BCM43362 backplane read: 0x%08X", address);
	}

	value >>= (address & 3) * 8;
	if (size < 4) {
		value &= (1 << (size * 8)) - 1;
	}
	return value;
}

void BCM43362Card::write_backplane(uint32_t address, uint32_t value, int size) {
	if (address < RAM_SIZE) {
		for (int i = 0; i < size && address + i < RAM_SIZE; i++) {
			ram[address + i] = value >> (i * 8);
		}
		return;
	}

	uint32_t aligned = address & ~3;
	if (size < 4) {
		int shift = (address & 3) * 8;
		uint32_t mask = ((1 << (size * 8)) - 1) << shift;
		value = (read_backplane(aligned, 4) & ~mask) | ((value << shift) & mask);
	}

	if (address >= SI_ENUM_BASE && address < SI_ENUM_BASE + CORE_COUNT * SI_CORE_SIZE) {
		int core = (address - SI_ENUM_BASE) / SI_CORE_SIZE;
		write_core(core, aligned & (SI_CORE_SIZE - 1), value);
	}
	else if (address >= SI_WRAPPER_BASE && address < SI_WRAPPER_BASE + CORE_COUNT * SI_CORE_SIZE) {
		int core = (address - SI_WRAPPER_BASE) / SI_CORE_SIZE;
		write_wrapper(core, aligned & (SI_CORE_SIZE - 1), value);
	}
	else {
		Logger::warning("Unknown BCM43362 backplane write: 0x%08X (0x%08X)", address, value);
	}
}

uint32_t BCM43362Card::read_core(int core, uint32_t offset) {
	if (offset == CORE_CLK_CTL_ST) {
		// [V] ALP and HT clocks are always available
		return CCS_ALP_AVAIL | CCS_HT_AVAIL;
	}

	switch (core) {
		case CORE_CHIPCOMMON: return read_chipcommon(offset);
		case CORE_SDIOD: return read_sdiod(offset);
		case CORE_SOCRAM: return read_socram(offset);
	}
	Logger::warning("Unknown BCM43362 core %i read: 0x%X", core, offset);
	return 0;
}

void BCM43362Card::write_core(int core, uint32_t offset, uint32_t value) {
	switch (core) {
		case CORE_CHIPCOMMON: write_chipcommon(offset, value); return;
		case CORE_SDIOD: write_sdiod(offset, value); return;
		case CORE_SOCRAM: write_socram(offset, value); return;
	}
	Logger::warning("Unknown BCM43362 core %i write: 0x%X (0x%08X)", core, offset, value);
}

uint32_t BCM43362Card::read_wrapper(int core, uint32_t offset) {
	switch (offset) {
		case AI_IOCTRL: return wrappers[core].ioctrl;
		case AI_IOSTATUS: return 0;
		case AI_RESETCTRL: return wrappers[core].resetctrl;
		case AI_RESETSTATUS: return 0;
	}
	Logger::warning("Unknown BCM43362 wrapper %i read: 0x%X", core, offset);
	return 0;
}

void BCM43362Card::write_wrapper(int core, uint32_t offset, uint32_t value) {
	bool was_up = core_is_up(core);
	if (offset == AI_IOCTRL) {
		wrappers[core].ioctrl = value;
	}
	else if (offset == AI_RESETCTRL) {
		wrappers[core].resetctrl = value & AIRC_RESET;
	}
	else {
		Logger::warning("Unknown BCM43362 wrapper %i write: 0x%X (0x%08X)", core, offset, value);
	}
	
	// The ARM core starts when its clock runs and the reset is released
	if (core == CORE_ARM_CM3) {
		if (!was_up && core_is_up(core)) start_firmware();
		else if (was_up && !core_is_up(core)) firmware_running = false;
	}
}

bool BCM43362Card::core_is_up(int core) {
	return (wrappers[core].ioctrl & (SICF_FGC | SICF_CLOCK_EN)) == SICF_CLOCK_EN &&
		!(wrappers[core].resetctrl & AIRC_RESET);
}

uint32_t BCM43362Card::read_chipcommon(uint32_t offset) {
	switch (offset) {
		// [RE: si_t of a retail console] chip 0xA962 rev 1 package 9, AI
		// interconnect; [V] 6 cores
		case CC_CHIPID: return 0x1691A962;
		case CC_CAPABILITIES: return 0x10780009;
		case CC_CORECONTROL: return 0;
		case CC_CHIPSTATUS: return 0x904;
		case CC_GPIOPULLUP: return gpio_pullup;
		case CC_GPIOPULLDOWN: return gpio_pulldown;
		case CC_CAPABILITIES_EXT: return 1;
		case CC_EROMPTR: return EROM_BASE;
		case CC_PMUCONTROL: return pmu_control;
		case CC_PMUCAPABILITIES: return 0x194C3A0D;
		case CC_PMUSTATUS: return 0;
		case CC_RES_STATE: return max_res_mask;
		case CC_RES_PENDING: return 0;
		case CC_MIN_RES_MASK: return min_res_mask;
		case CC_MAX_RES_MASK: return max_res_mask;
		case CC_PMUWATCHDOG: return 0;
		case CC_CHIPCONTROL_ADDR: return chip_control_addr;
		case CC_REGCONTROL_ADDR: return regulator_control_addr;
		case CC_PLLCONTROL_ADDR: return pll_control_addr;
		case CC_CHIPCONTROL_DATA: return chip_control[chip_control_addr & 7];
		case CC_REGCONTROL_DATA: return regulator_control[regulator_control_addr & 15];
		case CC_PLLCONTROL_DATA: return pll_control[pll_control_addr & 15];
	}
	Logger::warning("Unknown BCM43362 chipcommon read: 0x%X", offset);
	return 0;
}

void BCM43362Card::write_chipcommon(uint32_t offset, uint32_t value) {
	switch (offset) {
		case CC_PMUCONTROL: pmu_control = value; return;
		case CC_GPIOPULLUP: gpio_pullup = value; return;
		case CC_GPIOPULLDOWN: gpio_pulldown = value; return;
		case CC_PMUWATCHDOG:
			// The watchdog resets the chip after the given number of ILP clock
			// ticks [V: at once]
			if (value) {
				Logger::info("BCM43362: watchdog reset");
				reset_backplane();
			}
			return;
		case CC_MIN_RES_MASK: min_res_mask = value; return;
		case CC_MAX_RES_MASK: max_res_mask = value; return;
		case CC_CHIPCONTROL_ADDR: chip_control_addr = value; return;
		case CC_REGCONTROL_ADDR: regulator_control_addr = value; return;
		case CC_PLLCONTROL_ADDR: pll_control_addr = value; return;
		case CC_CHIPCONTROL_DATA: chip_control[chip_control_addr & 7] = value; return;
		case CC_REGCONTROL_DATA: regulator_control[regulator_control_addr & 15] = value; return;
		case CC_PLLCONTROL_DATA: pll_control[pll_control_addr & 15] = value; return;
	}
	Logger::warning("Unknown BCM43362 chipcommon write: 0x%X (0x%08X)", offset, value);
}

uint32_t BCM43362Card::read_sdiod(uint32_t offset) {
	switch (offset) {
		case SDIOD_CORECONTROL: return sdiod_core_control;
		case SDIOD_CORESTATUS: return 0;
		case SDIOD_INTSTATUS: return sdiod_int_status;
		case SDIOD_HOSTINTMASK: return sdiod_host_int_mask;
		case SDIOD_INTMASK: return sdiod_int_mask;
		case SDIOD_SBINTMASK: return sdiod_sb_int_mask;
		case SDIOD_TOSBMAILBOXDATA: return sdiod_to_sb_mailbox_data;
		case SDIOD_TOHOSTMAILBOXDATA: return sdiod_to_host_mailbox_data;
	}
	Logger::warning("Unknown BCM43362 sdiod read: 0x%X", offset);
	return 0;
}

void BCM43362Card::write_sdiod(uint32_t offset, uint32_t value) {
	switch (offset) {
		case SDIOD_CORECONTROL: sdiod_core_control = value; return;
		case SDIOD_INTSTATUS: sdiod_int_status &= ~value; return;
		case SDIOD_HOSTINTMASK: sdiod_host_int_mask = value; return;
		case SDIOD_INTMASK: sdiod_int_mask = value; return;
		case SDIOD_SBINTMASK: sdiod_sb_int_mask = value; return;
		case SDIOD_TOSBMAILBOX:
			Logger::warning("BCM43362: to firmware mailbox 0x%X (data 0x%X)", value, sdiod_to_sb_mailbox_data);
			return;
		case SDIOD_TOSBMAILBOXDATA: sdiod_to_sb_mailbox_data = value; return;
	}
	Logger::warning("Unknown BCM43362 sdiod write: 0x%X (0x%08X)", offset, value);
}

uint32_t BCM43362Card::read_socram(uint32_t offset) {
	switch (offset) {
		case SOCRAM_COREINFO: return SOCRAM_BANKS << 4;
		case SOCRAM_BANKIDX: return socram_bank_index;
		case SOCRAM_BANKINFO:
			if ((socram_bank_index & 0xF) < SOCRAM_BANKS) {
				return SOCRAM_BANK_SIZE / 8192 - 1;
			}
			return 0;
	}
	Logger::warning("Unknown BCM43362 socram read: 0x%X", offset);
	return 0;
}

void BCM43362Card::write_socram(uint32_t offset, uint32_t value) {
	if (offset == SOCRAM_BANKIDX) {
		socram_bank_index = value;
		return;
	}
	Logger::warning("Unknown BCM43362 socram write: 0x%X (0x%08X)", offset, value);
}



// Firmware
//
// The host talks to the firmware with frames on function 2 [R: Broadcom
// bcmsdpcm.h, dhd_cdc.c]. A frame starts with the frame tag (length and its
// complement, 16 bit each) and the software header:
//   byte 0 sequence number, byte 1 channel (low 4 bits), byte 2 length of
//   the next frame, byte 3 data offset, byte 4 flow control, byte 5 window
//   (highest sequence number the receiver accepts), byte 6 version.
// Channel 0 carries the ioctls: a CDC header (command, length, flags with
// request id and set bit, status; 32 bit each) and the data.

static const int SDPCM_HEADER_SIZE = 12;
static const int SDPCM_CONTROL_CHANNEL = 0;
static const int SDPCM_EVENT_CHANNEL = 1;
static const int SDPCM_DATA_CHANNEL = 2;

// [V] number of frames the firmware can take at once
static const int SDPCM_WINDOW = 8;

static const int CDC_HEADER_SIZE = 16;
static const uint32_t CDCF_IOC_ERROR = 0x01;
static const uint32_t CDCF_IOC_SET = 0x02;

// SDIO core interrupt to the host: a frame is waiting
static const uint32_t I_HMB_FRAME_IND = 0x40;

// Ioctl commands [R: Broadcom wlioctl.h, Linux brcmfmac fwil.h]
static const uint32_t WLC_GET_MAGIC = 0;
static const uint32_t WLC_GET_VERSION = 1;
static const uint32_t WLC_UP = 2;
static const uint32_t WLC_DOWN = 3;
static const uint32_t WLC_GET_CHANNEL = 29;
static const uint32_t WLC_GET_COUNTRY = 83;
static const uint32_t WLC_GET_REVINFO = 98;
static const uint32_t WLC_GET_UP = 162;
static const uint32_t WLC_GET_VALID_CHANNELS = 217;
static const uint32_t WLC_GET_VAR = 262;
static const uint32_t WLC_SET_VAR = 263;

static const uint32_t WLC_IOCTL_MAGIC = 0x14E46C77;
static const uint32_t WLC_IOCTL_VERSION = 1; // [V]

// Ioctls that set and get one 32 bit value: set command, get command and
// the value after the start of the firmware [V: defaults]
struct Setting {
	uint32_t set;
	uint32_t get;
	uint32_t value;
};

static const Setting SETTINGS[] = {
	{20, 19, 1}, // WLC_SET_INFRA: infrastructure mode
	{22, 21, 0}, // WLC_SET_AUTH: open system
	{30, 29, 1}, // WLC_SET_CHANNEL (WLC_GET_CHANNEL returns channel_info_t)
	{32, 31, 7}, // WLC_SET_SRL: short retry limit
	{34, 33, 4}, // WLC_SET_LRL: long retry limit
	{36, 35, 0}, // WLC_SET_PLCPHDR
	{64, 63, 3}, // WLC_SET_ANTDIV
	{76, 75, 100}, // WLC_SET_BCNPRD: beacon period
	{78, 77, 1}, // WLC_SET_DTIMPRD
	{62, 61, 3}, // WLC_SET_TXANT: automatic
	{86, 85, 0}, // WLC_SET_PM: power save off
	{106, 105, 0}, // WLC_SET_MACMODE: no MAC address filter
	{118, 117, 0}, // WLC_SET_AP: station, not access point
	{134, 133, 0}, // WLC_SET_WSEC: no encryption
	{158, 157, 60}, // WLC_SET_SCB_TIMEOUT: seconds
	{165, 164, 0}, // WLC_SET_WPA_AUTH: WPA disabled
	{179, 178, 0}, // WLC_SET_PROTECTION_CONTROL
	{212, 211, 0}, // WLC_SET_INTERFERENCE_MODE
	{236, 235, 0} // WLC_SET_KEY_PRIMARY
};

// Ioctls that only pass data to the firmware: keys, MAC address list and
// PMK [R: wlioctl.h]
static const uint32_t ACCEPTED_SETS[] = {
	45, // WLC_SET_KEY
	70, // WLC_SET_MACLIST
	268 // WLC_SET_WSEC_PMK
};

// Ioctls that return a list (count and entries), empty after the start of
// the firmware: MAC address filter, associated stations
static const uint32_t EMPTY_LISTS[] = {
	69, // WLC_GET_MACLIST
	159 // WLC_GET_ASSOCLIST
};

static const uint32_t WLC_GET_RSSI = 127;

// Variables (iovars) the host uses, with their size and the value after the
// start of the firmware [V: defaults]
struct Variable {
	const char *name;
	uint32_t size;
	uint32_t value;
};

static const Variable VARIABLES[] = {
	{"mpc", 4, 1},
	{"closednet", 4, 0},
	{"nobcnssid", 4, 0},
	{"nobcprbresp", 4, 0},
	{"bcn_thresh", 4, 0},
	{"ap_isolate", 4, 0},
	{"sup_wpa2_eapver", 4, 0},
	{"allmulti", 4, 0},
	{"ssidmask", 32, 0},
	{"keep_alive", 106, 0},
	{"event_msgs", 16, 0},
	{"nitro", 4, 0}, // Nintendo DS local wireless mode
	{"ssid", 36, 0}, // wlc_ssid_t: length and 32 bytes
	{"nmode", 4, 1}, // 802.11n enabled
	{"rtsthresh", 4, 2347}, // RTS threshold off
	{"fragthresh", 4, 2346}, // no fragmentation
	{"bcn_li_dtim", 4, 0},
	{"wme", 4, 1}, // WMM (QoS) enabled
	{"wme_dp", 4, 0},
	{"sup_wpa", 4, 0},
	{"maxassoc", 4, 8},
	{"qtxpower", 4, 0},
	{"scb_activity_time", 4, 5},
	{"bg_mrate", 4, 0},
	{"assoc_id", 4, 0},
	{"activezone", 4, 0},
	{"vblanktsf", 4, 0},
	{"txrate", 4, 0},
	{"rxrate", 4, 0},
	{"lifetime", 8, 0}, // access category and lifetime
	{"counters", 0x2000, 0},
	{"nitro_counters", 0x6C, 0},
	{"pkt_filter_enable", 8, 0}, // filter id and enable
	{"pkt_filter_mode", 4, 0},
	{"pkt_filter_add", 0, 0}, // only set
	{"vndr_ie", 0, 0} // only set
};

static const int BCME_NOTFOUND = -30;
static const int BCME_UNSUPPORTED = -23;

static uint32_t read32(const uint8_t *data) {
	return data[0] | (data[1] << 8) | (data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void write32(uint8_t *data, uint32_t value) {
	data[0] = value;
	data[1] = value >> 8;
	data[2] = value >> 16;
	data[3] = value >> 24;
}

static bool parse_mac_address(const std::string &text, uint8_t *mac) {
	unsigned int values[6];
	if (sscanf(text.c_str(), "%x:%x:%x:%x:%x:%x", &values[0], &values[1], &values[2],
		&values[3], &values[4], &values[5]) != 6) {
		return false;
	}
	for (int i = 0; i < 6; i++) {
		mac[i] = values[i];
	}
	return true;
}

void BCM43362Card::start_firmware() {
	firmware_running = true;
	
	// The driver puts the nvram (variables "name=value", each terminated by
	// a zero byte) at the end of the RAM and its length in words and the
	// complement in the last word [RE: IOS-NET dhdsdio_download_state
	// 12353d1c].
	uint32_t token = read32(&ram[RAM_SIZE - 4]);
	uint32_t words = token & 0xFFFF;
	if ((token >> 16) != (~words & 0xFFFF) || words * 4 + 4 > RAM_SIZE) {
		Logger::warning("BCM43362: firmware started without nvram (token 0x%08X)", token);
		return;
	}
	
	uint32_t start = RAM_SIZE - 4 - words * 4;
	uint32_t end = RAM_SIZE - 4;
	nvram.clear();
	while (start < end && ram[start]) {
		std::string entry((const char *)&ram[start]);
		start += entry.size() + 1;
		size_t separator = entry.find('=');
		if (separator != std::string::npos) {
			nvram[entry.substr(0, separator)] = entry.substr(separator + 1);
			Logger::trace("BCM43362 nvram: %s", entry);
		}
	}
	
	// The nvram of the console has no MAC address, the real module has it in
	// its OTP. [V] A locally administered address stands in for it.
	static const uint8_t DEFAULT_MAC_ADDRESS[] = {0x02, 0x00, 0x00, 0x43, 0x36, 0x20};
	if (!nvram.count("macaddr") || !parse_mac_address(nvram["macaddr"], mac_address)) {
		memcpy(mac_address, DEFAULT_MAC_ADDRESS, sizeof(mac_address));
	}
	Logger::info("BCM43362: firmware started, %i nvram variables", (int)nvram.size());

	wl_up = false;
	settings.clear();
	for (const Setting &setting : SETTINGS) {
		settings[setting.set] = setting.value;
	}
	variables.clear();
	for (const Variable &variable : VARIABLES) {
		Bytes value(variable.size);
		if (variable.size >= 4) write32(value.data(), variable.value);
		variables[variable.name] = value;
	}
}

void BCM43362Card::receive_frame(const uint8_t *data, uint32_t size) {
	if (!firmware_running) {
		Logger::warning("BCM43362: frame from the host while the firmware does not run");
		return;
	}
	if (size < SDPCM_HEADER_SIZE) {
		Logger::warning("BCM43362: frame too short (%i bytes)", size);
		return;
	}

	uint32_t length = data[0] | (data[1] << 8);
	uint32_t check = data[2] | (data[3] << 8);
	if ((length ^ check) != 0xFFFF || length < SDPCM_HEADER_SIZE || length > size) {
		Logger::warning("BCM43362: bad frame tag (length 0x%X, check 0x%X, size %i)", length, check, size);
		return;
	}

	rx_sequence = data[4];
	int channel = data[5] & 0xF;
	uint32_t offset = data[7];
	if (offset < SDPCM_HEADER_SIZE || offset > length) {
		Logger::warning("BCM43362: bad data offset %i", offset);
		return;
	}

	if (channel == SDPCM_CONTROL_CHANNEL) {
		process_ioctl(data + offset, length - offset);
	}
	else {
		Logger::warning("BCM43362: frame on channel %i (%i bytes)", channel, length - offset);
	}
}

void BCM43362Card::process_ioctl(const uint8_t *data, uint32_t size) {
	if (size < CDC_HEADER_SIZE) {
		Logger::warning("BCM43362: ioctl too short (%i bytes)", size);
		return;
	}

	uint32_t command = read32(data);
	uint32_t length = read32(data + 4) & 0xFFFF;
	uint32_t flags = read32(data + 8);
	bool set = flags & CDCF_IOC_SET;

	Bytes input(data + CDC_HEADER_SIZE, data + size);
	if (input.size() > length) input.resize(length);
	
	Bytes output(length);
	int status = ioctl(command, set, input, &output);
	output.resize(length);

	Bytes response(CDC_HEADER_SIZE + output.size());
	write32(&response[0], command);
	write32(&response[4], length);
	write32(&response[8], (flags & ~CDCF_IOC_ERROR) | (status ? CDCF_IOC_ERROR : 0));
	write32(&response[12], status);
	memcpy(&response[CDC_HEADER_SIZE], output.data(), output.size());
	send_frame(SDPCM_CONTROL_CHANNEL, response);
}

// Returns the status of the ioctl (0 or a BCME error code). The output
// buffer has the size the host asked for.
int BCM43362Card::ioctl(uint32_t command, bool set, const Bytes &input, Bytes *output) {
	if (command == WLC_GET_VAR || command == WLC_SET_VAR) {
		// The data starts with the name of the variable
		size_t end = 0;
		while (end < input.size() && input[end]) end++;
		std::string name((const char *)input.data(), end);
		Logger::debug("BCM43362: %s variable %s", set ? "set" : "get", name);
		Bytes params;
		if (end < input.size()) {
			params.assign(input.begin() + end + 1, input.end());
		}
		
		// "bsscfg:<name>": the parameters start with the index of the BSS
		// configuration [V: only configuration 0 exists]
		if (name.compare(0, 7, "bsscfg:") == 0 && params.size() >= 4) {
			uint32_t index = read32(params.data());
			if (index != 0) {
				Logger::warning("BCM43362: %s for BSS configuration %i", name.c_str(), index);
			}
			name = name.substr(7);
			params.erase(params.begin(), params.begin() + 4);
		}
		
		if (command == WLC_SET_VAR) {
			*output = input;
			return set_variable(name, params);
		}
		return get_variable(name, params, output);
	}

	Logger::debug("BCM43362: ioctl %i (%s, %i bytes)", command, set ? "set" : "get", (int)input.size());
	switch (command) {
		case WLC_GET_MAGIC:
			if (output->size() < 4) break;
			write32(output->data(), WLC_IOCTL_MAGIC);
			return 0;
		case WLC_GET_VERSION:
			if (output->size() < 4) break;
			write32(output->data(), WLC_IOCTL_VERSION);
			return 0;
		case WLC_UP:
			wl_up = true;
			return 0;
		case WLC_DOWN:
			wl_up = false;
			return 0;
		case WLC_GET_UP:
			if (output->size() < 4) break;
			write32(output->data(), wl_up);
			return 0;
		case WLC_GET_COUNTRY:
			// Country code from the nvram ("XS" on the console)
			if (output->size() < 4) break;
			memset(output->data(), 0, 4);
			memcpy(output->data(), nvram["ccode"].c_str(), std::min<size_t>(3, nvram["ccode"].size()));
			return 0;
		case WLC_GET_CHANNEL:
			// channel_info_t: hardware, target and scan channel [V: no scan]
			if (output->size() < 12) break;
			write32(output->data(), settings[30]);
			write32(output->data() + 4, settings[30]);
			write32(output->data() + 8, 0);
			return 0;
		case WLC_GET_VALID_CHANNELS:
			// wl_uint32_list_t: count and channels [V: 2.4 GHz channels 1 to 13]
			if (output->size() < 4 * 14) break;
			write32(output->data(), 13);
			for (int i = 1; i <= 13; i++) {
				write32(output->data() + i * 4, i);
			}
			return 0;
		case WLC_GET_REVINFO: {
			Bytes info = revision_info();
			memcpy(output->data(), info.data(), std::min(info.size(), output->size()));
			return 0;
		}
		case WLC_GET_RSSI:
			// Not associated: no signal [V]
			if (output->size() < 4) break;
			write32(output->data(), 0);
			return 0;
	}

	for (uint32_t accepted : ACCEPTED_SETS) {
		if (command == accepted) {
			*output = input;
			return 0;
		}
	}
	for (uint32_t list : EMPTY_LISTS) {
		if (command == list && output->size() >= 4) {
			memset(output->data(), 0, output->size());
			return 0;
		}
	}

	for (const Setting &setting : SETTINGS) {
		if (command == setting.set && input.size() >= 4) {
			settings[setting.set] = read32(input.data());
			*output = input;
			return 0;
		}
		if (command == setting.get && output->size() >= 4) {
			write32(output->data(), settings[setting.set]);
			return 0;
		}
	}

	Logger::warning("BCM43362: unsupported ioctl %i (%s, %i bytes)", command, set ? "set" : "get", (int)input.size());
	return BCME_UNSUPPORTED;
}

int BCM43362Card::get_variable(const std::string &name, const Bytes &params, Bytes *output) {
	if (name == "cur_etheraddr") {
		memcpy(output->data(), mac_address, std::min<size_t>(6, output->size()));
		return 0;
	}
	if (name == "nvram_get") {
		// The parameter is the name of an nvram variable, the result its
		// value as a string [RE: IOS-NET FUN_1235b948 reads ccode and
		// regrev for the country]
		std::string key((const char *)params.data(), strnlen((const char *)params.data(), params.size()));
		if (!nvram.count(key)) return BCME_NOTFOUND;
		memset(output->data(), 0, output->size());
		memcpy(output->data(), nvram[key].c_str(), std::min(nvram[key].size(), output->size() - 1));
		return 0;
	}
	if (variables.count(name)) {
		const Bytes &value = variables[name];
		memcpy(output->data(), value.data(), std::min(value.size(), output->size()));
		return 0;
	}
	Logger::warning("BCM43362: unsupported variable get \"%s\" (%i bytes)", name.c_str(), (int)output->size());
	return BCME_UNSUPPORTED;
}

int BCM43362Card::set_variable(const std::string &name, const Bytes &value) {
	if (variables.count(name)) {
		Bytes &stored = variables[name];
		size_t size = std::min(value.size(), stored.size());
		std::copy(value.begin(), value.begin() + size, stored.begin());
		return 0;
	}
	Logger::warning("BCM43362: unsupported variable set \"%s\" (%i bytes)", name.c_str(), (int)value.size());
	return BCME_UNSUPPORTED;
}

uint32_t BCM43362Card::nvram_value(const std::string &name) {
	if (!nvram.count(name)) return 0;
	return strtoul(nvram[name].c_str(), nullptr, 0);
}

// wlc_rev_info_t [R: Linux brcmfmac struct brcmf_rev_info_le]
BCM43362Card::Bytes BCM43362Card::revision_info() {
	uint32_t values[] = {
		0x14E4, // vendor id
		nvram_value("devid"),
		0, // radio revision [V]
		1, // chip revision
		25, // core revision of the 802.11 core
		nvram_value("boardtype"),
		nvram_value("boardvendor"),
		nvram_value("boardrev"),
		0x055B9940, // driver version 5.91.153.64
		0, // microcode revision [V]
		3, // bus: SDIO
		0xA962, // chip
		4, // PHY type: N [V]
		0, // PHY revision [V]
		0, // analog revision [V]
		9, // chip package
		nvram_value("sromrev")
	};
	Bytes info(sizeof(values));
	for (size_t i = 0; i < sizeof(values) / 4; i++) {
		write32(&info[i * 4], values[i]);
	}
	return info;
}

void BCM43362Card::send_frame(int channel, const Bytes &payload) {
	uint32_t length = SDPCM_HEADER_SIZE + payload.size();
	Bytes frame(length);
	frame[0] = length;
	frame[1] = length >> 8;
	frame[2] = ~length;
	frame[3] = ~length >> 8;
	frame[4] = tx_sequence++;
	frame[5] = channel;
	frame[6] = 0; // no length of the next frame
	frame[7] = SDPCM_HEADER_SIZE;
	frame[8] = 0;
	frame[9] = rx_sequence + SDPCM_WINDOW;
	memcpy(&frame[SDPCM_HEADER_SIZE], payload.data(), payload.size());
	frames.push_back(frame);
	
	sdiod_int_status |= I_HMB_FRAME_IND;
}

// The host reads the frames one after another. Reading past the end of a
// frame returns zeros and finishes the frame; without a frame the host reads
// a zero frame tag.
void BCM43362Card::read_frames(uint8_t *data, uint32_t size) {
	memset(data, 0, size);
	if (frames.empty()) return;
	
	const Bytes &frame = frames.front();
	if (frame_offset < frame.size()) {
		uint32_t count = std::min<uint32_t>(size, frame.size() - frame_offset);
		memcpy(data, &frame[frame_offset], count);
	}
	frame_offset += size;
	if (frame_offset >= frame.size()) {
		frames.pop_front();
		frame_offset = 0;
	}
}
