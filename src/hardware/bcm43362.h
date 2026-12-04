#pragma once

#include "hardware/sdio.h"

#include <deque>
#include <map>
#include <string>
#include <vector>
#include <cstdint>


// The WiFi module of the console: a Broadcom BCM43362 (chip id 0xA962,
// revision 1 = "43362a2") on SDIO controller 1. IOS-NET drives it with the
// Broadcom dhd driver 5.91.153.64 (sdstd host driver, dhdsdio bus driver)
// [RE: IOS-NET dhdsdio_probe 123549b4, FUN_1235285c selects the firmware
// "43362a2-roml/sdio-nin-keepalive" by chip id and revision].
//
// The card has three SDIO functions: function 0 (CCCR, FBR, CIS), function
// 1 (registers of the SDIO core and a window into the backplane of the chip)
// and function 2 (frames to and from the firmware).
//
// The backplane is an AMBA AXI interconnect ("AI"): every core has its
// registers at 0x18000000 + index * 0x1000 and a wrapper (reset and clock
// control) at 0x18100000 + index * 0x1000. The driver finds the cores in
// the enumeration ROM (EROM). Core list, revisions and the identification
// registers below were read from the driver's si_t on a retail console.
//
// The driver downloads the RAM part of the firmware and the nvram into the
// SOCRAM and releases the ARM core from reset. The rest of the firmware is in
// the ROM of the chip, so the firmware can not be executed here; instead the
// card answers like the running firmware (as the emulated DRH does for its
// firmware).
class BCM43362Card : public SDIOCard {
public:
	BCM43362Card();

	void reset();

	Buffer read(uint64_t offset, uint32_t size);

	bool is_present() { return true; }
	bool is_write_protected() { return false; }

	bool is_io_card() { return true; }
	uint32_t io_op_cond();
	uint16_t relative_address();

	bool io_read(int function, uint32_t address, bool increment, uint8_t *data, uint32_t size);
	bool io_write(int function, uint32_t address, bool increment, const uint8_t *data, uint32_t size);

	bool io_interrupt();

private:
	enum Core {
		CORE_CHIPCOMMON,
		CORE_D11,
		CORE_SDIOD,
		CORE_ARM_CM3,
		CORE_SOCRAM,
		CORE_DEFAULT,
		CORE_COUNT
	};

	// Wrapper of a core (AI DMP registers)
	struct Wrapper {
		uint32_t ioctrl;
		uint32_t resetctrl;
	};

	uint8_t read_cccr(uint32_t address);
	void write_cccr(uint32_t address, uint8_t value);
	uint8_t read_function1(uint32_t address);
	void write_function1(uint32_t address, uint8_t value);

	uint32_t backplane_address(uint32_t address);
	uint32_t read_backplane(uint32_t address, int size);
	void write_backplane(uint32_t address, uint32_t value, int size);
	uint32_t read_core(int core, uint32_t offset);
	void write_core(int core, uint32_t offset, uint32_t value);
	uint32_t read_wrapper(int core, uint32_t offset);
	void write_wrapper(int core, uint32_t offset, uint32_t value);
	uint32_t read_chipcommon(uint32_t offset);
	void write_chipcommon(uint32_t offset, uint32_t value);
	uint32_t read_sdiod(uint32_t offset);
	void write_sdiod(uint32_t offset, uint32_t value);
	uint32_t read_socram(uint32_t offset);
	void write_socram(uint32_t offset, uint32_t value);

	void reset_backplane();
	bool core_is_up(int core);

	typedef std::vector<uint8_t> Bytes;

	// Firmware side
	void start_firmware();
	void receive_frame(const uint8_t *data, uint32_t size);
	void process_ioctl(const uint8_t *data, uint32_t size);
	int ioctl(uint32_t command, bool set, const Bytes &input, Bytes *output);
	int get_variable(const std::string &name, const Bytes &params, Bytes *output);
	int set_variable(const std::string &name, const Bytes &value);
	uint32_t nvram_value(const std::string &name);
	Bytes revision_info();
	void send_frame(int channel, const Bytes &payload);
	void read_frames(uint8_t *data, uint32_t size);

	std::vector<uint32_t> erom;
	std::vector<uint8_t> ram;

	// Function 0
	uint8_t io_enable;
	uint8_t int_enable;
	uint8_t bus_interface;
	uint8_t bus_speed;
	uint16_t block_size[3];

	// Function 1
	uint32_t sbaddr;
	uint8_t clock_csr;
	uint8_t pullup;
	uint8_t watermark;
	uint8_t device_control;
	uint8_t mes_busy_control;
	uint8_t wakeup_control;
	uint8_t sleep_csr;

	Wrapper wrappers[CORE_COUNT];

	// ChipCommon and PMU
	uint32_t pmu_control;
	uint32_t min_res_mask;
	uint32_t max_res_mask;
	uint32_t gpio_pullup;
	uint32_t gpio_pulldown;
	uint32_t chip_control_addr;
	uint32_t pll_control_addr;
	uint32_t regulator_control_addr;
	uint32_t chip_control[8];
	uint32_t pll_control[16];
	uint32_t regulator_control[16];

	// SDIO device core
	uint32_t sdiod_core_control;
	uint32_t sdiod_int_status;
	uint32_t sdiod_host_int_mask;
	uint32_t sdiod_int_mask;
	uint32_t sdiod_sb_int_mask;
	uint32_t sdiod_to_sb_mailbox_data;
	uint32_t sdiod_to_host_mailbox_data;

	// SOCRAM
	uint32_t socram_bank_index;

	bool firmware_running;

	// nvram variables from the download
	std::map<std::string, std::string> nvram;
	uint8_t mac_address[6];

	// Configuration of the firmware: up/down, values of the simple ioctls
	// (by their set command) and the variables (iovars)
	bool wl_up;
	std::map<uint32_t, uint32_t> settings;
	std::map<std::string, Bytes> variables;

	// Frames to the host and the read position in the first one
	std::deque<Bytes> frames;
	uint32_t frame_offset;
	uint8_t tx_sequence;
	uint8_t rx_sequence;
};
