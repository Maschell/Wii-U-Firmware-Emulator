
#pragma once

#include <cstdint>


class RTCController {
public:
	enum Control0Bits {
		CONTROL0_CANARY = 1 << 8,
		CONTROL0_LOW_BATT = 1 << 9,
		CONTROL0_UNSTBL_PWR = 1 << 11,
		CONTROL0_PONFLG_SYS = 1 << 17
	};

	// The RTC is battery backed and keeps its registers while the console
	// is off. powerLoss = true: the RTC lost its supply before this power
	// on (battery removed or empty), so its registers come up in their
	// reset state and CONTROL0 reports the unstable power. boot0 then
	// loads boot1 from the SD card (stage 0x1D).
	RTCController(bool powerLoss);

	void reset();

	uint32_t read();
	void write(uint32_t value);

private:
	uint32_t read_value(uint32_t offset);
	void process_write(uint32_t offset, uint32_t value);

	bool powerLoss;

	int words;
	uint32_t offset;
	uint32_t data;

	uint32_t counter;
	uint32_t offtimer;
	uint32_t compatset;
	uint32_t control0;
	uint32_t control1;

	uint32_t sram[16];
	int sramidx;
};


class EXIController {
public:
	enum Register {
		EXI_CSR = 0,
		EXI_CR = 0xC,
		EXI_DATA = 0x10
	};

	EXIController(bool rtcPowerLoss);

	void reset();

	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);

	bool check_interrupts();

private:
	bool interrupt;

	RTCController rtc;

	uint32_t csr;
	uint32_t data;
};
