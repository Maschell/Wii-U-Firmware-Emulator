#pragma once

#include <cstdint>
#include <mutex>


// Serial interface at 0x0D006400, the GameCube controller bus of the Wii
// [R: wiibrew Hardware/Serial_Interface, YAGCD chapter 5.8]. The Cafe SDK
// PAD library (PADInit, PADRead, SI*) drives it through
// __OSRead/WriteRegister32Ex(6, ...) [RE: my_first_songs.rpx 020cd0d4 ff.];
// sead::CafeDebugPadDevice reads it every frame [RE: erreula.rpl debug
// 021593a8 PADRead]. The Wii U has no GameCube controller ports: on a retail
// console in the Wii U Menu every poll ends with a no response error
// [B: register dump 2026-12-05, see si.cpp].
//
// Only the PPC accesses the registers. The interrupts (TCINT, RDSTINT) are
// not emulated.
class SIController {
public:
	enum Register {
		SI_C0OUTBUF = 0xD006400, // + 12 * channel
		SI_C0INBUFH = 0xD006404,
		SI_C0INBUFL = 0xD006408,
		SI_POLL = 0xD006430,
		SI_COMCSR = 0xD006434,
		SI_SR = 0xD006438,
		SI_EXILK = 0xD00643C,
		SI_IOBUF = 0xD006480, // 0x80 bytes
		SI_END = 0xD006500
	};

	void reset();

	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);

private:
	void poll();
	void update_rdstint();

	std::mutex lock;

	uint32_t outbuf[4];
	uint32_t inbufh[4];
	uint32_t poll_reg;
	uint32_t comcsr;
	uint32_t sr;
	uint32_t exilk;
	uint32_t iobuf[0x20];
};
