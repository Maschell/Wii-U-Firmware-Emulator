
#pragma once

#include "cpu/processor.h"
#include "common/bits.h"
#include "logger.h"
#include <atomic>
#include <cstdint>


// One direction of the mail interface between the PPC and the DSP. The
// sender writes the high half, then the low half. Writing the low half makes
// the mail pending, reading the low half takes it. Bit 15 of the high half
// reads as the pending flag, so bit 31 of a mail is not transferred [RE:
// sndcore2 stop_os_audio_transition moves bit 0 of an address it receives
// to bit 31]. The PPC accesses the mailboxes from its own threads, the DSP
// from the ARM thread.
class DSPMailbox {
public:
	void reset();

	uint16_t read_h();
	uint16_t read_l();
	void write_h(uint16_t value);
	void write_l(uint16_t value);

private:
	// Bit 31: pending, bits 16-30: high half, bits 0-15: low half. The DSP
	// polls the mailbox in its idle loop, so there is no lock.
	static const uint32_t PENDING = 0x80000000;

	std::atomic<uint32_t> mail;
};


class DSPStack {
public:
	DSPStack(int capacity);
	
	void clear();
	void push(uint16_t value);
	uint16_t peek();
	uint16_t pop();
	
	uint16_t get(int index);
	bool empty();
	int size();

private:
	static const int MAX_CAPACITY = 8;
	
	int capacity;
	int count;
	uint16_t stack[MAX_CAPACITY];
};


class DSPInterpreter : public Processor {
public:
	union Acc40 {
		struct {
			uint16_t l;
			uint16_t m;
			uint8_t h;
		};
		uint64_t value;
	};
	
	union Acc32 {
		struct {
			uint16_t l;
			uint16_t h;
		};
		uint32_t value;
	};
	
	enum Status {
		C = 1 << 0,
		O = 1 << 1,
		Z = 1 << 2,
		S = 1 << 3,
		AS = 1 << 4,
		TB = 1 << 5,
		LZ = 1 << 6,
		OS = 1 << 7,
		AM = 1 << 13,
		SXM = 1 << 14,
		SU = 1 << 15
	};
	
	// The Wii U model has many new registers.
	enum Memory {
		DMA_ADDR_MAIN_H = 0xFFBA,
		
		AI_DRC_CONTROL = 0xFFBD,
		AI_DRC_START_H = 0xFFBE,
		AI_DRC_START_L = 0xFFBF,
		AI_TV_CONTROL = 0xFFC8,
		
		DSCR = 0xFFC9,
		
		AI_DRC_START_HIGH = 0xFFCA,
		
		DSBL = 0xFFCB,
		DSPA = 0xFFCD,
		DSMAH = 0xFFCE,
		DSMAL = 0xFFCF,
		
		AI_TV_START_L = 0xFFD0,
		
		FFD2 = 0xFFD2,
		
		AI_TV_START_HIGH = 0xFFEE,
		AI_TV_START_H = 0xFFFA,
		
		DIRQ = 0xFFFB,
		DMBH = 0xFFFC,
		DMBL = 0xFFFD,
		CMBH = 0xFFFE,
		CMBL = 0xFFFF
	};
	
	enum Register {
		AR0 = 0,
		AR1 = 1,
		AR2 = 2,
		AR3 = 3,
		
		IX0 = 4,
		IX1 = 5,
		IX2 = 6,
		IX3 = 7,
		
		WR0 = 8,
		WR1 = 9,
		WR2 = 10,
		WR3 = 11,
		
		ST0 = 12,
		ST1 = 13,
		ST2 = 14,
		ST3 = 15,
		
		AC0H = 16,
		AC1H = 17,
		
		CONFIG = 18,
		
		SR = 19,
		
		PRODL = 20,
		PRODM1 = 21,
		PRODH = 22,
		PRODM2 = 23,
		
		AX0L = 24,
		AX1L = 25,
		AX0H = 26,
		AX1H = 27,
		
		AC0L = 28,
		AC1L = 29,
		AC0M = 30,
		AC1M = 31
	};
	
	DSPInterpreter(Emulator *emulator);
	
	void reset();
	JIT_ABI void step();
	
	// Executes up to the given number of instructions, like step one by one
	void run(int steps);

	uint16_t readreg(int reg);

	bool irq;
	
	// Set by DSPController when the TV audio DMA starts a buffer
	bool ai_interrupt;

	DSPMailbox mailbox_in;
	DSPMailbox mailbox_out;
	
	uint32_t dma_addr_main;
	uint16_t dma_addr_dsp;
	uint16_t dma_control;
	
	uint16_t ffd2;
	
	uint16_t pc;
	
	uint16_t ar[4];
	uint16_t ix[4];
	uint16_t wr[4];
	DSPStack st[4];
	
	Acc40 ac[2];
	Acc32 ax[2];

	// Product register: the value is (s8)h << 32 + (m + m2) << 16 + l
	// [R: Dolphin DSP interpreter]
	struct {
		uint16_t l;
		uint16_t m;
		uint16_t h;
		uint16_t m2;
	} prod;
	
	uint16_t config;
	
	Bits<uint16_t> status;

	uint16_t iram[0x2000];
	uint16_t irom[0x1000];
	
	// The Wii U model increased the amount of DRAM
	// compared to the Wii. DRAM now has 0x3000 words
	// and DROM starts at address 0x3000 instead of
	// 0x1000.
	uint16_t dram[0x3000];
	uint16_t drom[0x800];
	
	#if STATS
	uint64_t instrs_executed;
	uint64_t dma_transfers[4];
	#endif
	
	FileLogger dma_logger;

private:
	typedef void (DSPInterpreter::*Handler)(uint16_t instr);
	
	struct Encoding {
		uint16_t mask;
		uint16_t value;
		Handler handler;
	};
	
	static const Encoding encodings[];
	
	// Per instruction word: the index into encodings, INVALID_INSTR if there is
	// none, and whether the extended opcode reads ext_ac / ext_ax
	static const uint8_t INVALID_INSTR = 0xFF;
	uint8_t decode_table[0x10000];
	bool snapshot_table[0x10000];
	
	void init_decode_table();
	
	// Idle loop detection of run: the registers at the target of a short
	// backward jump. The loop repeats without an effect if it comes back with
	// the same registers and side_effects is still false.
	static const int IDLE_LOOP_WORDS = 16;
	
	struct Registers {
		uint16_t ar[4];
		uint16_t ix[4];
		uint16_t wr[4];
		uint8_t st[4 * sizeof(DSPStack)];
		Acc40 ac[2];
		Acc32 ax[2];
		uint16_t prod[4];
		uint16_t config;
		uint16_t status;
	};
	
	bool side_effects;
	
	void execute();
	
	void save_registers(Registers *regs);
	bool same_registers(const Registers &regs);
	
	// Addresses with a warning about an unknown access (read, write). The
	// audio microcode accesses the unknown accelerator registers for every
	// sample, so each address is logged once.
	bool warned[2][0x10000];
	
	void *dma_ptr(uint16_t addr, uint16_t length, bool code);
	
	void skip();
	
	uint16_t fetch();
	
	uint16_t read(uint16_t addr);
	uint16_t read_code(uint16_t addr);
	void write(uint16_t addr, uint16_t value);
	
	void writereg(int reg, uint16_t value);
	
	bool checkcond(int cond);
	void updateflags(uint64_t value);
	
	uint64_t add_with_flags(uint64_t a, uint64_t b);
	
	void trigger_exception(int type);
	void check_ai_interrupt();
	
	void doext(uint16_t instr);
	uint16_t nextaddr(int reg, int16_t step);
	uint16_t snapreg(int reg);
	uint16_t acm_saturated(const Acc40 &acc);

	int64_t getacc(int r);
	void setacc(int r, int64_t value);
	int64_t getax(int r);
	int64_t getprod();
	void setprod(int64_t value);
	int64_t roundprod();
	int64_t multiply(uint16_t a, uint16_t b, int sign);
	int64_t multiplyx(int s, int t);
	void flags64(int64_t value, bool carry, bool overflow);
	void flags16(int16_t value);
	void addacc(int d, int64_t value);
	void subacc(int d, int64_t value);
	
	void add(uint16_t instr);
	void addax(uint16_t instr);
	void addis(uint16_t instr);
	void addr(uint16_t instr);
	void andcf(uint16_t instr);
	void andf(uint16_t instr);
	void andi(uint16_t instr);
	void andr(uint16_t instr);
	void bloop(uint16_t instr);
	void bloopi(uint16_t instr);
	void call(uint16_t instr);
	void callr(uint16_t instr);
	void clr(uint16_t instr);
	void cmp(uint16_t instr);
	void cmpaxh(uint16_t instr);
	void dar(uint16_t instr);
	void subarn(uint16_t instr);
	void addarn(uint16_t instr);
	void addi(uint16_t instr);
	void xori(uint16_t instr);
	void cmpi(uint16_t instr);
	void cmpis(uint16_t instr);
	void ilrrd(uint16_t instr);
	void ilrrn(uint16_t instr);
	void lrrd(uint16_t instr);
	void srrd(uint16_t instr);
	void asl(uint16_t instr);
	void asr(uint16_t instr);
	void iar(uint16_t instr);
	void ilrr(uint16_t instr);
	void ilrri(uint16_t instr);
	void inc(uint16_t instr);
	void incm(uint16_t instr);
	void jcc(uint16_t instr);
	void jmpr(uint16_t instr);
	void loop(uint16_t instr);
	void loopi(uint16_t instr);
	void lr(uint16_t instr);
	void lri(uint16_t instr);
	void lris(uint16_t instr);
	void lrr(uint16_t instr);
	void lrri(uint16_t instr);
	void lrrn(uint16_t instr);
	void lrs(uint16_t instr);
	void lsl(uint16_t instr);
	void lsr(uint16_t instr);
	void mrr(uint16_t instr);
	void nop(uint16_t instr);
	void orc(uint16_t instr);
	void ori(uint16_t instr);
	void orr(uint16_t instr);
	void ret(uint16_t instr);
	void rti(uint16_t instr);
	void sbclr(uint16_t instr);
	void sbset(uint16_t instr);
	void setam(uint16_t instr);
	void setsu(uint16_t instr);
	void si(uint16_t instr);
	void sr(uint16_t instr);
	void srr(uint16_t instr);
	void srri(uint16_t instr);
	void srrn(uint16_t instr);
	void srs(uint16_t instr);
	void sub(uint16_t instr);
	void subr(uint16_t instr);
	void sxm(uint16_t instr);
	void tst(uint16_t instr);
	void xorc(uint16_t instr);
	void xorr(uint16_t instr);
	void abs(uint16_t instr);
	void addaxl(uint16_t instr);
	void addp(uint16_t instr);
	void addpaxz(uint16_t instr);
	void andc(uint16_t instr);
	void asr16(uint16_t instr);
	void clrl(uint16_t instr);
	void clrp(uint16_t instr);
	void dec(uint16_t instr);
	void decm(uint16_t instr);
	void lsl16(uint16_t instr);
	void lsr16(uint16_t instr);
	void maddc(uint16_t instr);
	void madd(uint16_t instr);
	void maddx(uint16_t instr);
	void mov(uint16_t instr);
	void movax(uint16_t instr);
	void movnp(uint16_t instr);
	void movp(uint16_t instr);
	void movpz(uint16_t instr);
	void movr(uint16_t instr);
	void msubc(uint16_t instr);
	void msub(uint16_t instr);
	void msubx(uint16_t instr);
	void mul(uint16_t instr);
	void mulac(uint16_t instr);
	void mulaxh(uint16_t instr);
	void mulc(uint16_t instr);
	void mulcac(uint16_t instr);
	void mulcmv(uint16_t instr);
	void mulcmvz(uint16_t instr);
	void mulmv(uint16_t instr);
	void mulmvz(uint16_t instr);
	void mulx(uint16_t instr);
	void mulxac(uint16_t instr);
	void mulxmv(uint16_t instr);
	void mulxmvz(uint16_t instr);
	void neg(uint16_t instr);
	void not_(uint16_t instr);
	void nx(uint16_t instr);
	void subax(uint16_t instr);
	void subp(uint16_t instr);
	void tstaxh(uint16_t instr);
	void tstprod(uint16_t instr);

	// Registers at the start of the current instruction, for the
	// extended opcode [R: Dolphin DSP interpreter]
	Acc40 ext_ac[2];
	Acc32 ext_ax[2];
};
