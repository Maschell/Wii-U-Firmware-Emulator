#pragma once

#include <atomic>
#include <cstdint>
#include <vector>


// What the core sees of the device around it. All addresses are byte
// addresses of the core, sizes are 1, 2 or 4.
class XtensaBus {
public:
	virtual ~XtensaBus() {}

	virtual uint32_t xtensaRead(uint32_t addr, int size) = 0;
	virtual void xtensaWrite(uint32_t addr, uint32_t value, int size) = 0;

	// Queues that are connected to the custom instructions. An empty input
	// queue stalls the core.
	virtual bool xtensaInputReady() = 0;
	virtual uint32_t xtensaInputPop() = 0;
	virtual bool xtensaOutputReady(int queue) = 0;
	virtual void xtensaOutputPush(int queue, uint32_t value) = 0;
};


// Little endian Xtensa core with register windows (64 registers), zero
// overhead loops, density instructions and one level of interrupts, as it is
// used by the UVD block of the GPU. Interpreter only: instructions are
// decoded once and kept per address until they are written again.
//
// The base instruction set is described in the Xtensa ISA manual [R]. Four
// opcodes are extensions of this core; their meaning is known from the way
// the UVD firmware uses them [RE: uvdfirm.bin]:
//   op0 0, op1 6, op2 10: r = 0 input queue ready, 1 pop the input queue,
//     2/6 output queue 0/1 ready, 3/7 push into output queue 0/1
//   op0 3, r 15: at << imm8 is inserted into the cleared field of as
class XtensaCore {
public:
	enum Interrupt {
		INT_TIMER = 0
	};

	static const uint32_t CODE_BASE = 0x60000000;
	static const uint32_t CODE_SIZE = 0x20000;

	XtensaCore(XtensaBus *bus);

	void reset(uint32_t pc);

	// Executes up to count instructions, returns the number of instructions.
	// The core stops early when it waits for the input queue or when it
	// can not continue (see halted).
	int run(int count);

	bool halted() { return is_halted; }
	uint32_t pc() { return reg_pc; }
	uint32_t reg(int index) { return ar[(windowbase * 4 + index) & 63]; }

	// Sets the pending bit of an interrupt, from any thread. The software
	// clears it with INTCLEAR.
	void triggerInterrupt(int index);

private:
	enum Opcode : uint8_t {
		OP_NONE, OP_INVALID, OP_NOP,
		OP_L8UI, OP_L16UI, OP_L16SI, OP_L32I, OP_S8I, OP_S16I, OP_S32I, OP_L32R,
		OP_MOVI, OP_MOV, OP_ADDI, OP_ADD, OP_ADDX2, OP_ADDX4, OP_ADDX8,
		OP_SUB, OP_SUBX2, OP_SUBX4, OP_SUBX8, OP_AND, OP_OR, OP_XOR,
		OP_NEG, OP_ABS, OP_MIN, OP_MAX, OP_MINU, OP_MAXU,
		OP_MOVEQZ, OP_MOVNEZ, OP_MOVLTZ, OP_MOVGEZ, OP_MULL, OP_SEXT, OP_NSA, OP_NSAU,
		OP_SLLI, OP_SRAI, OP_SRLI, OP_SLL, OP_SRL, OP_SRA, OP_SRC, OP_EXTUI,
		OP_SSR, OP_SSL, OP_SSAI,
		OP_J, OP_JX, OP_CALL, OP_CALLX, OP_ENTRY, OP_RETW,
		OP_BEQZ, OP_BNEZ, OP_BLTZ, OP_BGEZ, OP_BEQI, OP_BNEI, OP_BLTI, OP_BGEI,
		OP_BLTUI, OP_BGEUI, OP_BEQ, OP_BNE, OP_BLT, OP_BGE, OP_BLTU, OP_BGEU,
		OP_BNONE, OP_BANY, OP_BALL, OP_BNALL, OP_BBC, OP_BBS, OP_BBCI, OP_BBSI,
		OP_LOOP, OP_LOOPNEZ, OP_LOOPGTZ,
		OP_RSIL, OP_RSR, OP_WSR, OP_ROTW, OP_RFE, OP_RFWO, OP_RFWU,
		OP_QUEUE_READY, OP_QUEUE_POP, OP_QUEUE_SPACE, OP_QUEUE_PUSH, OP_INSERT
	};

	struct Instruction {
		uint8_t op;
		uint8_t length;
		uint8_t window; // highest group of four registers it uses
		uint8_t r, s, t;
		uint8_t extra;
		int32_t imm;
	};

	enum SpecialRegister {
		LBEG = 0, LEND = 1, LCOUNT = 2, SAR = 3, LITBASE = 5,
		WINDOWBASE = 72, WINDOWSTART = 73, EPC1 = 177,
		INTERRUPT = 226, INTCLEAR = 227, INTENABLE = 228, PS = 230,
		EXCCAUSE = 232, CCOUNT = 234, CCOMPARE0 = 240
	};

	enum ProgramState {
		PS_INTLEVEL = 0xF,
		PS_EXCM = 0x10,
		PS_OWB = 0xF00,
		PS_CALLINC = 0x30000,
		PS_WOE = 0x40000
	};

	static const uint32_t VECTOR_OVERFLOW4 = 0x60000000;
	static const uint32_t VECTOR_UNDERFLOW4 = 0x60000040;
	static const uint32_t VECTOR_USER = 0x600005E0;
	static const uint32_t CAUSE_LEVEL1_INTERRUPT = 4;

	const Instruction *fetch(uint32_t addr);
	void decode(uint32_t addr, Instruction *instr);
	void invalid(const char *text, uint32_t value);

	uint32_t &a(int index) { return ar[(windowbase * 4 + index) & 63]; }
	void updateWindow();
	void windowOverflow();
	void windowReturn();

	uint32_t readSpecial(int index);
	void writeSpecial(int index, uint32_t value);
	bool checkInterrupt();

	XtensaBus *bus;

	uint32_t ar[64];
	uint32_t reg_pc;
	uint32_t windowbase;
	uint32_t windowstart;
	uint32_t window_used; // bits 1-3: the group belongs to a caller
	uint32_t ps;
	uint32_t lbeg, lend, lcount;
	uint32_t sar;
	uint32_t litbase;
	uint32_t epc1;
	uint32_t exccause;
	uint32_t intenable;
	std::atomic<uint32_t> interrupts;
	uint32_t ccount;
	uint32_t ccompare0;
	bool is_halted;

	std::vector<Instruction> code;
	Instruction uncached;
};
