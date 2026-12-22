
#pragma once

#include <cstdint>
#include <cstddef>


enum Register {
	RAX, RCX, RDX, RBX, RSP, RBP, RSI, RDI
};

// Condition codes of jcc and cmovcc
enum Condition {
	COND_O, COND_NO, COND_B, COND_AE, COND_E, COND_NE, COND_BE, COND_A,
	COND_S, COND_NS, COND_P, COND_NP, COND_L, COND_GE, COND_LE, COND_G
};


class X86CodeGenerator {
public:
	X86CodeGenerator(size_t size);
	~X86CodeGenerator();
	
	char *get();
	size_t size();
	
	void seek(size_t pos);
	size_t tell();
	
	void u8(uint8_t value); // 1 byte
	void u32(uint32_t value); // 4 bytes
	void u64(uint64_t value); // 8 bytes
	
	bool isU8(uint32_t value);
	void displace(uint8_t mod, Register base, uint32_t offset); // 2, 3, 5 or 6 bytes
	
	void rex(); // 1 byte
	
	void ret(); // 1 byte
	
	void flipCarry(); // 1 byte
	
	void pushReg64(Register reg); // 1 byte
	void popReg64(Register reg); // 1 byte
	
	void movReg32(Register dest, Register source); // 2 bytes
	void movReg64(Register dest, Register source); // 3 bytes
	void movImm32(Register dest, uint32_t value); // 5 bytes
	void movImm64(Register dest, uint64_t value); // 10 bytes
	
	void loadMem32(Register dest, Register base, uint32_t offset); // 6+ bytes
	void loadMem64(Register dest, Register base, uint32_t offset); // 7+ bytes
	
	void storeMem32(Register base, uint32_t offset, Register source); // 6+ bytes
	void storeMemImm32(Register base, uint32_t offset, uint32_t value); // 10+ bytes
	
	void lea64(Register reg, Register base, uint32_t offset); // 7+ bytes
	
	void swap32(Register reg); // 2 bytes
	
	void addRegReg32(Register reg, Register other); // 2 bytes
	void addRegReg64(Register reg, Register other); // 3 bytes
	void addRegImm32(Register reg, uint32_t value); // 6 bytes
	void addRegImm64(Register reg, uint32_t value); // 7 bytes
	void addMemReg32(Register base, uint32_t offset, Register other); // 6+ bytes
	void addMemImm32(Register base, uint32_t offset, uint32_t value); // 10+ bytes
	void addRegMem32(Register reg, Register base, uint32_t offset); // 6+ bytes
	
	void subRegReg32(Register reg, Register other); // 2 bytes
	void subRegImm32(Register reg, uint32_t value); // 6 bytes
	void subRegImm64(Register reg, uint32_t value); // 7 bytes
	
	void adcRegReg32(Register reg, Register other); // 2 bytes
	void adcRegImm32(Register reg, uint32_t imm); // 6 bytes
	
	void sbbRegReg32(Register reg, Register other); // 2 bytes
	void sbbRegImm32(Register reg, uint32_t imm); // 6 bytes
	
	void mulReg32(Register reg); // 2 bytes
	
	void negReg32(Register reg); // 2 bytes
	
	void decMem32(Register base, uint32_t offset); //6+ bytes
	
	void shlReg32(Register reg); // 2 bytes
	void shrReg32(Register reg); // 2 bytes
	void sarReg32(Register reg); // 2 bytes
	
	void rolReg32(Register reg); // 2 bytes
	void rorReg32(Register reg); // 2 bytes
	
	void shlImm32(Register reg, uint8_t bits); // 2 or 3 bytes	
	void shrImm32(Register reg, uint8_t bits); // 2 or 3 bytes
	void sarImm32(Register reg, uint8_t bits); // 2 or 3 bytes
	
	void rolImm32(Register reg, uint8_t bits); // 2 or 3 bytes
	void rorImm32(Register reg, uint8_t bits); // 2 or 3 bytes
	void rcrImm32(Register reg, uint8_t bits); // 2 or 3 bytes
	
	void andReg32(Register reg, Register other); // 2 bytes
	void andImm32(Register reg, uint32_t value); // 6 bytes
	void andMemImm32(Register base, uint32_t offset, uint32_t value); // 10+ bytes
	
	void orReg32(Register reg, Register other); // 2 bytes
	void orImm32(Register reg, uint32_t value); // 6 bytes
	void orMemReg32(Register base, uint32_t offset, Register reg); // 6+ bytes
	void orMemImm32(Register base, uint32_t offset, uint32_t value); // 10+ bytes
	
	void xorReg32(Register reg, Register other); // 2 bytes
	void xorImm32(Register reg, uint32_t value); // 6 bytes
	
	void notReg32(Register reg); // 2 bytes
	
	void callAbs(Register temp, uint64_t addr); // 12 bytes
	
	void jumpRel(uint32_t offset); // 2 or 5 bytes
	void jumpAbs(Register temp, uint64_t addr); // 12 bytes
	
	void jumpIfCarry(uint8_t offset); // 2 bytes
	void jumpIfNotCarry(uint8_t offset); // 2 bytes
	
	void jumpIfOverflow(uint8_t offset); // 2 bytes
	void jumpIfNotOverflow(uint8_t offset); // 2 bytes
	
	void jumpIfZero(uint8_t offset); // 2 bytes
	void jumpIfNotZero(uint8_t offset); // 2 bytes
	
	void jumpIfSign(uint8_t offset); // 2 bytes
	void jumpIfNotSign(uint8_t offset); // 2 bytes
	
	void jumpIfEqual(uint8_t offset); // 2 bytes
	void jumpIfNotEqual(uint8_t offset); // 2 bytes
	
	void jumpIfBelow(uint8_t offset); // 2 bytes
	
	void compareImm32(Register reg, uint32_t value); // 5 or 6 bytes
	
	void testReg32(Register a, Register b); // 2 bytes
	void testReg8(Register a, Register b); // 2 bytes, AL to BL
	
	void bitTestMem32(Register base, uint32_t offset, uint8_t bit); // 8+ bytes
	void bitTestReg32(Register reg, uint8_t bit); // 4 bytes
	
	void bitTestSetMem32(Register base, uint32_t offset, uint8_t bit); // 8+ bytes
	void bitTestResetMem32(Register base, uint32_t offset, uint8_t bit); // 8+ bytes
	void bitTestResetReg32(Register reg, uint8_t bit); // 4 bytes

	void cmpRegReg32(Register reg, Register other); // 2 bytes
	void cmpRegMem32(Register reg, Register base, uint32_t offset); // 6+ bytes
	void cmpMemImm32(Register base, uint32_t offset, uint32_t value); // 10+ bytes
	void cmpMemReg32(Register base, uint32_t offset, Register reg); // 6+ bytes
	void subMemImm8(Register base, uint32_t offset, uint8_t value); // 7+ bytes
	void subRegMem32(Register reg, Register base, uint32_t offset); // 6+ bytes
	void andRegMem32(Register reg, Register base, uint32_t offset); // 6+ bytes
	void orRegMem32(Register reg, Register base, uint32_t offset); // 6+ bytes
	void xorRegMem32(Register reg, Register base, uint32_t offset); // 6+ bytes
	void imulRegMem32(Register reg, Register base, uint32_t offset); // 7+ bytes
	void imulRegImm32(Register reg, Register source, uint32_t value); // 6 bytes
	void movsx8(Register dest, Register source); // 3 bytes, source AL to BL
	void movsx16(Register dest, Register source); // 3 bytes
	void cmov(Condition cond, Register dest, Register source); // 3 bytes
	void storeMemImm8(Register base, uint32_t offset, uint8_t value); // 7+ bytes
	void loadMem8zx(Register dest, Register base, uint32_t offset); // 7+ bytes, movzx
	void loadMem16zx(Register dest, Register base, uint32_t offset); // 7+ bytes, movzx
	void storeMem8(Register base, uint32_t offset, Register source); // 6+ bytes, AL to BL
	void storeMem16(Register base, uint32_t offset, Register source); // 7+ bytes
	void swap16(Register reg); // 4 bytes, rol r16, 8
	void leaRip64(Register reg); // 7 bytes, displacement filled in by patchRel32
	void jumpReg64(Register reg); // 2 bytes
	void decReg32(Register reg); // 2 bytes
	void testRegImm32(Register reg, uint32_t value); // 6 bytes
	void movzx8(Register dest, Register source); // 3 bytes, source AL to BL
	void storeMem64(Register base, uint32_t offset, Register source); // 7+ bytes
	void addRegMem64(Register reg, Register base, uint32_t offset); // 7+ bytes
	void subRegMem64(Register reg, Register base, uint32_t offset); // 7+ bytes

	// [base + index + offset]
	void loadMemIndex64(Register dest, Register base, Register index, uint32_t offset); // 8 bytes
	void cmpRegMemIndex64(Register reg, Register base, Register index, uint32_t offset); // 8 bytes
	void storeMemIndex4(Register base, Register index, uint32_t offset, Register source); // 7 bytes, index * 4

	// Jumps with a 32 bit displacement that is filled in later by
	// patchRel32. They return the position of the displacement.
	size_t jumpRel32(); // 5 bytes
	size_t jumpIfRel32(Condition cond); // 6 bytes
	size_t callRel32(); // 5 bytes
	void patchRel32(size_t pos, size_t target);

private:
	void reserve(size_t size);
	
	char *buffer;
	size_t offset;
	size_t capacity;
};
