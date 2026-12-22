
#include "ppcinstruction.h"
#include "ppcprocessor.h"

#include "common/exceptions.h"
#include "common/logger.h"

#include <climits>
#include <cmath>
#include <cstring>


/********** HELPER FUNCTIONS **********/

uint32_t rotl(uint32_t value, int bits) {
	if (!bits) return value;
	return (value << bits) | (value >> (32 - bits));
}

uint32_t genmask(int start, int end) {
	if (start <= end) {
		return (0xFFFFFFFF >> (31 - (end - start))) << (31 - end);
	}
	return (0xFFFFFFFF >> start) | (0xFFFFFFFF << (31 - end));
}

int cntlzw(uint32_t value) {
	if (!value) return 32;
	
	int zeroes = 0;
	while (!(value & 0x80000000)) {
		zeroes++;
		value <<= 1;
	}
	return zeroes;
}

bool checkCondition(PPCInstruction *instr, PPCProcessor *cpu) {
	int bo = instr->bo();
	if (!(bo & 4)) {
		// BO[3] (bo & 2): branch if CTR == 0, else if CTR != 0
		cpu->core.sprs[PPCCore::CTR]--;
		bool zero = cpu->core.sprs[PPCCore::CTR] == 0;
		if (zero != (bool)(bo & 2)) return false;
	}
	if (bo & 0x10) return true;
	if (bo & 8) return (cpu->core.cr >> (31 - instr->bi())) & 1;
	return !((cpu->core.cr >> (31 - instr->bi())) & 1);
}

void updateConditions(PPCCore *core, uint32_t result) {
	core->cr.set(PPCCore::LT, result >> 31);
	core->cr.set(PPCCore::GT, !(result >> 31) && result != 0);
	core->cr.set(PPCCore::EQ, result == 0);
}

/********** SUPERVISOR INSTRUCTIONS **********/

void PPCInstr_mfmsr(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.regs[instr->rD()] = cpu->core.msr;
}

void PPCInstr_mtmsr(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.msr = cpu->core.regs[instr->rS()];
	cpu->core.checkPendingExceptions();
}

void PPCInstr_mfsr(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.regs[instr->rD()] = cpu->core.sr[instr->sr()];
}

void PPCInstr_mtsr(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.sr[instr->sr()] = cpu->core.regs[instr->rS()];
	cpu->mmu.cache.invalidate();
}

void PPCInstr_tlbie(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->invalidateTranslations();
}

void PPCInstr_rfi(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.pc = cpu->core.sprs[PPCCore::SRR0];
	cpu->core.msr = cpu->core.sprs[PPCCore::SRR1];
	cpu->core.checkPendingExceptions();
}

/********** CACHE AND SYNCHRONIZATION INSTRUCTIONS **********/

void PPCInstr_dcbz(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t base = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	uint32_t addr = (base + cpu->core.regs[instr->rB()]) & ~0x1F;
	for (int i = 0; i < 4; i++) {
		if (!cpu->write<uint64_t>(addr, 0)) return;
		addr += 8;
	}
}

void PPCInstr_icbi(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	addr += cpu->core.regs[instr->rB()];
	
	// The Espresso does not translate the address of icbi, so it never
	// raises an exception: user code
	// may invalidate kernel code that it patched through a syscall. The
	// cache drops all ways of the set picked by the address, whatever page
	// the lines came from. The JIT keeps whole physical pages instead, so it
	// drops every page the address is mapped to for instruction fetches and
	// data accesses, in user and supervisor mode. Kernel code, for example,
	// is only mapped by an IBAT.
	MemoryAccess types[] = {MemoryAccess::Instruction, MemoryAccess::DataRead};
	for (MemoryAccess type : types) {
		for (int supervisor = 0; supervisor < 2; supervisor++) {
			uint32_t phys = addr;
			if (cpu->mmu.translate(&phys, type, supervisor, true)) {
				cpu->invalidateCode(phys);
			}
		}
	}
}

/********** NORMAL INSTRUCTIONS **********/

void PPCInstr_addi(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t base = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	cpu->core.regs[instr->rD()] = base + instr->simm();
}

void PPCInstr_addis(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t base = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	cpu->core.regs[instr->rD()] = base + ((uint32_t)instr->simm() << 16);
}

void PPCInstr_rlwimi(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t mask = genmask(instr->mb(), instr->me());
	uint32_t value = rotl(cpu->core.regs[instr->rS()], instr->sh());
	uint32_t result = (value & mask) | (cpu->core.regs[instr->rA()] & ~mask);
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_rlwinm(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t mask = genmask(instr->mb(), instr->me());
	uint32_t result = rotl(cpu->core.regs[instr->rS()], instr->sh()) & mask;
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_rlwnm(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t mask = genmask(instr->mb(), instr->me());
	int bits = cpu->core.regs[instr->rB()] & 0x1F;
	uint32_t result = rotl(cpu->core.regs[instr->rS()], bits) & mask;
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_ori(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.regs[instr->rA()] = cpu->core.regs[instr->rS()] | instr->uimm();
}

void PPCInstr_oris(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.regs[instr->rA()] = cpu->core.regs[instr->rS()] | (instr->uimm() << 16);
}

void PPCInstr_xori(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.regs[instr->rA()] = cpu->core.regs[instr->rS()] ^ instr->uimm();
}

void PPCInstr_xoris(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.regs[instr->rA()] = cpu->core.regs[instr->rS()] ^ (instr->uimm() << 16);
}

void PPCInstr_andi(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rS()] & instr->uimm();
	updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_andis(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rS()] & (instr->uimm() << 16);
	updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_mulli(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.regs[instr->rD()] = cpu->core.regs[instr->rA()] * instr->simm();
}

void PPCInstr_addic(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t left = cpu->core.regs[instr->rA()];
	uint32_t right = instr->simm();
	uint64_t result = (uint64_t)left + right;
	if (result >> 32) {
		cpu->core.sprs[PPCCore::XER] |= PPCCore::CA;
	}
	else {
		cpu->core.sprs[PPCCore::XER] &= ~PPCCore::CA;
	}
	cpu->core.regs[instr->rD()] = result;
}

void PPCInstr_addic_rc(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t left = cpu->core.regs[instr->rA()];
	uint32_t right = instr->simm();
	uint64_t result = (uint64_t)left + right;
	if (result >> 32) {
		cpu->core.sprs[PPCCore::XER] |= PPCCore::CA;
	}
	else {
		cpu->core.sprs[PPCCore::XER] &= ~PPCCore::CA;
	}
	updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rD()] = result;
}

void PPCInstr_subfic(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t left = cpu->core.regs[instr->rA()];
	uint32_t right = instr->simm();
	uint64_t result = (uint64_t)(uint32_t)~left + right + 1;
	cpu->core.setCarry(result >> 32);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_srawi(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t value = cpu->core.regs[instr->rS()];
	uint32_t result = (int32_t)value >> instr->sh();

	if (instr->sh() && (value >> 31) && (value & genmask(32 - instr->sh(), 31))) {
		cpu->core.sprs[PPCCore::XER] |= PPCCore::CA;
	}
	else {
		cpu->core.sprs[PPCCore::XER] &= ~PPCCore::CA;
	}

	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_add(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rD()] = result;
}

void PPCInstr_subf(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rB()] - cpu->core.regs[instr->rA()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rD()] = result;
}

void PPCInstr_mullw(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rA()] * cpu->core.regs[instr->rB()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rD()] = result;
}


void PPCInstr_mulhw(PPCInstruction *instr, PPCProcessor *cpu) {
	int32_t a = cpu->core.regs[instr->rA()];
	int32_t b = cpu->core.regs[instr->rB()];
	uint64_t result = (int64_t)a * (int64_t)b;
	if (instr->rc()) updateConditions(&cpu->core, result >> 32);
	cpu->core.regs[instr->rD()] = result >> 32;
}

void PPCInstr_mulhwu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint64_t result = (uint64_t)cpu->core.regs[instr->rA()] * cpu->core.regs[instr->rB()];
	if (instr->rc()) updateConditions(&cpu->core, result >> 32);
	cpu->core.regs[instr->rD()] = result >> 32;
}

void PPCInstr_divwu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t dividend = cpu->core.regs[instr->rA()];
	uint32_t divisor = cpu->core.regs[instr->rB()];
	if (divisor != 0) {
		uint32_t result = dividend / divisor;
		if (instr->rc()) updateConditions(&cpu->core, result);
		cpu->core.regs[instr->rD()] = result;
	}
}

void PPCInstr_divw(PPCInstruction *instr, PPCProcessor *cpu) {
	int32_t dividend = cpu->core.regs[instr->rA()];
	int32_t divisor = cpu->core.regs[instr->rB()];
	// The result of a division by 0 and of 0x80000000 / -1 is undefined
	// (PowerPC architecture); rD keeps its value in both cases [V], the host
	// division would raise an exception for the second one.
	if (divisor != 0 && !(dividend == INT32_MIN && divisor == -1)) {
		int32_t result = dividend / divisor;
		if (instr->rc()) updateConditions(&cpu->core, result);
		cpu->core.regs[instr->rD()] = result;
	}
}

void PPCInstr_neg(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = -cpu->core.regs[instr->rA()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rD()] = result;
}

void PPCInstr_extsb(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = (int8_t)cpu->core.regs[instr->rS()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_extsh(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = (int16_t)cpu->core.regs[instr->rS()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_cntlzw(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cntlzw(cpu->core.regs[instr->rS()]);
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_or(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rS()] | cpu->core.regs[instr->rB()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_orc(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rS()] | ~cpu->core.regs[instr->rB()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_eqv(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = ~(cpu->core.regs[instr->rS()] ^ cpu->core.regs[instr->rB()]);
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_nand(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = ~(cpu->core.regs[instr->rS()] & cpu->core.regs[instr->rB()]);
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_and(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rS()] & cpu->core.regs[instr->rB()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_xor(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rS()] ^ cpu->core.regs[instr->rB()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_nor(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = ~(cpu->core.regs[instr->rS()] | cpu->core.regs[instr->rB()]);
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_andc(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t result = cpu->core.regs[instr->rS()] & ~cpu->core.regs[instr->rB()];
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_slw(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t bits = cpu->core.regs[instr->rB()] & 0x3F;
	uint32_t result = 0;
	if (!(bits & 0x20)) {
		result = cpu->core.regs[instr->rS()] << bits;
	}
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_srw(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t bits = cpu->core.regs[instr->rB()] & 0x3F;
	uint32_t result = 0;
	if (!(bits & 0x20)) {
		result = cpu->core.regs[instr->rS()] >> bits;
	}
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_sraw(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t value = cpu->core.regs[instr->rS()];
	uint32_t bits = cpu->core.regs[instr->rB()] & 0x3F;
	
	uint32_t result;
	if (!(bits & 0x20)) {
		result = (int32_t)value >> bits;
		if (bits && (value >> 31) && (value & genmask(32 - bits, 31))) {
			cpu->core.sprs[PPCCore::XER] |= PPCCore::CA;
		}
		else {
			cpu->core.sprs[PPCCore::XER] &= ~PPCCore::CA;
		}
	}
	else {
		result = (int32_t)value >> 31;
		if (value >> 31) {
			cpu->core.sprs[PPCCore::XER] |= PPCCore::CA;
		}
		else {
			cpu->core.sprs[PPCCore::XER] &= ~PPCCore::CA;
		}
	}
	
	if (instr->rc()) updateConditions(&cpu->core, result);
	cpu->core.regs[instr->rA()] = result;
}

void PPCInstr_addc(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t left = cpu->core.regs[instr->rA()];
	uint32_t right = cpu->core.regs[instr->rB()];
	uint64_t result = (uint64_t)left + right;
	cpu->core.setCarry(result >> 32);
	if (instr->rc()) updateConditions(&cpu->core, (uint32_t)result);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_subfc(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t left = cpu->core.regs[instr->rA()];
	uint32_t right = cpu->core.regs[instr->rB()];
	uint64_t result = (uint64_t)(uint32_t)~left + right + 1;
	cpu->core.setCarry(result >> 32);
	if (instr->rc()) updateConditions(&cpu->core, (uint32_t)result);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_adde(PPCInstruction *instr, PPCProcessor *cpu) {
	uint64_t result = (uint64_t)cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()] + cpu->core.getCarry();
	cpu->core.setCarry(result >> 32);
	if (instr->rc()) updateConditions(&cpu->core, (uint32_t)result);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_addze(PPCInstruction *instr, PPCProcessor *cpu) {
	uint64_t result = (uint64_t)cpu->core.regs[instr->rA()] + cpu->core.getCarry();
	cpu->core.setCarry(result >> 32);
	if (instr->rc()) updateConditions(&cpu->core, (uint32_t)result);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_addme(PPCInstruction *instr, PPCProcessor *cpu) {
	uint64_t result = (uint64_t)cpu->core.regs[instr->rA()] + cpu->core.getCarry() + 0xFFFFFFFF;
	cpu->core.setCarry(result >> 32);
	if (instr->rc()) updateConditions(&cpu->core, (uint32_t)result);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_subfe(PPCInstruction *instr, PPCProcessor *cpu) {
	uint64_t result = (uint64_t)(uint32_t)~cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()] + cpu->core.getCarry();
	cpu->core.setCarry(result >> 32);
	if (instr->rc()) updateConditions(&cpu->core, (uint32_t)result);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_subfme(PPCInstruction *instr, PPCProcessor *cpu) {
	uint64_t result = (uint64_t)(uint32_t)~cpu->core.regs[instr->rA()] + cpu->core.getCarry() + 0xFFFFFFFF;
	cpu->core.setCarry(result >> 32);
	if (instr->rc()) updateConditions(&cpu->core, (uint32_t)result);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_subfze(PPCInstruction *instr, PPCProcessor *cpu) {
	uint64_t result = (uint64_t)(uint32_t)~cpu->core.regs[instr->rA()] + cpu->core.getCarry();
	cpu->core.setCarry(result >> 32);
	if (instr->rc()) updateConditions(&cpu->core, (uint32_t)result);
	cpu->core.regs[instr->rD()] = (uint32_t)result;
}

void PPCInstr_cmpli(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t left = cpu->core.regs[instr->rA()];
	uint32_t right = instr->uimm();
	cpu->core.cr.set(PPCCore::LT >> (4 * instr->crfD()), left < right);
	cpu->core.cr.set(PPCCore::GT >> (4 * instr->crfD()), left > right);
	cpu->core.cr.set(PPCCore::EQ >> (4 * instr->crfD()), left == right);
}

void PPCInstr_cmpi(PPCInstruction *instr, PPCProcessor *cpu) {
	int32_t left = cpu->core.regs[instr->rA()];
	int32_t right = instr->simm();
	cpu->core.cr.set(PPCCore::LT >> (4 * instr->crfD()), left < right);
	cpu->core.cr.set(PPCCore::GT >> (4 * instr->crfD()), left > right);
	cpu->core.cr.set(PPCCore::EQ >> (4 * instr->crfD()), left == right);
}

void PPCInstr_cmpl(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t left = cpu->core.regs[instr->rA()];
	uint32_t right = cpu->core.regs[instr->rB()];
	cpu->core.cr.set(PPCCore::LT >> (4 * instr->crfD()), left < right);
	cpu->core.cr.set(PPCCore::GT >> (4 * instr->crfD()), left > right);
	cpu->core.cr.set(PPCCore::EQ >> (4 * instr->crfD()), left == right);
}

void PPCInstr_cmp(PPCInstruction *instr, PPCProcessor *cpu) {
	int32_t left = cpu->core.regs[instr->rA()];
	int32_t right = cpu->core.regs[instr->rB()];
	cpu->core.cr.set(PPCCore::LT >> (4 * instr->crfD()), left < right);
	cpu->core.cr.set(PPCCore::GT >> (4 * instr->crfD()), left > right);
	cpu->core.cr.set(PPCCore::EQ >> (4 * instr->crfD()), left == right);
}

void PPCInstr_crnor(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.cr.set(0x80000000u >> instr->crbD(),
		!cpu->core.cr.get(0x80000000u >> instr->crbA()) && !cpu->core.cr.get(0x80000000u >> instr->crbB())
	);
}

void PPCInstr_crandc(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.cr.set(0x80000000u >> instr->crbD(),
		cpu->core.cr.get(0x80000000u >> instr->crbA()) && !cpu->core.cr.get(0x80000000u >> instr->crbB())
	);
}

void PPCInstr_crxor(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.cr.set(0x80000000u >> instr->crbD(),
		cpu->core.cr.get(0x80000000u >> instr->crbA()) != cpu->core.cr.get(0x80000000u >> instr->crbB())
	);
}

void PPCInstr_crnand(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.cr.set(0x80000000u >> instr->crbD(),
		!cpu->core.cr.get(0x80000000u >> instr->crbA()) || !cpu->core.cr.get(0x80000000u >> instr->crbB())
	);
}

void PPCInstr_crand(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.cr.set(0x80000000u >> instr->crbD(),
		cpu->core.cr.get(0x80000000u >> instr->crbA()) && cpu->core.cr.get(0x80000000u >> instr->crbB())
	);
}

void PPCInstr_creqv(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.cr.set(0x80000000u >> instr->crbD(),
		cpu->core.cr.get(0x80000000u >> instr->crbA()) == cpu->core.cr.get(0x80000000u >> instr->crbB())
	);
}

void PPCInstr_crorc(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.cr.set(0x80000000u >> instr->crbD(),
		cpu->core.cr.get(0x80000000u >> instr->crbA()) || !cpu->core.cr.get(0x80000000u >> instr->crbB())
	);
}

void PPCInstr_cror(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.cr.set(0x80000000u >> instr->crbD(),
		cpu->core.cr.get(0x80000000u >> instr->crbA()) || cpu->core.cr.get(0x80000000u >> instr->crbB())
	);
}

void PPCInstr_mfcr(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.regs[instr->rD()] = cpu->core.cr;
}

void PPCInstr_mtcrf(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t mask = 0;
	for (int i = 7; i >= 0; i--) {
		mask <<= 4;
		if (instr->crm() & (1 << i)) {
			mask |= 0xF;
		}
	}
	
	uint32_t value = cpu->core.regs[instr->rS()] & mask;
	cpu->core.cr = (cpu->core.cr & ~mask) | value;
}

void PPCInstr_mcrf(PPCInstruction *instr, PPCProcessor *cpu) {
	int crfD = (instr->value >> 23) & 7;
	int crfS = (instr->value >> 18) & 7;
	uint32_t field = (cpu->core.cr >> (28 - 4 * crfS)) & 0xF;
	uint32_t mask = 0xF << (28 - 4 * crfD);
	cpu->core.cr = (cpu->core.cr & ~mask) | (field << (28 - 4 * crfD));
}

void PPCInstr_b(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t target = instr->aa() ? instr->li() : cpu->core.pc - 4 + instr->li();
	if (instr->lk()) {
		cpu->core.sprs[PPCCore::LR] = cpu->core.pc;
	}
	cpu->core.pc = target;
}

void PPCInstr_bc(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t target = instr->aa() ? instr->bd() : cpu->core.pc - 4 + instr->bd();
	// LR is written whether the branch is taken or not
	if (instr->lk()) {
		cpu->core.sprs[PPCCore::LR] = cpu->core.pc;
	}
	if (checkCondition(instr, cpu)) {
		cpu->core.pc = target;
	}
}

void PPCInstr_bclr(PPCInstruction *instr, PPCProcessor *cpu) {
	if (checkCondition(instr, cpu)) {
		uint32_t target = cpu->core.sprs[PPCCore::LR];
		if (instr->lk()) {
			cpu->core.sprs[PPCCore::LR] = cpu->core.pc;
		}
		cpu->core.pc = target;
	}
}

void PPCInstr_bcctr(PPCInstruction *instr, PPCProcessor *cpu) {
	if (checkCondition(instr, cpu)) {
		if (instr->lk()) {
			cpu->core.sprs[PPCCore::LR] = cpu->core.pc;
		}
		cpu->core.pc = cpu->core.sprs[PPCCore::CTR];
	}
}

PPCCore::SPR convertSpr(int spr) {
	if (spr == 0x19) return PPCCore::SDR1;
	spr &= ~0x10;
	return (PPCCore::SPR)((spr & 0xF) | ((spr >> 1) & ~0xF));
}

void PPCInstr_mftb(PPCInstruction *instr, PPCProcessor *cpu) {
	PPCCore::SPR spr = convertSpr(instr->spr());
	cpu->core.regs[instr->rD()] = cpu->core.sprs[spr];
}

void PPCInstr_mfspr(PPCInstruction *instr, PPCProcessor *cpu) {
	PPCCore::SPR spr = convertSpr(instr->spr());
	if (spr == PPCCore::SCR) {
		cpu->core.regs[instr->rD()] = cpu->control->read();
		return;
	}
	cpu->core.regs[instr->rD()] = cpu->core.sprs[spr];
}

void PPCInstr_mtspr(PPCInstruction *instr, PPCProcessor *cpu) {
	PPCCore::SPR spr = convertSpr(instr->spr());
	cpu->core.sprs[spr] = cpu->core.regs[instr->rS()];

	// BAT registers (IBAT0-7, DBAT0-7) and HID4 (SBE enables BAT4-7): the
	// translation cache may still hold a translation of the old mapping.
	if ((PPCCore::IBAT0U <= spr && spr <= PPCCore::DBAT4U + 7) || spr == PPCCore::HID4) {
		cpu->mmu.cache.invalidate();
		cpu->logBATWrite(instr->spr(), cpu->core.regs[instr->rS()]);
	}

	if (spr == PPCCore::SCR) {
		cpu->control->write(cpu->core.regs[instr->rS()]);
	}

	// A write to WPAR empties the write gather pipe [R: Gekko/Broadway
	// behavior as emulated by Dolphin, GPFifo::ResetGatherPipe]
	if (spr == PPCCore::WPAR) {
		cpu->resetGatherPipe();
	}

	// The translations of the JIT code leave out the block of the gather pipe
	// (PPCProcessor::jitCacheBlock)
	if (spr == PPCCore::WPAR || spr == PPCCore::HID2) {
		cpu->mmu.cache.invalidate();
	}

	if (spr == PPCCore::DMAL) {
		uint32_t dmau = cpu->core.sprs[PPCCore::DMAU];
		uint32_t dmal = cpu->core.sprs[PPCCore::DMAL];
		if (dmal & 2) {
			uint32_t length = ((dmau & 0x1F) << 7) | ((dmal & 0xC) << 3);
			uint32_t memaddr = dmau & ~0x1F;
			uint32_t lcaddr = dmal & ~0x1F;
			if (dmal & 0x10) {
				cpu->copy(lcaddr, memaddr, length);
			}
			else {
				cpu->copy(memaddr, lcaddr, length);
			}
		}
	}
}

void PPCInstr_sc(PPCInstruction *instr, PPCProcessor *cpu) {
	return cpu->core.triggerException(PPCCore::SystemCall);
}

template <class T>
void PPCInstr_load(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->d();
	
	T value;
	if (cpu->read<T>(addr, &value)) {
		cpu->core.regs[instr->rD()] = value;
	}
}

template <class T>
void PPCInstr_loadu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + instr->d();
	
	T value;
	if (cpu->read<T>(addr, &value)) {
		cpu->core.regs[instr->rA()] = addr;
		cpu->core.regs[instr->rD()] = value;
	}
}

template <class T>
void PPCInstr_loadx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t base = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	uint32_t addr = base + cpu->core.regs[instr->rB()];
	
	T value;
	if (cpu->read<T>(addr, &value)) {
		cpu->core.regs[instr->rD()] = value;
	}
}

template <class T>
void PPCInstr_loadux(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	
	T value;
	if (cpu->read<T>(addr, &value)) {
		cpu->core.regs[instr->rA()] = addr;
		cpu->core.regs[instr->rD()] = value;
	}
}

template <class T>
void PPCInstr_store(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->d();
	cpu->write<T>(addr, cpu->core.regs[instr->rS()]);
}

template <class T>
void PPCInstr_storeu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + instr->d();
	if (cpu->write<T>(addr, cpu->core.regs[instr->rS()])) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_lhbrx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	uint16_t value;
	if (cpu->read<uint16_t>(addr, &value)) {
		cpu->core.regs[instr->rD()] = (uint16_t)((value >> 8) | (value << 8));
	}
}

void PPCInstr_lwbrx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	uint32_t value;
	if (cpu->read<uint32_t>(addr, &value)) {
		cpu->core.regs[instr->rD()] = __builtin_bswap32(value);
	}
}

void PPCInstr_stwbrx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	cpu->write<uint32_t>(addr, __builtin_bswap32(cpu->core.regs[instr->rS()]));
}

void PPCInstr_sthbrx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	uint16_t value = cpu->core.regs[instr->rS()];
	cpu->write<uint16_t>(addr, (uint16_t)((value >> 8) | (value << 8)));
}

template <class T>
void PPCInstr_storex(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t base = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	uint32_t addr = base + cpu->core.regs[instr->rB()];
	cpu->write<T>(addr, cpu->core.regs[instr->rS()]);
}

template <class T>
void PPCInstr_storeux(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	if (cpu->write<T>(addr, cpu->core.regs[instr->rS()])) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_lmw(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->d();
	for (int reg = instr->rD(); reg < 32; reg++) {
		if (!cpu->read<uint32_t>(addr, &cpu->core.regs[reg])) return;
		addr += 4;
	}
}

void PPCInstr_stmw(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->d();
	for (int reg = instr->rS(); reg < 32; reg++) {
		if (!cpu->write<uint32_t>(addr, cpu->core.regs[reg])) return;
		addr += 4;
	}
}

void PPCInstr_lswi(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	
	int count = instr->nb();
	if (count == 0) {
		count = 32;
	}
	
	int r = instr->rD() - 1;
	for (int i = 0; i < count; i++) {
		int byte = i % 4;
		if (byte == 0) {
			r = (r + 1) % 32;
			cpu->core.regs[r] = 0;
		}
		
		uint8_t value;
		if (!cpu->read<uint8_t>(addr++, &value)) return;
		
		cpu->core.regs[r] |= value << (8 * (3 - byte));
	}
}

void PPCInstr_stswi(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	
	int count = instr->nb();
	if (count == 0) {
		count = 32;
	}
	
	int r = instr->rS() - 1;
	for (int i = 0; i < count; i++) {
		int byte = i % 4;
		if (byte == 0) {
			r = (r + 1) % 32;
		}
		
		uint8_t value = cpu->core.regs[r] >> (8 * (3 - byte));
		if (!cpu->write<uint8_t>(addr++, value)) return;
	}
}

void PPCInstr_lwarx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t base = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	uint32_t addr = base + cpu->core.regs[instr->rB()];
	cpu->loadReserved(addr, &cpu->core.regs[instr->rD()]);
}

void PPCInstr_stwcx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t base = instr->rA() ? cpu->core.regs[instr->rA()] : 0;
	uint32_t addr = base + cpu->core.regs[instr->rB()];
	bool success;
	if (!cpu->storeConditional(addr, cpu->core.regs[instr->rS()], &success)) return;
	cpu->core.cr.set(PPCCore::EQ, success);
	cpu->core.cr.set(PPCCore::LT | PPCCore::GT, false);
}

/********** FLOATING POINT INSTRUCTIONS **********/

// Register model (Espresso/Gekko): every FPR holds two values, ps0 and ps1.
// ps0 is the double precision value used by all normal floating point
// instructions, ps1 is only used by the paired single instructions. Single
// precision results and lfs fill ps0 and ps1 (HID2[PSE], as Cafe OS runs).

static uint32_t floatToBits(float value) {
	uint32_t bits;
	memcpy(&bits, &value, 4);
	return bits;
}

static float bitsToFloat(uint32_t bits) {
	float value;
	memcpy(&value, &bits, 4);
	return value;
}

static double bitsToDouble(uint64_t bits) {
	double value;
	memcpy(&value, &bits, 8);
	return value;
}

static double roundSingle(double value) {
	return (double)(float)value;
}

static void setPS(PPCProcessor *cpu, int reg, double ps0, double ps1) {
	cpu->core.fprs[reg].ps0 = ps0;
	cpu->core.fprs[reg].ps1 = ps1;
}

// Updates FPSCR[FPRF] from a result (class and sign bits, FPSCR bits 15-19).
static void updateFPRF(PPCProcessor *cpu, double value) {
	uint32_t fprf;
	switch (std::fpclassify(value)) {
		case FP_NAN: fprf = 0x11; break;
		case FP_INFINITE: fprf = std::signbit(value) ? 0x09 : 0x05; break;
		case FP_ZERO: fprf = std::signbit(value) ? 0x12 : 0x02; break;
		case FP_SUBNORMAL: fprf = std::signbit(value) ? 0x18 : 0x14; break;
		default: fprf = std::signbit(value) ? 0x08 : 0x04; break;
	}
	cpu->core.fpscr = (cpu->core.fpscr & ~0x1F000) | (fprf << 12);
}

static void updateCR1(PPCInstruction *instr, PPCProcessor *cpu) {
	if (instr->rc()) {
		cpu->core.cr = (cpu->core.cr & ~0x0F000000) | ((cpu->core.fpscr >> 4) & 0x0F000000);
	}
}

static void setDouble(PPCInstruction *instr, PPCProcessor *cpu, double result) {
	cpu->core.fprs[instr->rD()].ps0 = result;
	updateFPRF(cpu, result);
	updateCR1(instr, cpu);
}

static void setSingle(PPCInstruction *instr, PPCProcessor *cpu, double result) {
	result = roundSingle(result);
	setPS(cpu, instr->rD(), result, result);
	updateFPRF(cpu, result);
	updateCR1(instr, cpu);
}

#define FA cpu->core.fprs[instr->rA()].ps0
#define FB cpu->core.fprs[instr->rB()].ps0
#define FC cpu->core.fprs[instr->rC()].ps0

static bool loadSingle(PPCProcessor *cpu, uint32_t addr, int reg) {
	uint32_t bits;
	if (!cpu->read<uint32_t>(addr, &bits)) return false;
	double value = bitsToFloat(bits);
	setPS(cpu, reg, value, value);
	return true;
}

static bool loadDouble(PPCProcessor *cpu, uint32_t addr, int reg) {
	uint64_t bits;
	if (!cpu->read<uint64_t>(addr, &bits)) return false;
	cpu->core.fprs[reg].ps0 = bitsToDouble(bits);
	return true;
}

static bool storeSingle(PPCProcessor *cpu, uint32_t addr, int reg) {
	return cpu->write<uint32_t>(addr, floatToBits((float)cpu->core.fprs[reg].ps0));
}

static bool storeDouble(PPCProcessor *cpu, uint32_t addr, int reg) {
	return cpu->write<uint64_t>(addr, cpu->core.fprs[reg].bits0());
}

void PPCInstr_lfs(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->d();
	loadSingle(cpu, addr, instr->rD());
}

void PPCInstr_lfd(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->d();
	loadDouble(cpu, addr, instr->rD());
}

void PPCInstr_lfsu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + instr->d();
	if (loadSingle(cpu, addr, instr->rD())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_lfdu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + instr->d();
	if (loadDouble(cpu, addr, instr->rD())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_lfsx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	loadSingle(cpu, addr, instr->rD());
}

void PPCInstr_lfdx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	loadDouble(cpu, addr, instr->rD());
}

void PPCInstr_lfsux(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	if (loadSingle(cpu, addr, instr->rD())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_lfdux(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	if (loadDouble(cpu, addr, instr->rD())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_stfs(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->d();
	storeSingle(cpu, addr, instr->rS());
}

void PPCInstr_stfd(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->d();
	storeDouble(cpu, addr, instr->rS());
}

void PPCInstr_stfsu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + instr->d();
	if (storeSingle(cpu, addr, instr->rS())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_stfdu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + instr->d();
	if (storeDouble(cpu, addr, instr->rS())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_stfsx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	storeSingle(cpu, addr, instr->rS());
}

void PPCInstr_stfdx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	storeDouble(cpu, addr, instr->rS());
}

void PPCInstr_stfsux(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	if (storeSingle(cpu, addr, instr->rS())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_stfdux(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	if (storeDouble(cpu, addr, instr->rS())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_stfiwx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	cpu->write<uint32_t>(addr, (uint32_t)cpu->core.fprs[instr->rS()].bits0());
}

void PPCInstr_fmr(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.fprs[instr->rD()].ps0 = FB;
	updateCR1(instr, cpu);
}

void PPCInstr_fneg(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.fprs[instr->rD()].ps0 = -FB;
	updateCR1(instr, cpu);
}

void PPCInstr_fabs(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.fprs[instr->rD()].ps0 = std::fabs(FB);
	updateCR1(instr, cpu);
}

void PPCInstr_fnabs(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.fprs[instr->rD()].ps0 = -std::fabs(FB);
	updateCR1(instr, cpu);
}

void PPCInstr_fres(PPCInstruction *instr, PPCProcessor *cpu) {
	setSingle(instr, cpu, 1.0 / FB);
}

void PPCInstr_frsqrte(PPCInstruction *instr, PPCProcessor *cpu) {
	setDouble(instr, cpu, 1.0 / std::sqrt(FB));
}

void PPCInstr_frsp(PPCInstruction *instr, PPCProcessor *cpu) {
	setSingle(instr, cpu, FB);
}

// fctiw/fctiwz: the result is in the low word of the register, the high word
// is undefined (0xFFF80000 on the 750 family).
static void convertToInt(PPCInstruction *instr, PPCProcessor *cpu, int rn) {
	double value = FB;
	int32_t result;
	if (std::isnan(value)) {
		result = INT32_MIN;
	}
	else {
		if (rn == 0) value = std::nearbyint(value); // host default: nearest even
		else if (rn == 1) value = std::trunc(value);
		else if (rn == 2) value = std::ceil(value);
		else value = std::floor(value);

		if (value > 2147483647.0) result = INT32_MAX;
		else if (value < -2147483648.0) result = INT32_MIN;
		else result = (int32_t)value;
	}
	cpu->core.fprs[instr->rD()].setBits0(0xFFF8000000000000ull | (uint32_t)result);
	updateCR1(instr, cpu);
}

void PPCInstr_fctiw(PPCInstruction *instr, PPCProcessor *cpu) {
	convertToInt(instr, cpu, cpu->core.fpscr & 3);
}

void PPCInstr_fctiwz(PPCInstruction *instr, PPCProcessor *cpu) {
	convertToInt(instr, cpu, 1);
}

void PPCInstr_fmul(PPCInstruction *instr, PPCProcessor *cpu) { setDouble(instr, cpu, FA * FC); }
void PPCInstr_fmuls(PPCInstruction *instr, PPCProcessor *cpu) { setSingle(instr, cpu, FA * FC); }
void PPCInstr_fdiv(PPCInstruction *instr, PPCProcessor *cpu) { setDouble(instr, cpu, FA / FB); }
void PPCInstr_fdivs(PPCInstruction *instr, PPCProcessor *cpu) { setSingle(instr, cpu, FA / FB); }
void PPCInstr_fadd(PPCInstruction *instr, PPCProcessor *cpu) { setDouble(instr, cpu, FA + FB); }
void PPCInstr_fadds(PPCInstruction *instr, PPCProcessor *cpu) { setSingle(instr, cpu, FA + FB); }
void PPCInstr_fsub(PPCInstruction *instr, PPCProcessor *cpu) { setDouble(instr, cpu, FA - FB); }
void PPCInstr_fsubs(PPCInstruction *instr, PPCProcessor *cpu) { setSingle(instr, cpu, FA - FB); }

// The multiply-add instructions are fused (one rounding).
void PPCInstr_fmadd(PPCInstruction *instr, PPCProcessor *cpu) { setDouble(instr, cpu, std::fma(FA, FC, FB)); }
void PPCInstr_fmadds(PPCInstruction *instr, PPCProcessor *cpu) { setSingle(instr, cpu, std::fma(FA, FC, FB)); }
void PPCInstr_fmsub(PPCInstruction *instr, PPCProcessor *cpu) { setDouble(instr, cpu, std::fma(FA, FC, -FB)); }
void PPCInstr_fmsubs(PPCInstruction *instr, PPCProcessor *cpu) { setSingle(instr, cpu, std::fma(FA, FC, -FB)); }
void PPCInstr_fnmadd(PPCInstruction *instr, PPCProcessor *cpu) { setDouble(instr, cpu, -std::fma(FA, FC, FB)); }
void PPCInstr_fnmadds(PPCInstruction *instr, PPCProcessor *cpu) { setSingle(instr, cpu, -std::fma(FA, FC, FB)); }
void PPCInstr_fnmsub(PPCInstruction *instr, PPCProcessor *cpu) { setDouble(instr, cpu, -std::fma(FA, FC, -FB)); }
void PPCInstr_fnmsubs(PPCInstruction *instr, PPCProcessor *cpu) { setSingle(instr, cpu, -std::fma(FA, FC, -FB)); }

void PPCInstr_fsel(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.fprs[instr->rD()].ps0 = FA >= 0.0 ? FC : FB;
	updateCR1(instr, cpu);
}

static void compareFloat(PPCProcessor *cpu, int crf, double left, double right) {
	uint32_t c;
	if (std::isnan(left) || std::isnan(right)) c = 1;
	else if (left < right) c = 8;
	else if (left > right) c = 4;
	else c = 2;

	int shift = 28 - 4 * crf;
	cpu->core.cr = (cpu->core.cr & ~(0xF << shift)) | (c << shift);
	cpu->core.fpscr = (cpu->core.fpscr & ~0xF000) | (c << 12);
}

void PPCInstr_fcmpu(PPCInstruction *instr, PPCProcessor *cpu) {
	compareFloat(cpu, instr->crfD(), FA, FB);
}

void PPCInstr_fcmpo(PPCInstruction *instr, PPCProcessor *cpu) {
	compareFloat(cpu, instr->crfD(), FA, FB);
}

void PPCInstr_mffs(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.fprs[instr->rD()].setBits0(0xFFF8000000000000ull | cpu->core.fpscr);
	updateCR1(instr, cpu);
}

void PPCInstr_mtfsf(PPCInstruction *instr, PPCProcessor *cpu) {
	uint8_t fm = (instr->value >> 17) & 0xFF;

	uint32_t mask = 0;
	for (int i = 0; i < 8; i++) {
		mask <<= 4;
		if (fm & 0x80) {
			mask |= 0xF;
		}
		fm <<= 1;
	}

	cpu->core.fpscr &= ~mask;
	cpu->core.fpscr |= (uint32_t)cpu->core.fprs[instr->rB()].bits0() & mask;
	updateCR1(instr, cpu);
}

void PPCInstr_mtfsfi(PPCInstruction *instr, PPCProcessor *cpu) {
	int shift = 28 - 4 * instr->crfD();
	uint32_t imm = (instr->value >> 12) & 0xF;
	cpu->core.fpscr = (cpu->core.fpscr & ~(0xF << shift)) | (imm << shift);
	updateCR1(instr, cpu);
}

void PPCInstr_mtfsb0(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.fpscr &= ~(0x80000000 >> instr->crbD());
	updateCR1(instr, cpu);
}

void PPCInstr_mtfsb1(PPCInstruction *instr, PPCProcessor *cpu) {
	cpu->core.fpscr |= 0x80000000 >> instr->crbD();
	updateCR1(instr, cpu);
}

void PPCInstr_mcrfs(PPCInstruction *instr, PPCProcessor *cpu) {
	int src = 28 - 4 * ((instr->value >> 18) & 7);
	int dst = 28 - 4 * instr->crfD();
	uint32_t field = (cpu->core.fpscr >> src) & 0xF;
	cpu->core.cr = (cpu->core.cr & ~(0xF << dst)) | (field << dst);
	// The exception bits that were copied are cleared (not FEX/VX).
	cpu->core.fpscr &= ~((field << src) & 0x9FF80700);
}

/********** PAIRED SINGLE INSTRUCTIONS **********/

static int gqrScale(uint32_t scale) {
	return scale & 0x20 ? (int)scale - 64 : (int)scale;
}

static int quantizedSize(int type) {
	if (type == 4 || type == 6) return 1;
	if (type == 5 || type == 7) return 2;
	return 4;
}

static bool loadQuantized(PPCProcessor *cpu, uint32_t addr, int type, int scale, double *value) {
	if (type == 4 || type == 6) {
		uint8_t raw;
		if (!cpu->read<uint8_t>(addr, &raw)) return false;
		*value = std::ldexp(type == 4 ? (double)raw : (double)(int8_t)raw, -scale);
	}
	else if (type == 5 || type == 7) {
		uint16_t raw;
		if (!cpu->read<uint16_t>(addr, &raw)) return false;
		*value = std::ldexp(type == 5 ? (double)raw : (double)(int16_t)raw, -scale);
	}
	else {
		uint32_t raw;
		if (!cpu->read<uint32_t>(addr, &raw)) return false;
		*value = bitsToFloat(raw);
	}
	return true;
}

static bool storeQuantized(PPCProcessor *cpu, uint32_t addr, int type, int scale, double value) {
	if (type == 0 || type > 7 || type < 4) {
		return cpu->write<uint32_t>(addr, floatToBits((float)value));
	}

	double scaled = std::ldexp(value, scale);
	double min, max;
	if (type == 4) { min = 0; max = 255; }
	else if (type == 5) { min = 0; max = 65535; }
	else if (type == 6) { min = -128; max = 127; }
	else { min = -32768; max = 32767; }

	if (std::isnan(scaled)) scaled = 0;
	if (scaled < min) scaled = min;
	if (scaled > max) scaled = max;

	int32_t converted = (int32_t)scaled;
	if (type == 4 || type == 6) return cpu->write<uint8_t>(addr, (uint8_t)converted);
	return cpu->write<uint16_t>(addr, (uint16_t)converted);
}

static bool psqLoad(PPCProcessor *cpu, uint32_t addr, int rD, int i, int w) {
	uint32_t config = cpu->core.sprs[PPCCore::GQR0 + i];
	int scale = gqrScale((config >> 24) & 0x3F);
	int type = (config >> 16) & 7;

	double ps0, ps1 = 1.0;
	if (!loadQuantized(cpu, addr, type, scale, &ps0)) return false;
	if (!w) {
		if (!loadQuantized(cpu, addr + quantizedSize(type), type, scale, &ps1)) return false;
	}
	setPS(cpu, rD, ps0, ps1);
	return true;
}

static bool psqStore(PPCProcessor *cpu, uint32_t addr, int rS, int i, int w) {
	uint32_t config = cpu->core.sprs[PPCCore::GQR0 + i];
	int scale = gqrScale((config >> 8) & 0x3F);
	int type = config & 7;

	if (!storeQuantized(cpu, addr, type, scale, cpu->core.fprs[rS].ps0)) return false;
	if (!w) {
		return storeQuantized(cpu, addr + quantizedSize(type), type, scale, cpu->core.fprs[rS].ps1);
	}
	return true;
}

void PPCInstr_psq_l(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->ps_d();
	psqLoad(cpu, addr, instr->rD(), instr->ps_i(), instr->ps_w());
}

void PPCInstr_psq_lu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + instr->ps_d();
	if (psqLoad(cpu, addr, instr->rD(), instr->ps_i(), instr->ps_w())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_psq_st(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + instr->ps_d();
	psqStore(cpu, addr, instr->rS(), instr->ps_i(), instr->ps_w());
}

void PPCInstr_psq_stu(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + instr->ps_d();
	if (psqStore(cpu, addr, instr->rS(), instr->ps_i(), instr->ps_w())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_psq_lx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	psqLoad(cpu, addr, instr->rD(), instr->psx_i(), instr->psx_w());
}

void PPCInstr_psq_lux(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	if (psqLoad(cpu, addr, instr->rD(), instr->psx_i(), instr->psx_w())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

void PPCInstr_psq_stx(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = (instr->rA() ? cpu->core.regs[instr->rA()] : 0) + cpu->core.regs[instr->rB()];
	psqStore(cpu, addr, instr->rS(), instr->psx_i(), instr->psx_w());
}

void PPCInstr_psq_stux(PPCInstruction *instr, PPCProcessor *cpu) {
	uint32_t addr = cpu->core.regs[instr->rA()] + cpu->core.regs[instr->rB()];
	if (psqStore(cpu, addr, instr->rS(), instr->psx_i(), instr->psx_w())) {
		cpu->core.regs[instr->rA()] = addr;
	}
}

#define PA0 cpu->core.fprs[instr->rA()].ps0
#define PA1 cpu->core.fprs[instr->rA()].ps1
#define PB0 cpu->core.fprs[instr->rB()].ps0
#define PB1 cpu->core.fprs[instr->rB()].ps1
#define PC0 cpu->core.fprs[instr->rC()].ps0
#define PC1 cpu->core.fprs[instr->rC()].ps1

// Paired single results are rounded to single precision.
static void setPaired(PPCInstruction *instr, PPCProcessor *cpu, double ps0, double ps1) {
	ps0 = roundSingle(ps0);
	ps1 = roundSingle(ps1);
	setPS(cpu, instr->rD(), ps0, ps1);
	updateFPRF(cpu, ps0);
	updateCR1(instr, cpu);
}

// Moves and merges copy the values without rounding.
static void movePaired(PPCInstruction *instr, PPCProcessor *cpu, double ps0, double ps1) {
	setPS(cpu, instr->rD(), ps0, ps1);
	updateCR1(instr, cpu);
}

void PPCInstr_ps_mr(PPCInstruction *instr, PPCProcessor *cpu) { movePaired(instr, cpu, PB0, PB1); }
void PPCInstr_ps_neg(PPCInstruction *instr, PPCProcessor *cpu) { movePaired(instr, cpu, -PB0, -PB1); }
void PPCInstr_ps_abs(PPCInstruction *instr, PPCProcessor *cpu) { movePaired(instr, cpu, std::fabs(PB0), std::fabs(PB1)); }
void PPCInstr_ps_nabs(PPCInstruction *instr, PPCProcessor *cpu) { movePaired(instr, cpu, -std::fabs(PB0), -std::fabs(PB1)); }
void PPCInstr_ps_merge00(PPCInstruction *instr, PPCProcessor *cpu) { movePaired(instr, cpu, PA0, PB0); }
void PPCInstr_ps_merge01(PPCInstruction *instr, PPCProcessor *cpu) { movePaired(instr, cpu, PA0, PB1); }
void PPCInstr_ps_merge10(PPCInstruction *instr, PPCProcessor *cpu) { movePaired(instr, cpu, PA1, PB0); }
void PPCInstr_ps_merge11(PPCInstruction *instr, PPCProcessor *cpu) { movePaired(instr, cpu, PA1, PB1); }

void PPCInstr_ps_add(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, PA0 + PB0, PA1 + PB1); }
void PPCInstr_ps_sub(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, PA0 - PB0, PA1 - PB1); }
void PPCInstr_ps_mul(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, PA0 * PC0, PA1 * PC1); }
void PPCInstr_ps_div(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, PA0 / PB0, PA1 / PB1); }
void PPCInstr_ps_res(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, 1.0 / PB0, 1.0 / PB1); }
void PPCInstr_ps_rsqrte(PPCInstruction *instr, PPCProcessor *cpu) {
	setPaired(instr, cpu, 1.0 / std::sqrt(PB0), 1.0 / std::sqrt(PB1));
}
void PPCInstr_ps_sel(PPCInstruction *instr, PPCProcessor *cpu) {
	movePaired(instr, cpu, PA0 >= 0.0 ? PC0 : PB0, PA1 >= 0.0 ? PC1 : PB1);
}

void PPCInstr_ps_madd(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, std::fma(PA0, PC0, PB0), std::fma(PA1, PC1, PB1)); }
void PPCInstr_ps_msub(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, std::fma(PA0, PC0, -PB0), std::fma(PA1, PC1, -PB1)); }
void PPCInstr_ps_nmadd(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, -std::fma(PA0, PC0, PB0), -std::fma(PA1, PC1, PB1)); }
void PPCInstr_ps_nmsub(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, -std::fma(PA0, PC0, -PB0), -std::fma(PA1, PC1, -PB1)); }

void PPCInstr_ps_sum0(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, PA0 + PB1, PC1); }
void PPCInstr_ps_sum1(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, PC0, PA0 + PB1); }
void PPCInstr_ps_muls0(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, PA0 * PC0, PA1 * PC0); }
void PPCInstr_ps_muls1(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, PA0 * PC1, PA1 * PC1); }
void PPCInstr_ps_madds0(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, std::fma(PA0, PC0, PB0), std::fma(PA1, PC0, PB1)); }
void PPCInstr_ps_madds1(PPCInstruction *instr, PPCProcessor *cpu) { setPaired(instr, cpu, std::fma(PA0, PC1, PB0), std::fma(PA1, PC1, PB1)); }

void PPCInstr_ps_cmpu0(PPCInstruction *instr, PPCProcessor *cpu) { compareFloat(cpu, instr->crfD(), PA0, PB0); }
void PPCInstr_ps_cmpo0(PPCInstruction *instr, PPCProcessor *cpu) { compareFloat(cpu, instr->crfD(), PA0, PB0); }
void PPCInstr_ps_cmpu1(PPCInstruction *instr, PPCProcessor *cpu) { compareFloat(cpu, instr->crfD(), PA1, PB1); }
void PPCInstr_ps_cmpo1(PPCInstruction *instr, PPCProcessor *cpu) { compareFloat(cpu, instr->crfD(), PA1, PB1); }

// All instructions that use the floating point registers raise a floating
// point unavailable exception while MSR[FP] is clear. Cafe OS saves and
// restores the FPU state of a thread lazily from this exception.
static bool isFloatingPoint(PPCInstruction *instr) {
	int type = instr->opcode();
	if (type == 4) return instr->opcode2() != 1014; // all paired singles except dcbz_l
	if (type >= 48 && type <= 61) return type != 58; // lf*, stf*, psq_*, opcode 59
	if (type == 63) return true;
	if (type == 31) {
		int xo = instr->opcode2();
		return xo == 535 || xo == 567 || xo == 599 || xo == 631 || xo == 663 ||
			xo == 695 || xo == 727 || xo == 759 || xo == 983;
	}
	return false;
}

// The interpreter function of the instruction, null if it is unknown
PPCInstrFunc PPCInstruction::decode() {

	int type = opcode();
	if (type == 4) {
		int type = opcode2();
		if (type == 0) return PPCInstr_ps_cmpu0;
		else if (type == 64) return PPCInstr_ps_cmpu1;
		else if (type == 96) return PPCInstr_ps_cmpo1;
		else if (type == 18) return PPCInstr_ps_div;
		else if (type == 20) return PPCInstr_ps_sub;
		else if (type == 21) return PPCInstr_ps_add;
		else if (type == 32) return PPCInstr_ps_cmpo0;
		else if (type == 40) return PPCInstr_ps_neg;
		else if (type == 72) return PPCInstr_ps_mr;
		else if (type == 136) return PPCInstr_ps_nabs;
		else if (type == 264) return PPCInstr_ps_abs;
		else if (type == 528) return PPCInstr_ps_merge00;
		else if (type == 560) return PPCInstr_ps_merge01;
		else if (type == 592) return PPCInstr_ps_merge10;
		else if (type == 624) return PPCInstr_ps_merge11;
		else if (((value >> 1) & 0x3F) == 6) return PPCInstr_psq_lx;
		else if (((value >> 1) & 0x3F) == 7) return PPCInstr_psq_stx;
		else if (((value >> 1) & 0x3F) == 38) return PPCInstr_psq_lux;
		else if (((value >> 1) & 0x3F) == 39) return PPCInstr_psq_stux;
		else {
			int type = opcode3();
			if (type == 10) return PPCInstr_ps_sum0;
			else if (type == 11) return PPCInstr_ps_sum1;
			else if (type == 12) return PPCInstr_ps_muls0;
			else if (type == 13) return PPCInstr_ps_muls1;
			else if (type == 14) return PPCInstr_ps_madds0;
			else if (type == 15) return PPCInstr_ps_madds1;
			else if (type == 23) return PPCInstr_ps_sel;
			else if (type == 24) return PPCInstr_ps_res;
			else if (type == 26) return PPCInstr_ps_rsqrte;
			else if (type == 25) return PPCInstr_ps_mul;
			else if (type == 28) return PPCInstr_ps_msub;
			else if (type == 29) return PPCInstr_ps_madd;
			else if (type == 30) return PPCInstr_ps_nmsub;
			else if (type == 31) return PPCInstr_ps_nmadd;
		}
	}
	else if (type == 7) return PPCInstr_mulli;
	else if (type == 14) return PPCInstr_addi;
	else if (type == 15) return PPCInstr_addis;
	else if (type == 16) return PPCInstr_bc;
	else if (type == 18) return PPCInstr_b;
	else if (type == 20) return PPCInstr_rlwimi;
	else if (type == 21) return PPCInstr_rlwinm;
	else if (type == 23) return PPCInstr_rlwnm;
	else if (type == 24) return PPCInstr_ori;
	else if (type == 25) return PPCInstr_oris;
	else if (type == 26) return PPCInstr_xori;
	else if (type == 27) return PPCInstr_xoris;
	else if (type == 28) return PPCInstr_andi;
	else if (type == 29) return PPCInstr_andis;
	else if (type == 32) return PPCInstr_load<uint32_t>;
	else if (type == 33) return PPCInstr_loadu<uint32_t>;
	else if (type == 34) return PPCInstr_load<uint8_t>;
	else if (type == 35) return PPCInstr_loadu<uint8_t>;
	else if (type == 40) return PPCInstr_load<uint16_t>;
	else if (type == 41) return PPCInstr_loadu<uint16_t>;
	else if (type == 42) return PPCInstr_load<int16_t>;
	else if (type == 43) return PPCInstr_loadu<int16_t>;
	else if (type == 8) return PPCInstr_subfic;
	else if (type == 10) return PPCInstr_cmpli;
	else if (type == 11) return PPCInstr_cmpi;
	else if (type == 12) return PPCInstr_addic;
	else if (type == 13) return PPCInstr_addic_rc;
	else if (type == 17) return PPCInstr_sc;
	else if (type == 19) {
		int type = opcode2();
		if (type == 0) return PPCInstr_mcrf;
		else if (type == 16) return PPCInstr_bclr;
		else if (type == 33) return PPCInstr_crnor;
		else if (type == 50) return PPCInstr_rfi;
		else if (type == 129) return PPCInstr_crandc;
		else if (type == 193) return PPCInstr_crxor;
		else if (type == 225) return PPCInstr_crnand;
		else if (type == 257) return PPCInstr_crand;
		else if (type == 289) return PPCInstr_creqv;
		else if (type == 417) return PPCInstr_crorc;
		else if (type == 449) return PPCInstr_cror;
		else if (type == 528) return PPCInstr_bcctr;
	}
	else if (type == 31) {
		int type = opcode2();
		if (type == 0) return PPCInstr_cmp;
		else if (type == 8) return PPCInstr_subfc;
		else if (type == 10) return PPCInstr_addc;
		else if (type == 11) return PPCInstr_mulhwu;
		else if (type == 19) return PPCInstr_mfcr;
		else if (type == 20) return PPCInstr_lwarx;
		else if (type == 23) return PPCInstr_loadx<uint32_t>;
		else if (type == 24) return PPCInstr_slw;
		else if (type == 26) return PPCInstr_cntlzw;
		else if (type == 28) return PPCInstr_and;
		else if (type == 32) return PPCInstr_cmpl;
		else if (type == 40) return PPCInstr_subf;
		else if (type == 55) return PPCInstr_loadux<uint32_t>;
		else if (type == 60) return PPCInstr_andc;
		else if (type == 75) return PPCInstr_mulhw;
		else if (type == 83) return PPCInstr_mfmsr;
		else if (type == 87) return PPCInstr_loadx<uint8_t>;
		else if (type == 104) return PPCInstr_neg;
		else if (type == 119) return PPCInstr_loadux<uint8_t>;
		else if (type == 124) return PPCInstr_nor;
		else if (type == 136) return PPCInstr_subfe;
		else if (type == 138) return PPCInstr_adde;
		else if (type == 144) return PPCInstr_mtcrf;
		else if (type == 146) return PPCInstr_mtmsr;
		else if (type == 150) return PPCInstr_stwcx;
		else if (type == 151) return PPCInstr_storex<uint32_t>;
		else if (type == 183) return PPCInstr_storeux<uint32_t>;
		else if (type == 200) return PPCInstr_subfze;
		else if (type == 202) return PPCInstr_addze;
		else if (type == 232) return PPCInstr_subfme;
		else if (type == 284) return PPCInstr_eqv;
		else if (type == 476) return PPCInstr_nand;
		else if (type == 535) return PPCInstr_lfsx;
		else if (type == 599) return PPCInstr_lfdx;
		else if (type == 663) return PPCInstr_stfsx;
		else if (type == 727) return PPCInstr_stfdx;
		else if (type == 790) return PPCInstr_lhbrx;
		else if (type == 918) return PPCInstr_sthbrx;
		else if (type == 983) return PPCInstr_stfiwx;
		else if (type == 210) return PPCInstr_mtsr;
		else if (type == 215) return PPCInstr_storex<uint8_t>;
		else if (type == 234) return PPCInstr_addme;
		else if (type == 235) return PPCInstr_mullw;
		else if (type == 247) return PPCInstr_storeux<uint8_t>;
		else if (type == 279) return PPCInstr_loadx<uint16_t>;
		else if (type == 266) return PPCInstr_add;
		else if (type == 534) return PPCInstr_lwbrx;
		else if (type == 662) return PPCInstr_stwbrx;
		else if (type == 306) return PPCInstr_tlbie;
		else if (type == 311) return PPCInstr_loadux<uint16_t>;
		else if (type == 316) return PPCInstr_xor;
		else if (type == 339) return PPCInstr_mfspr;
		else if (type == 343) return PPCInstr_loadx<int16_t>;
		else if (type == 371) return PPCInstr_mftb;
		else if (type == 375) return PPCInstr_loadux<int16_t>;
		else if (type == 407) return PPCInstr_storex<uint16_t>;
		else if (type == 412) return PPCInstr_orc;
		else if (type == 439) return PPCInstr_storeux<uint16_t>;
		else if (type == 444) return PPCInstr_or;
		else if (type == 459) return PPCInstr_divwu;
		else if (type == 467) return PPCInstr_mtspr;
		else if (type == 491) return PPCInstr_divw;
		else if (type == 536) return PPCInstr_srw;
		else if (type == 567) return PPCInstr_lfsux;
		else if (type == 595) return PPCInstr_mfsr;
		else if (type == 597) return PPCInstr_lswi;
		else if (type == 631) return PPCInstr_lfdux;
		else if (type == 695) return PPCInstr_stfsux;
		else if (type == 725) return PPCInstr_stswi;
		else if (type == 759) return PPCInstr_stfdux;
		else if (type == 792) return PPCInstr_sraw;
		else if (type == 824) return PPCInstr_srawi;
		else if (type == 922) return PPCInstr_extsh;
		else if (type == 954) return PPCInstr_extsb;
		else if (type == 982) return PPCInstr_icbi;
		else if (type == 1014) return PPCInstr_dcbz;
	}
	else if (type == 36) return PPCInstr_store<uint32_t>;
	else if (type == 37) return PPCInstr_storeu<uint32_t>;
	else if (type == 38) return PPCInstr_store<uint8_t>;
	else if (type == 39) return PPCInstr_storeu<uint8_t>;
	else if (type == 44) return PPCInstr_store<uint16_t>;
	else if (type == 45) return PPCInstr_storeu<uint16_t>;
	else if (type == 46) return PPCInstr_lmw;
	else if (type == 47) return PPCInstr_stmw;
	else if (type == 48) return PPCInstr_lfs;
	else if (type == 49) return PPCInstr_lfsu;
	else if (type == 50) return PPCInstr_lfd;
	else if (type == 51) return PPCInstr_lfdu;
	else if (type == 52) return PPCInstr_stfs;
	else if (type == 53) return PPCInstr_stfsu;
	else if (type == 54) return PPCInstr_stfd;
	else if (type == 55) return PPCInstr_stfdu;
	else if (type == 56) return PPCInstr_psq_l;
	else if (type == 57) return PPCInstr_psq_lu;
	else if (type == 59) {
		int type = opcode3();
		if (type == 18) return PPCInstr_fdivs;
		else if (type == 20) return PPCInstr_fsubs;
		else if (type == 21) return PPCInstr_fadds;
		else if (type == 24) return PPCInstr_fres;
		else if (type == 25) return PPCInstr_fmuls;
		else if (type == 28) return PPCInstr_fmsubs;
		else if (type == 29) return PPCInstr_fmadds;
		else if (type == 30) return PPCInstr_fnmsubs;
		else if (type == 31) return PPCInstr_fnmadds;
	}
	else if (type == 60) return PPCInstr_psq_st;
	else if (type == 61) return PPCInstr_psq_stu;
	else if (type == 63) {
		int type = opcode2();
		if (type == 0) return PPCInstr_fcmpu;
		else if (type == 12) return PPCInstr_frsp;
		else if (type == 14) return PPCInstr_fctiw;
		else if (type == 15) return PPCInstr_fctiwz;
		else if (type == 32) return PPCInstr_fcmpo;
		else if (type == 38) return PPCInstr_mtfsb1;
		else if (type == 64) return PPCInstr_mcrfs;
		else if (type == 70) return PPCInstr_mtfsb0;
		else if (type == 134) return PPCInstr_mtfsfi;
		else if (type == 136) return PPCInstr_fnabs;
		else if (type == 18) return PPCInstr_fdiv;
		else if (type == 20) return PPCInstr_fsub;
		else if (type == 21) return PPCInstr_fadd;
		else if (type == 40) return PPCInstr_fneg;
		else if (type == 72) return PPCInstr_fmr;
		else if (type == 264) return PPCInstr_fabs;
		else if (type == 583) return PPCInstr_mffs;
		else if (type == 711) return PPCInstr_mtfsf;
		else {
			int type = opcode3();
			if (type == 23) return PPCInstr_fsel;
			else if (type == 25) return PPCInstr_fmul;
			else if (type == 26) return PPCInstr_frsqrte;
			else if (type == 28) return PPCInstr_fmsub;
			else if (type == 29) return PPCInstr_fmadd;
			else if (type == 30) return PPCInstr_fnmsub;
			else if (type == 31) return PPCInstr_fnmadd;
		}
	}
	return nullptr;
}

bool PPCInstruction::isFloatingPoint() {
	return ::isFloatingPoint(this);
}

void PPCInstruction::execute(PPCProcessor *cpu) {
	if (!(cpu->core.msr & 0x2000) && isFloatingPoint()) {
		cpu->core.triggerException(PPCCore::FloatingPointUnavailable);
		return;
	}
	
	PPCInstrFunc func = decode();
	if (func) {
		func(this, cpu);
	}
}
