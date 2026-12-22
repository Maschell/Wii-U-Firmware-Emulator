
#include "cpu/xtensa.h"

#include "common/logger.h"

#include <cstring>


static int32_t signExtend(uint32_t value, int bits) {
	return (int32_t)(value << (32 - bits)) >> (32 - bits);
}

static int countLeadingZeros(uint32_t value) {
	return value ? __builtin_clz(value) : 32;
}


XtensaCore::XtensaCore(XtensaBus *bus) {
	this->bus = bus;
	code.resize(CODE_SIZE);
	interrupts = 0;
	reset(CODE_BASE);
}

void XtensaCore::reset(uint32_t pc) {
	memset(ar, 0, sizeof(ar));
	memset(code.data(), 0, code.size() * sizeof(Instruction));
	reg_pc = pc;
	windowbase = 0;
	windowstart = 1;
	ps = PS_EXCM | PS_INTLEVEL;
	lbeg = lend = lcount = 0;
	sar = 0;
	litbase = 0;
	epc1 = 0;
	exccause = 0;
	intenable = 0;
	interrupts = 0;
	ccount = 0;
	ccompare0 = 0;
	is_halted = false;
	updateWindow();
}

void XtensaCore::triggerInterrupt(int index) {
	interrupts |= 1 << index;
}

void XtensaCore::invalid(const char *text, uint32_t value) {
	Logger::error("Xtensa: %s 0x%X at 0x%08X", text, value, reg_pc);
	is_halted = true;
}


// Groups of four registers above the current window that still belong to a
// caller must be saved before they are used.
void XtensaCore::updateWindow() {
	if ((ps & PS_WOE) && !(ps & PS_EXCM)) {
		window_used = ((windowstart >> windowbase) | (windowstart << (16 - windowbase))) & 0xE;
	}
	else {
		window_used = 0;
	}
}

void XtensaCore::windowOverflow() {
	int n = 1;
	while (!(window_used & (1 << n))) n++;
	
	ps = (ps & ~PS_OWB) | (windowbase << 8) | PS_EXCM;
	epc1 = reg_pc;
	windowbase = (windowbase + n) & 15;
	
	int size = 2;
	if (windowstart & (1 << ((windowbase + 1) & 15))) size = 0;
	else if (windowstart & (1 << ((windowbase + 2) & 15))) size = 1;
	reg_pc = VECTOR_OVERFLOW4 + size * 0x80;
	updateWindow();
}

void XtensaCore::windowReturn() {
	uint32_t target = a(0);
	int n = target >> 30;
	uint32_t owb = windowbase;
	
	int m = 0;
	for (int i = 3; i > 0; i--) {
		if (windowstart & (1 << ((windowbase - i) & 15))) m = i;
	}
	if (n == 0 || (m != 0 && m != n)) {
		invalid("invalid window for retw", target);
		return;
	}
	
	windowbase = (windowbase - n) & 15;
	if (windowstart & (1 << windowbase)) {
		windowstart &= ~(1 << owb);
		reg_pc = (reg_pc & 0xC0000000) | (target & 0x3FFFFFFF);
	}
	else {
		ps = (ps & ~PS_OWB) | (owb << 8) | PS_EXCM;
		epc1 = reg_pc;
		reg_pc = VECTOR_UNDERFLOW4 + (n - 1) * 0x80;
	}
	updateWindow();
}

uint32_t XtensaCore::readSpecial(int index) {
	switch (index) {
		case LBEG: return lbeg;
		case LEND: return lend;
		case LCOUNT: return lcount;
		case SAR: return sar;
		case LITBASE: return litbase;
		case WINDOWBASE: return windowbase;
		case WINDOWSTART: return windowstart;
		case EPC1: return epc1;
		case INTERRUPT: return interrupts;
		case INTENABLE: return intenable;
		case PS: return ps;
		case EXCCAUSE: return exccause;
		case CCOUNT: return ccount;
		case CCOMPARE0: return ccompare0;
	}
	Logger::warning("Unknown Xtensa special register read: %i", index);
	return 0;
}

void XtensaCore::writeSpecial(int index, uint32_t value) {
	switch (index) {
		case LBEG: lbeg = value; break;
		case LEND: lend = value; break;
		case LCOUNT: lcount = value; break;
		case SAR: sar = value & 63; break;
		case LITBASE: litbase = value; break;
		case WINDOWBASE: windowbase = value & 15; updateWindow(); break;
		case WINDOWSTART: windowstart = value & 0xFFFF; updateWindow(); break;
		case EPC1: epc1 = value; break;
		case INTERRUPT: interrupts |= value; break;
		case INTCLEAR: interrupts &= ~value; break;
		case INTENABLE: intenable = value; break;
		case PS: ps = value; updateWindow(); break;
		case EXCCAUSE: exccause = value; break;
		case CCOUNT: ccount = value; break;
		case CCOMPARE0:
			ccompare0 = value;
			interrupts &= ~(1 << INT_TIMER);
			break;
		default:
			// The reset code clears registers of options that nothing uses
			if (value) Logger::warning("Unknown Xtensa special register write: %i (0x%08X)", index, value);
	}
}

bool XtensaCore::checkInterrupt() {
	if (!(interrupts & intenable) || (ps & (PS_INTLEVEL | PS_EXCM))) return false;
	epc1 = reg_pc;
	exccause = CAUSE_LEVEL1_INTERRUPT;
	ps |= PS_EXCM;
	reg_pc = VECTOR_USER;
	updateWindow();
	return true;
}

const XtensaCore::Instruction *XtensaCore::fetch(uint32_t addr) {
	uint32_t offset = addr - CODE_BASE;
	if (offset < CODE_SIZE) {
		Instruction *instr = &code[offset];
		if (instr->op == OP_NONE) decode(addr, instr);
		return instr;
	}
	decode(addr, &uncached);
	return &uncached;
}

void XtensaCore::decode(uint32_t addr, Instruction *instr) {
	uint32_t w = bus->xtensaRead(addr, 1);
	w |= bus->xtensaRead(addr + 1, 1) << 8;
	
	int op0 = w & 15;
	int t = (w >> 4) & 15;
	int s = (w >> 8) & 15;
	int r = (w >> 12) & 15;
	
	Instruction i;
	i.op = OP_INVALID;
	i.length = op0 >= 8 ? 2 : 3;
	i.r = r;
	i.s = s;
	i.t = t;
	i.extra = 0;
	i.imm = 0;
	
	int window = 0;
	auto use = [&](int reg) { if (reg / 4 > window) window = reg / 4; };
	
	if (op0 >= 8) {
		switch (op0) {
			case 8: i.op = OP_L32I; i.imm = r * 4; use(s); use(t); break;
			case 9: i.op = OP_S32I; i.imm = r * 4; use(s); use(t); break;
			case 10: i.op = OP_ADD; use(r); use(s); use(t); break;
			case 11:
				// addi.n ar, as, imm
				i.op = OP_ADDI; i.t = r; i.imm = t ? t : -1;
				use(r); use(s);
				break;
			case 12:
				use(s);
				if (t < 8) {
					i.op = OP_MOVI; i.t = s;
					i.imm = r | ((t & 7) << 4);
					if (i.imm >= 96) i.imm -= 128;
				}
				else {
					i.op = t & 4 ? OP_BNEZ : OP_BEQZ;
					i.imm = addr + 4 + (r | ((t & 3) << 4));
				}
				break;
			case 13:
				if (r == 0) { i.op = OP_MOV; use(s); use(t); }
				else if (r == 15 && t == 1) i.op = OP_RETW;
				else if (r == 15 && t == 3) i.op = OP_NOP;
				break;
		}
		i.window = window ? 0xE & ((2 << window) - 1) : 0;
		if (i.op == OP_INVALID) i.imm = w;
		*instr = i;
		return;
	}
	
	w |= bus->xtensaRead(addr + 2, 1) << 16;
	int op1 = (w >> 16) & 15;
	int op2 = (w >> 20) & 15;
	int imm8 = (w >> 16) & 255;
	
	if (op0 == 0) {
		if (op1 == 0) {
			if (op2 == 0) {
				if (r == 0) {
					if ((t >> 2) == 2) {
						if ((t & 3) == 1) i.op = OP_RETW;
						else if ((t & 3) == 2) { i.op = OP_JX; use(s); }
					}
					else if ((t >> 2) == 3) {
						i.op = OP_CALLX; i.extra = t & 3;
						use(s); use((t & 3) * 4);
					}
				}
				else if (r == 2) i.op = OP_NOP; // isync, rsync, dsync, memw, nop
				else if (r == 3 && t == 0) {
					if (s == 0) i.op = OP_RFE;
					else if (s == 4) i.op = OP_RFWO;
					else if (s == 5) i.op = OP_RFWU;
				}
				else if (r == 6) { i.op = OP_RSIL; use(t); }
			}
			else if (op2 <= 3) {
				static const uint8_t ops[] = {0, OP_AND, OP_OR, OP_XOR};
				i.op = ops[op2]; use(r); use(s); use(t);
			}
			else if (op2 == 4) {
				if (r == 0) { i.op = OP_SSR; use(s); }
				else if (r == 1) { i.op = OP_SSL; use(s); }
				else if (r == 4) { i.op = OP_SSAI; i.imm = s | ((t & 1) << 4); }
				else if (r == 8) { i.op = OP_ROTW; i.imm = signExtend(t, 4); }
				else if (r == 14) { i.op = OP_NSA; use(s); use(t); }
				else if (r == 15) { i.op = OP_NSAU; use(s); use(t); }
			}
			else if (op2 == 5) {
				// Region protection attributes, the caches are not emulated
				if (r == 6 || r == 14) i.op = OP_NOP;
			}
			else if (op2 == 6) {
				if (s == 0) i.op = OP_NEG;
				else if (s == 1) i.op = OP_ABS;
				use(r); use(t);
			}
			else if (op2 >= 8) {
				static const uint8_t ops[] = {
					OP_ADD, OP_ADDX2, OP_ADDX4, OP_ADDX8, OP_SUB, OP_SUBX2, OP_SUBX4, OP_SUBX8
				};
				i.op = ops[op2 - 8]; use(r); use(s); use(t);
			}
		}
		else if (op1 == 1) {
			switch (op2) {
				case 0: case 1:
					i.op = OP_SLLI; i.imm = 32 - (((op2 & 1) << 4) | t);
					use(r); use(s);
					break;
				case 2: case 3:
					i.op = OP_SRAI; i.imm = ((op2 & 1) << 4) | s;
					use(r); use(t);
					break;
				case 4: i.op = OP_SRLI; i.imm = s; use(r); use(t); break;
				case 8: i.op = OP_SRC; use(r); use(s); use(t); break;
				case 9: i.op = OP_SRL; use(r); use(t); break;
				case 10: i.op = OP_SLL; use(r); use(s); break;
				case 11: i.op = OP_SRA; use(r); use(t); break;
			}
		}
		else if (op1 == 2) {
			if (op2 == 8) { i.op = OP_MULL; use(r); use(s); use(t); }
		}
		else if (op1 == 3) {
			static const uint8_t ops[] = {
				OP_RSR, OP_WSR, OP_SEXT, OP_INVALID, OP_MIN, OP_MAX, OP_MINU, OP_MAXU,
				OP_MOVEQZ, OP_MOVNEZ, OP_MOVLTZ, OP_MOVGEZ,
				OP_INVALID, OP_INVALID, OP_INVALID, OP_INVALID
			};
			i.op = ops[op2];
			if (op2 < 2) { i.imm = (w >> 8) & 255; use(t); }
			else if (op2 == 2) { i.imm = t + 7; use(r); use(s); }
			else { use(r); use(s); use(t); }
		}
		else if (op1 == 4 || op1 == 5) {
			i.op = OP_EXTUI; i.extra = s | ((op1 & 1) << 4);
			i.imm = (1 << (op2 + 1)) - 1;
			use(r); use(t);
		}
		else if (op1 == 6 && op2 == 10) {
			if ((r == 3 || r == 7) && t == 0) { i.op = OP_QUEUE_PUSH; i.extra = r >> 2; use(s); }
			else if (s == 0) {
				if (r == 0) i.op = OP_QUEUE_READY;
				else if (r == 1) i.op = OP_QUEUE_POP;
				else if (r == 2 || r == 6) { i.op = OP_QUEUE_SPACE; i.extra = r >> 2; }
				use(t);
			}
		}
		else if (op1 == 9) {
			// l32e, s32e
			if (op2 == 0) i.op = OP_L32I;
			else if (op2 == 4) i.op = OP_S32I;
			i.imm = (r - 16) * 4;
			use(s); use(t);
		}
	}
	else if (op0 == 1) {
		i.op = OP_L32R; i.imm = signExtend((w >> 8) | 0xFFFF0000, 32) * 4;
		use(t);
	}
	else if (op0 == 2) {
		use(s); use(t);
		switch (r) {
			case 0: i.op = OP_L8UI; i.imm = imm8; break;
			case 1: i.op = OP_L16UI; i.imm = imm8 * 2; break;
			case 2: i.op = OP_L32I; i.imm = imm8 * 4; break;
			case 4: i.op = OP_S8I; i.imm = imm8; break;
			case 5: i.op = OP_S16I; i.imm = imm8 * 2; break;
			case 6: i.op = OP_S32I; i.imm = imm8 * 4; break;
			case 7: i.op = OP_NOP; break; // the caches are not emulated
			case 9: i.op = OP_L16SI; i.imm = imm8 * 2; break;
			case 10: i.op = OP_MOVI; i.imm = signExtend((s << 8) | imm8, 12); window = 0; use(t); break;
			case 12: i.op = OP_ADDI; i.imm = signExtend(imm8, 8); break;
			case 13: i.op = OP_ADDI; i.imm = signExtend(imm8, 8) * 256; break;
		}
	}
	else if (op0 == 3 && r == 15) {
		i.op = OP_INSERT; i.imm = imm8; use(s); use(t);
		if (imm8 > 31) i.op = OP_INVALID;
	}
	else if (op0 == 5) {
		i.op = OP_CALL; i.extra = t & 3;
		i.imm = (addr & ~3) + signExtend(w >> 6, 18) * 4 + 4;
		use((t & 3) * 4);
		if (i.extra == 0) i.op = OP_INVALID;
	}
	else if (op0 == 6) {
		int n = t & 3;
		int m = t >> 2;
		if (n == 0) { i.op = OP_J; i.imm = addr + 4 + signExtend(w >> 6, 18); }
		else if (n == 1) {
			static const uint8_t ops[] = {OP_BEQZ, OP_BNEZ, OP_BLTZ, OP_BGEZ};
			i.op = ops[m]; i.imm = addr + 4 + signExtend(w >> 12, 12);
			use(s);
		}
		else if (n == 2) {
			static const uint8_t ops[] = {OP_BEQI, OP_BNEI, OP_BLTI, OP_BGEI};
			i.op = ops[m]; i.imm = addr + 4 + signExtend(imm8, 8);
			i.extra = r;
			use(s);
		}
		else if (m == 0) { i.op = OP_ENTRY; i.imm = (w >> 12) * 8; use(s); }
		else if (m == 1) {
			if (r >= 8 && r <= 10) {
				static const uint8_t ops[] = {OP_LOOP, OP_LOOPNEZ, OP_LOOPGTZ};
				i.op = ops[r - 8]; i.imm = addr + 4 + imm8;
				use(s);
			}
		}
		else {
			i.op = m == 2 ? OP_BLTUI : OP_BGEUI;
			i.imm = addr + 4 + signExtend(imm8, 8);
			i.extra = r;
			use(s);
		}
	}
	else if (op0 == 7) {
		static const uint8_t ops[] = {
			OP_BNONE, OP_BEQ, OP_BLT, OP_BLTU, OP_BALL, OP_BBC, OP_BBCI, OP_BBCI,
			OP_BANY, OP_BNE, OP_BGE, OP_BGEU, OP_BNALL, OP_BBS, OP_BBSI, OP_BBSI
		};
		i.op = ops[r]; i.imm = addr + 4 + signExtend(imm8, 8);
		use(s);
		if ((r & 7) >= 6) i.extra = t | ((r & 1) << 4);
		else use(t);
	}
	
	i.window = window ? 0xE & ((2 << window) - 1) : 0;
	if (i.op == OP_INVALID) i.imm = w;
	*instr = i;
}

int XtensaCore::run(int count) {
	static const int32_t B4CONST[] = {-1, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 16, 32, 64, 128, 256};
	static const uint32_t B4CONSTU[] = {32768, 65536, 2, 3, 4, 5, 6, 7, 8, 10, 12, 16, 32, 64, 128, 256};
	
	int executed = 0;
	while (executed < count && !is_halted) {
		if (interrupts & intenable) checkInterrupt();
		
		const Instruction *i = fetch(reg_pc);
		if (i->window & window_used) {
			windowOverflow();
			continue;
		}
		
		uint32_t next = reg_pc + i->length;
		bool jump = false;
		
		uint32_t *w = ar + windowbase * 4;
		#define REG(n) (*(windowbase <= 12 ? &w[n] : &ar[(windowbase * 4 + (n)) & 63]))
		uint32_t s = REG(i->s);
		uint32_t t = REG(i->t);
		#define BRANCH(cond) if (cond) { next = i->imm; jump = true; } break
		
		switch (i->op) {
			case OP_NOP: break;
			
			case OP_L8UI: REG(i->t) = bus->xtensaRead(s + i->imm, 1); break;
			case OP_L16UI: REG(i->t) = bus->xtensaRead(s + i->imm, 2); break;
			case OP_L16SI: REG(i->t) = (int16_t)bus->xtensaRead(s + i->imm, 2); break;
			case OP_L32I: REG(i->t) = bus->xtensaRead(s + i->imm, 4); break;
			case OP_L32R:
				if (litbase & 1) REG(i->t) = bus->xtensaRead((litbase & 0xFFFFF000) + i->imm, 4);
				else REG(i->t) = bus->xtensaRead(((reg_pc + 3) & ~3) + i->imm, 4);
				break;
			case OP_S8I: case OP_S16I: case OP_S32I: {
				uint32_t addr = s + i->imm;
				int size = i->op == OP_S8I ? 1 : i->op == OP_S16I ? 2 : 4;
				bus->xtensaWrite(addr, t, size);
				if (addr - CODE_BASE < CODE_SIZE) {
					uint32_t offset = addr - CODE_BASE;
					uint32_t start = offset < 2 ? 0 : offset - 2;
					for (uint32_t k = start; k < offset + size && k < CODE_SIZE; k++) code[k].op = OP_NONE;
				}
				break;
			}
			
			case OP_MOVI: REG(i->t) = i->imm; break;
			case OP_MOV: REG(i->t) = s; break;
			case OP_ADDI: REG(i->t) = s + i->imm; break;
			case OP_ADD: REG(i->r) = s + t; break;
			case OP_ADDX2: REG(i->r) = (s << 1) + t; break;
			case OP_ADDX4: REG(i->r) = (s << 2) + t; break;
			case OP_ADDX8: REG(i->r) = (s << 3) + t; break;
			case OP_SUB: REG(i->r) = s - t; break;
			case OP_SUBX2: REG(i->r) = (s << 1) - t; break;
			case OP_SUBX4: REG(i->r) = (s << 2) - t; break;
			case OP_SUBX8: REG(i->r) = (s << 3) - t; break;
			case OP_AND: REG(i->r) = s & t; break;
			case OP_OR: REG(i->r) = s | t; break;
			case OP_XOR: REG(i->r) = s ^ t; break;
			case OP_NEG: REG(i->r) = -t; break;
			case OP_ABS: REG(i->r) = (int32_t)t < 0 ? -t : t; break;
			case OP_MIN: REG(i->r) = (int32_t)s < (int32_t)t ? s : t; break;
			case OP_MAX: REG(i->r) = (int32_t)s > (int32_t)t ? s : t; break;
			case OP_MINU: REG(i->r) = s < t ? s : t; break;
			case OP_MAXU: REG(i->r) = s > t ? s : t; break;
			case OP_MOVEQZ: if (t == 0) REG(i->r) = s; break;
			case OP_MOVNEZ: if (t != 0) REG(i->r) = s; break;
			case OP_MOVLTZ: if ((int32_t)t < 0) REG(i->r) = s; break;
			case OP_MOVGEZ: if ((int32_t)t >= 0) REG(i->r) = s; break;
			case OP_MULL: REG(i->r) = s * t; break;
			case OP_SEXT: REG(i->r) = signExtend(s, i->imm + 1); break;
			case OP_NSA: REG(i->t) = countLeadingZeros((int32_t)s < 0 ? ~s : s) - 1; break;
			case OP_NSAU: REG(i->t) = countLeadingZeros(s); break;
			
			case OP_SLLI: REG(i->r) = i->imm < 32 ? s << i->imm : 0; break;
			case OP_SRAI: REG(i->r) = (int32_t)t >> i->imm; break;
			case OP_SRLI: REG(i->r) = t >> i->imm; break;
			case OP_SLL: REG(i->r) = (uint32_t)(((uint64_t)s << 32) >> sar); break;
			case OP_SRL: REG(i->r) = (uint32_t)((uint64_t)t >> sar); break;
			case OP_SRA: REG(i->r) = (uint32_t)((int64_t)(int32_t)t >> sar); break;
			case OP_SRC: REG(i->r) = (uint32_t)((((uint64_t)s << 32) | t) >> sar); break;
			case OP_EXTUI: REG(i->r) = (t >> i->extra) & i->imm; break;
			case OP_SSR: sar = s & 31; break;
			case OP_SSL: sar = 32 - (s & 31); break;
			case OP_SSAI: sar = i->imm; break;
			
			case OP_J: next = i->imm; jump = true; break;
			case OP_JX: next = s; jump = true; break;
			case OP_CALL: case OP_CALLX:
				ps = (ps & ~PS_CALLINC) | (i->extra << 16);
				REG(i->extra * 4) = (i->extra << 30) | (next & 0x3FFFFFFF);
				next = i->op == OP_CALL ? i->imm : s;
				jump = true;
				break;
			case OP_ENTRY: {
				int n = (ps >> 16) & 3;
				if (i->s > 3 || !(ps & PS_WOE) || (ps & PS_EXCM)) {
					invalid("invalid entry", ps);
					return executed;
				}
				uint32_t needed = 0xE & ((2 << n) - 1);
				if (n && (needed & window_used)) {
					windowOverflow();
					continue;
				}
				a(n * 4 + i->s) = s - i->imm;
				windowbase = (windowbase + n) & 15;
				windowstart |= 1 << windowbase;
				updateWindow();
				break;
			}
			case OP_RETW:
				windowReturn();
				executed++;
				ccount++;
				if (ccount == ccompare0) interrupts |= 1 << INT_TIMER;
				continue;
			
			case OP_BEQZ: BRANCH(s == 0);
			case OP_BNEZ: BRANCH(s != 0);
			case OP_BLTZ: BRANCH((int32_t)s < 0);
			case OP_BGEZ: BRANCH((int32_t)s >= 0);
			case OP_BEQI: BRANCH((int32_t)s == B4CONST[i->extra]);
			case OP_BNEI: BRANCH((int32_t)s != B4CONST[i->extra]);
			case OP_BLTI: BRANCH((int32_t)s < B4CONST[i->extra]);
			case OP_BGEI: BRANCH((int32_t)s >= B4CONST[i->extra]);
			case OP_BLTUI: BRANCH(s < B4CONSTU[i->extra]);
			case OP_BGEUI: BRANCH(s >= B4CONSTU[i->extra]);
			case OP_BEQ: BRANCH(s == t);
			case OP_BNE: BRANCH(s != t);
			case OP_BLT: BRANCH((int32_t)s < (int32_t)t);
			case OP_BGE: BRANCH((int32_t)s >= (int32_t)t);
			case OP_BLTU: BRANCH(s < t);
			case OP_BGEU: BRANCH(s >= t);
			case OP_BNONE: BRANCH((s & t) == 0);
			case OP_BANY: BRANCH((s & t) != 0);
			case OP_BALL: BRANCH((~s & t) == 0);
			case OP_BNALL: BRANCH((~s & t) != 0);
			case OP_BBC: BRANCH(!((s >> (t & 31)) & 1));
			case OP_BBS: BRANCH((s >> (t & 31)) & 1);
			case OP_BBCI: BRANCH(!((s >> i->extra) & 1));
			case OP_BBSI: BRANCH((s >> i->extra) & 1);
			
			case OP_LOOP: case OP_LOOPNEZ: case OP_LOOPGTZ:
				lcount = s - 1;
				lbeg = next;
				lend = i->imm;
				if ((i->op == OP_LOOPNEZ && s == 0) || (i->op == OP_LOOPGTZ && (int32_t)s <= 0)) {
					next = lend;
					jump = true;
				}
				break;
			
			case OP_RSIL: {
				uint32_t old = ps;
				ps = (ps & ~PS_INTLEVEL) | i->s;
				REG(i->t) = old;
				break;
			}
			case OP_RSR: REG(i->t) = readSpecial(i->imm); break;
			case OP_WSR: writeSpecial(i->imm, t); break;
			case OP_ROTW: windowbase = (windowbase + i->imm) & 15; updateWindow(); break;
			case OP_RFE:
				ps &= ~PS_EXCM;
				next = epc1;
				jump = true;
				updateWindow();
				break;
			case OP_RFWO: case OP_RFWU:
				if (i->op == OP_RFWO) windowstart &= ~(1 << windowbase);
				else windowstart |= 1 << windowbase;
				ps &= ~PS_EXCM;
				windowbase = (ps >> 8) & 15;
				next = epc1;
				jump = true;
				updateWindow();
				break;
			
			case OP_QUEUE_READY: REG(i->t) = bus->xtensaInputReady(); break;
			case OP_QUEUE_POP:
				if (!bus->xtensaInputReady()) return executed;
				REG(i->t) = bus->xtensaInputPop();
				break;
			case OP_QUEUE_SPACE: REG(i->t) = bus->xtensaOutputReady(i->extra); break;
			case OP_QUEUE_PUSH: bus->xtensaOutputPush(i->extra, s); break;
			case OP_INSERT: REG(i->s) = s | (t << i->imm); break;
			
			default:
				invalid("invalid instruction", i->imm);
				return executed;
		}
		
		if (next == lend && lcount && !jump && !(ps & PS_EXCM)) {
			lcount--;
			next = lbeg;
		}
		reg_pc = next;
		executed++;
		ccount++;
		if (ccount == ccompare0) interrupts |= 1 << INT_TIMER;
	}
	return executed;
}
