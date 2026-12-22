
#include "cpu/dsp.h"

#include "common/exceptions.h"
#include "common/fileutils.h"
#include "common/logger.h"
#include "common/buffer.h"
#include "common/endian.h"

#include "emulator.h"
#include "physicalmemory.h"

#include "config.h"

#include <cstring>


static int64_t sign8(uint8_t value) {
	if (value & 0x80) {
		return (int64_t)value - 0x100;
	}
	return value;
}


void DSPMailbox::reset() {
	mail = 0;
}

uint16_t DSPMailbox::read_h() {
	return mail >> 16;
}

uint16_t DSPMailbox::read_l() {
	return mail.fetch_and(~PENDING);
}

void DSPMailbox::write_h(uint16_t value) {
	uint32_t prev = mail;
	uint32_t next;
	do {
		next = (prev & (PENDING | 0xFFFF)) | (uint32_t)(value & 0x7FFF) << 16;
	} while (!mail.compare_exchange_weak(prev, next));
}

void DSPMailbox::write_l(uint16_t value) {
	uint32_t prev = mail;
	uint32_t next;
	do {
		next = PENDING | (prev & 0x7FFF0000) | value;
	} while (!mail.compare_exchange_weak(prev, next));
}


DSPStack::DSPStack(int capacity) {
	this->capacity = capacity;
	count = 0;
}

void DSPStack::clear() {
	count = 0;
}

void DSPStack::push(uint16_t value) {
	if (count == capacity) {
		runtime_error("DSP stack overflow");
	}
	stack[count++] = value;
}

uint16_t DSPStack::peek() {
	if (count == 0) {
		runtime_error("DSP stack underflow");
	}
	return stack[count - 1];
}

uint16_t DSPStack::pop() {
	uint16_t value = peek();
	count--;
	return value;
}

uint16_t DSPStack::get(int index) {
	if (index >= count) {
		runtime_error("DSP stack invalid index");
	}
	return stack[count - index - 1];
}

bool DSPStack::empty() {
	return count == 0;
}

int DSPStack::size() {
	return count;
}


DSPInterpreter::DSPInterpreter(Emulator *emulator) :
	Processor(emulator, 4, false),
	st {8, 8, 4, 4}
{
	Buffer irom_data = FileUtils::load("files/dsp_irom.bin");
	if (irom_data.size() > sizeof(irom)) {
		runtime_error("DSP IROM is too large!");
	}
	
	Buffer drom_data = FileUtils::load("files/dsp_drom.bin");
	if (drom_data.size() > sizeof(drom)) {
		runtime_error("DSP DROM is too large!");
	}
	
	memcpy(irom, irom_data.get(), irom_data.size());
	memcpy(drom, drom_data.get(), drom_data.size());
	
	dma_logger.init(emulator->options.logFile("dspdma.txt"));
	
	init_decode_table();
	
}

void DSPInterpreter::reset() {
	memset(warned, 0, sizeof(warned));
	memset(iram, 0, sizeof(iram));
	memset(dram, 0, sizeof(dram));
	memset(ar, 0, sizeof(ar));
	memset(ix, 0, sizeof(ix));
	for (int i = 0; i < 4; i++) {
		wr[i] = 0xFFFF; // no wrapping [R: Dolphin]
	}
	
	for (int i = 0; i < 4; i++) {
		st[i].clear();
	}
	
	for (int i = 0; i < 2; i++) {
		ac[i].value = 0;
		ax[i].value = 0;
	}
	setprod(0);
	
	config = 0;
	status = 0;
	
	pc = 0x8000;
	
	irq = false;
	side_effects = false;
	
	ai_interrupt = false;
	
	mailbox_in.reset();
	mailbox_out.reset();
	
	dma_addr_main = 0;
	dma_addr_dsp = 0;
	dma_control = 0;
	
	ffd2 = 0;
	
	#if STATS
	instrs_executed = 0;
	for (int i = 0; i < 4; i++) {
		dma_transfers[i] = 0;
	}
	#endif
}

uint16_t DSPInterpreter::fetch() {
	return read_code(pc++);
}

uint16_t DSPInterpreter::read_code(uint16_t addr) {
	if (addr < 0x2000) {
		return Endian::swap16(iram[addr]);
	}
	
	if (0x8000 <= addr && addr < 0x9000) {
		return Endian::swap16(irom[addr - 0x8000]);
	}
	
	runtime_error("DSP invalid instruction address: 0x%X", addr);
	return 0;
}

uint16_t DSPInterpreter::read(uint16_t addr) {
	#if WATCHPOINTS
	checkWatchpoints(false, false, addr, 1);
	#endif
	
	if (addr < 0x3000) return Endian::swap16(dram[addr]);
	if (addr < 0x3800) return Endian::swap16(drom[addr - 0x3000]);
	
	if (addr == DSCR) return dma_control;
	if (addr == DSBL) return 0;
	
	if (addr == FFD2) return ffd2;
	
	if (addr == DMBH) return mailbox_out.read_h();
	if (addr == CMBH) return mailbox_in.read_h();
	if (addr == CMBL) {
		side_effects = true;
		return mailbox_in.read_l();
	}
	
	if (!warned[0][addr]) {
		warned[0][addr] = true;
		Logger::warning("Unknown DSP read at 0x%X: 0x%X (logged once)", pc, addr);
	}
	return 0;
}

void DSPInterpreter::write(uint16_t addr, uint16_t value) {
	#if WATCHPOINTS
	checkWatchpoints(true, false, addr, 1);
	#endif
	
	side_effects = true;
	
	if (addr < 0x3000) dram[addr] = Endian::swap16(value);
	
	else if (addr == DMA_ADDR_MAIN_H) {}
	else if (addr == AI_DRC_START_H || addr == AI_DRC_START_L ||
		addr == AI_DRC_START_HIGH || addr == AI_DRC_CONTROL ||
		addr == AI_TV_START_H || addr == AI_TV_START_L ||
		addr == AI_TV_START_HIGH || addr == AI_TV_CONTROL) {
		emulator->hardware.dsp.dsp_write(addr, value);
	}
	
	else if (addr == DSCR) dma_control = value;
	else if (addr == DSBL) {
		if (value & 1) {
			runtime_error("DSP DMA length is not aligned");
		}

		void *ptr = dma_ptr(dma_addr_dsp, value / 2, dma_control & 2);
		if (!ptr) {
			runtime_error("DSP DMA address out of range");
		}
		
		if (dma_control & 1) {
			physmem->write(dma_addr_main, ptr, value);
		}
		else {
			physmem->read(dma_addr_main, ptr, value);
		}
		
		#if DSPDMA
		std::string name1 = "CPU";
		std::string name2 = dma_control & 2 ? "IRAM" : "DRAM";
		
		std::string addr1 = StringUtils::format("%08X", dma_addr_main);
		std::string addr2 = StringUtils::format("%04X", dma_addr_dsp);
		
		if (dma_control & 1) {
			std::swap(name1, name2);
			std::swap(addr1, addr2);
		}
		
		std::string message = StringUtils::format(
			"%04X: %s -> %s, %s -> %s (%i bytes)\n",
			pc, name1, name2, addr1, addr2, value
		);
		dma_logger.write(message);
		#endif
		
		#if WATCHPOINTS
		if (!(dma_control & 2)) {
			checkWatchpoints(!(dma_control & 1), false, dma_addr_dsp, value / 2);
		}
		#endif
		
		#if STATS
		dma_transfers[dma_control & 3]++;
		#endif
	}
	else if (addr == DSPA) dma_addr_dsp = value;
	else if (addr == DSMAH) {
		value &= 0x7FFF;
		dma_addr_main &= 0xFFFF;
		dma_addr_main |= value << 16;
	}
	else if (addr == DSMAL) {
		dma_addr_main &= ~0xFFFF;
		dma_addr_main |= value;
	}
	
	else if (addr == FFD2) ffd2 = value;
	
	else if (addr == DIRQ) irq = value & 1;
	
	else if (addr == DMBH) mailbox_out.write_h(value);
	else if (addr == DMBL) mailbox_out.write_l(value);
	
	else if (!warned[1][addr]) {
		warned[1][addr] = true;
		Logger::warning("Unknown DSP write at 0x%X: 0x%X (0x%04X, logged once)", pc, addr, value);
	}
}

void *DSPInterpreter::dma_ptr(uint16_t addr, uint16_t length, bool code) {
	if (code) {
		if (addr < 0x2000 && length <= 0x2000 - addr) {
			return iram + addr;
		}
	}
	else {
		if (addr < 0x3000 && length <= 0x3000 - addr) {
			return dram + addr;
		}
	}
	return nullptr;
}

uint16_t DSPInterpreter::readreg(int reg) {
	if (AR0 <= reg && reg <= AR3) return ar[reg - AR0];
	if (IX0 <= reg && reg <= IX3) return ix[reg - IX0];
	if (WR0 <= reg && reg <= WR3) return wr[reg - WR0];
	if (ST0 <= reg && reg <= ST3) return st[reg - ST0].pop();
	
	if (reg == AX0L) return ax[0].l;
	if (reg == AX1L) return ax[1].l;
	if (reg == AX0H) return ax[0].h;
	if (reg == AX1H) return ax[1].h;
	
	if (reg == AC0L) return ac[0].l;
	if (reg == AC1L) return ac[1].l;
	if (reg == AC0M) return acm_saturated(ac[0]);
	if (reg == AC1M) return acm_saturated(ac[1]);
	if (reg == AC0H) return ac[0].h;
	if (reg == AC1H) return ac[1].h;
	
	if (reg == CONFIG) return config;
	if (reg == SR) return status;
	
	if (reg == PRODL) return prod.l;
	if (reg == PRODM1) return prod.m;
	if (reg == PRODH) return prod.h;
	if (reg == PRODM2) return prod.m2;
	
	return 0;
}

void DSPInterpreter::writereg(int reg, uint16_t value) {
	if (AR0 <= reg && reg <= AR3) ar[reg - AR0] = value;
	else if (IX0 <= reg && reg <= IX3) ix[reg - IX0] = value;
	else if (WR0 <= reg && reg <= WR3) wr[reg - WR0] = value;
	
	else if (reg == PRODL) prod.l = value;
	else if (reg == PRODM1) prod.m = value;
	else if (reg == PRODH) prod.h = value & 0xFF;
	else if (reg == PRODM2) prod.m2 = value;
	else if (ST0 <= reg && reg <= ST3) st[reg - ST0].push(value);
	
	else if (reg == CONFIG) config = value;
	else if (reg == SR) status = value;
	
	else if (reg == AX0L || reg == AX1L) ax[reg - AX0L].l = value;
	else if (reg == AX0H || reg == AX1H) ax[reg - AX0H].h = value;
	
	else if (reg == AC0L || reg == AC1L) ac[reg - AC0L].l = value;
	else if (reg == AC0H || reg == AC1H) ac[reg - AC0H].h = value;
	else if (reg == AC0M || reg == AC1M) {
		ac[reg - AC0M].m = value;
		if (status.get(SXM)) {
			ac[reg - AC0M].h = value & 0x8000 ? 0xFF : 0;
			ac[reg - AC0M].l = 0;
		}
	}
	else if (reg == AC1L) ac[1].l = value;
	else if (reg == AC0M) ac[0].m = value;
	else if (reg == AC1M) ac[1].m = value;
	else if (reg == AC0H) ac[0].h = value;
	else if (reg == AC1H) ac[1].h = value;
	else {
		runtime_error("Unsupported DSP register: %i", reg);
	}
}

// Exception 6 (vector 0xC) is raised when the TV audio DMA starts a buffer
// [RE: the dsp_os_switch microcode writes the next buffer address of both
// channels in its handler; its 'stop' message waits until the handler
// has set bit 2 in @dspState]. [V] Which of the two channels raises it:
// the TV channel; both run with the same length in that microcode. [V] SR
// bit 10 blocks it while an exception is handled.
void DSPInterpreter::check_ai_interrupt() {
	if (ai_interrupt && !status.get(1 << 10)) {
		ai_interrupt = false;
		trigger_exception(6);
	}
}

void DSPInterpreter::trigger_exception(int type) {
	writereg(ST0, pc);
	writereg(ST1, status);
	status.set(1 << 10, true);
	pc = type * 2;
}

const DSPInterpreter::Encoding DSPInterpreter::encodings[] = {
	{0xFFFF, 0x0000, &DSPInterpreter::nop},
	{0xFFFC, 0x0004, &DSPInterpreter::dar},
	{0xFFFC, 0x0008, &DSPInterpreter::iar},
	{0xFFFC, 0x000C, &DSPInterpreter::subarn},
	{0xFFF0, 0x0010, &DSPInterpreter::addarn},
	{0xFFE0, 0x0040, &DSPInterpreter::loop},
	{0xFFE0, 0x0060, &DSPInterpreter::bloop},
	{0xFFE0, 0x0080, &DSPInterpreter::lri},
	{0xFFE0, 0x00C0, &DSPInterpreter::lr},
	{0xFFE0, 0x00E0, &DSPInterpreter::sr},
	{0xFEFF, 0x0200, &DSPInterpreter::addi},
	{0xFEFC, 0x0210, &DSPInterpreter::ilrr},
	{0xFEFC, 0x0214, &DSPInterpreter::ilrrd},
	{0xFEFC, 0x0218, &DSPInterpreter::ilrri},
	{0xFEFC, 0x021C, &DSPInterpreter::ilrrn},
	{0xFEFF, 0x0220, &DSPInterpreter::xori},
	{0xFEFF, 0x0280, &DSPInterpreter::cmpi},
	{0xFEFF, 0x0240, &DSPInterpreter::andi},
	{0xFEFF, 0x0260, &DSPInterpreter::ori},
	{0xFFF0, 0x0290, &DSPInterpreter::jcc},
	{0xFEFF, 0x02A0, &DSPInterpreter::andf},
	{0xFFF0, 0x02B0, &DSPInterpreter::call},
	{0xFEFF, 0x02C0, &DSPInterpreter::andcf},
	{0xFFF0, 0x02D0, &DSPInterpreter::ret},
	{0xFFF0, 0x02F0, &DSPInterpreter::rti},
	{0xFE00, 0x0400, &DSPInterpreter::addis},
	{0xFE00, 0x0600, &DSPInterpreter::cmpis},
	{0xF800, 0x0800, &DSPInterpreter::lris},
	{0xFF00, 0x1000, &DSPInterpreter::loopi},
	{0xFF00, 0x1100, &DSPInterpreter::bloopi},
	{0xFFF8, 0x1200, &DSPInterpreter::sbset},
	{0xFFF8, 0x1300, &DSPInterpreter::sbclr},
	{0xFEC0, 0x1400, &DSPInterpreter::lsl},
	{0xFEC0, 0x1440, &DSPInterpreter::lsr},
	{0xFEC0, 0x1480, &DSPInterpreter::asl},
	{0xFEC0, 0x14C0, &DSPInterpreter::asr},
	{0xFF00, 0x1600, &DSPInterpreter::si},
	{0xFF10, 0x1700, &DSPInterpreter::jmpr},
	{0xFF10, 0x1710, &DSPInterpreter::callr},
	{0xFF80, 0x1800, &DSPInterpreter::lrr},
	{0xFF80, 0x1880, &DSPInterpreter::lrrd},
	{0xFF80, 0x1900, &DSPInterpreter::lrri},
	{0xFF80, 0x1980, &DSPInterpreter::lrrn},
	{0xFF80, 0x1A00, &DSPInterpreter::srr},
	{0xFF80, 0x1A80, &DSPInterpreter::srrd},
	{0xFF80, 0x1B00, &DSPInterpreter::srri},
	{0xFF80, 0x1B80, &DSPInterpreter::srrn},
	{0xFC00, 0x1C00, &DSPInterpreter::mrr},
	{0xF800, 0x2000, &DSPInterpreter::lrs},
	{0xF800, 0x2800, &DSPInterpreter::srs},
	{0xFC80, 0x3000, &DSPInterpreter::xorr},
	{0xFE80, 0x3080, &DSPInterpreter::xorc},
	{0xFE80, 0x3280, &DSPInterpreter::not_},
	{0xFC80, 0x3400, &DSPInterpreter::andr},
	{0xFC80, 0x3800, &DSPInterpreter::orr},
	{0xFE80, 0x3C00, &DSPInterpreter::andc},
	{0xFE80, 0x3E00, &DSPInterpreter::orc},
	{0xF800, 0x4000, &DSPInterpreter::addr},
	{0xFC00, 0x4800, &DSPInterpreter::addax},
	{0xFE00, 0x4C00, &DSPInterpreter::add},
	{0xFE00, 0x4E00, &DSPInterpreter::addp},
	{0xF800, 0x5000, &DSPInterpreter::subr},
	{0xFC00, 0x5800, &DSPInterpreter::subax},
	{0xFE00, 0x5C00, &DSPInterpreter::sub},
	{0xFE00, 0x5E00, &DSPInterpreter::subp},
	{0xF800, 0x6000, &DSPInterpreter::movr},
	{0xFC00, 0x6800, &DSPInterpreter::movax},
	{0xFE00, 0x6C00, &DSPInterpreter::mov},
	{0xFE00, 0x6E00, &DSPInterpreter::movp},
	{0xFC00, 0x7000, &DSPInterpreter::addaxl},
	{0xFE00, 0x7400, &DSPInterpreter::incm},
	{0xFE00, 0x7600, &DSPInterpreter::inc},
	{0xFE00, 0x7800, &DSPInterpreter::decm},
	{0xFE00, 0x7A00, &DSPInterpreter::dec},
	{0xFE00, 0x7C00, &DSPInterpreter::neg},
	{0xFE00, 0x7E00, &DSPInterpreter::movnp},
	{0xF700, 0x8000, &DSPInterpreter::nx},
	{0xF700, 0x8100, &DSPInterpreter::clr},
	{0xFF00, 0x8200, &DSPInterpreter::cmp},
	{0xFF00, 0x8300, &DSPInterpreter::mulaxh},
	{0xFF00, 0x8400, &DSPInterpreter::clrp},
	{0xFF00, 0x8500, &DSPInterpreter::tstprod},
	{0xFE00, 0x8600, &DSPInterpreter::tstaxh},
	{0xFE00, 0x8A00, &DSPInterpreter::setam},
	{0xFE00, 0x8C00, &DSPInterpreter::setsu},
	{0xFE00, 0x8E00, &DSPInterpreter::sxm},
	{0xF700, 0x9000, &DSPInterpreter::mul},
	{0xF700, 0x9100, &DSPInterpreter::asr16},
	{0xF600, 0x9200, &DSPInterpreter::mulmvz},
	{0xF600, 0x9400, &DSPInterpreter::mulac},
	{0xF600, 0x9600, &DSPInterpreter::mulmv},
	{0xE700, 0xA000, &DSPInterpreter::mulx},
	{0xF700, 0xA100, &DSPInterpreter::abs},
	{0xF700, 0xB100, &DSPInterpreter::tst},
	{0xE600, 0xA200, &DSPInterpreter::mulxmvz},
	{0xE600, 0xA400, &DSPInterpreter::mulxac},
	{0xE600, 0xA600, &DSPInterpreter::mulxmv},
	{0xE700, 0xC000, &DSPInterpreter::mulc},
	{0xE700, 0xC100, &DSPInterpreter::cmpaxh},
	{0xE600, 0xC200, &DSPInterpreter::mulcmvz},
	{0xE600, 0xC400, &DSPInterpreter::mulcac},
	{0xE600, 0xC600, &DSPInterpreter::mulcmv},
	{0xFC00, 0xE000, &DSPInterpreter::maddx},
	{0xFC00, 0xE400, &DSPInterpreter::msubx},
	{0xFC00, 0xE800, &DSPInterpreter::maddc},
	{0xFC00, 0xEC00, &DSPInterpreter::msubc},
	{0xFE00, 0xF000, &DSPInterpreter::lsl16},
	{0xFE00, 0xF200, &DSPInterpreter::madd},
	{0xFE00, 0xF400, &DSPInterpreter::lsr16},
	{0xFE00, 0xF600, &DSPInterpreter::msub},
	{0xFC00, 0xF800, &DSPInterpreter::addpaxz},
	{0xFE00, 0xFC00, &DSPInterpreter::clrl},
	{0xFE00, 0xFE00, &DSPInterpreter::movpz},
};

// The handler of every instruction word: the first encoding that matches
void DSPInterpreter::init_decode_table() {
	const int count = sizeof(encodings) / sizeof(encodings[0]);
	static_assert(count <= INVALID_INSTR, "Too many DSP encodings");
	
	for (int instr = 0; instr < 0x10000; instr++) {
		decode_table[instr] = INVALID_INSTR;
		for (int i = 0; i < count; i++) {
			if ((instr & encodings[i].mask) == encodings[i].value) {
				decode_table[instr] = i;
				break;
			}
		}
		
		// The extended opcodes that call snapreg (see doext): mv, s, sn, ls, sl
		int ext = instr & (instr < 0x4000 ? 0x7F : 0xFF);
		snapshot_table[instr] = instr >= 0x3000 && (
			(ext & 0xF0) == 0x10 || (ext & 0xE0) == 0x20 || (ext & 0xC0) == 0x80
		);
	}
}

void DSPInterpreter::save_registers(Registers *regs) {
	memcpy(regs->ar, ar, sizeof(ar));
	memcpy(regs->ix, ix, sizeof(ix));
	memcpy(regs->wr, wr, sizeof(wr));
	memcpy(regs->st, st, sizeof(st));
	memcpy(regs->ac, ac, sizeof(ac));
	memcpy(regs->ax, ax, sizeof(ax));
	memcpy(regs->prod, &prod, sizeof(prod));
	regs->config = config;
	regs->status = status;
}

bool DSPInterpreter::same_registers(const Registers &regs) {
	return regs.status == status && regs.config == config &&
		!memcmp(regs.ac, ac, sizeof(ac)) && !memcmp(regs.ax, ax, sizeof(ax)) &&
		!memcmp(regs.ar, ar, sizeof(ar)) && !memcmp(regs.ix, ix, sizeof(ix)) &&
		!memcmp(regs.wr, wr, sizeof(wr)) && !memcmp(regs.st, st, sizeof(st)) &&
		!memcmp(regs.prod, &prod, sizeof(prod));
}

// While it has no work the microcode polls the mailbox or a flag in DRAM in a
// loop of a few instructions. When such a loop comes back to its start with
// the same registers and without a side effect, every further iteration does
// the same: DRAM and ai_interrupt only change on this thread, a mail that a
// PPC core sends in the meantime is seen by the next call, one clock tick
// later at most. So only the count of the remaining iterations is taken off.
void DSPInterpreter::run(int steps) {
	bool detect = true;
	#if BREAKPOINTS
	if (!breakpoints.empty()) detect = false;
	#endif
	#if WATCHPOINTS
	if (!watchpoints[false][false].empty()) detect = false;
	#endif
	
	Registers start;
	int start_pc = -1;
	int start_steps = 0;
	#if DSP_IDLE_CHECK
	uint16_t mail_in = 0, mail_out = 0;
	#endif
	
	while (steps > 0) {
		if (!isEnabled() || isPaused()) return;
		
		uint16_t prev = pc;
		execute();
		steps--;
		
		if (!detect || pc > prev || prev - pc >= IDLE_LOOP_WORDS) continue;
		
		if (pc == start_pc && !side_effects && same_registers(start)) {
			int length = start_steps - steps;
			int skipped = steps - steps % length;
			#if DSP_IDLE_CHECK
			// The PPC threads may send or take a mail since the start of the loop
			bool mail = false;
			for (int i = 0; i < skipped; i++) {
				mail |= mailbox_in.read_h() != mail_in || mailbox_out.read_h() != mail_out;
				execute();
				mail |= mailbox_in.read_h() != mail_in || mailbox_out.read_h() != mail_out;
			}
			if (mail) {}
			else if (pc != start_pc || side_effects || !same_registers(start)) {
				Logger::warning("DSP idle loop at 0x%X is not idle", start_pc);
			}
			#elif STATS
			instrs_executed += skipped;
			#endif
			steps -= skipped;
			detect = false;
			continue;
		}
		
		#if DSP_IDLE_CHECK
		mail_in = mailbox_in.read_h();
		mail_out = mailbox_out.read_h();
		#endif
		save_registers(&start);
		start_pc = pc;
		start_steps = steps;
		side_effects = false;
	}
}

void DSPInterpreter::step() {
	execute();
}

// One instruction. Not JIT_ABI: with that calling convention the Windows
// build saves ten XMM registers at every call.
void DSPInterpreter::execute() {
	check_ai_interrupt();
	
	uint16_t prev = this->pc;
	
	uint16_t instr = fetch();
	
	if (snapshot_table[instr]) {
		ext_ac[0] = ac[0];
		ext_ac[1] = ac[1];
		ext_ax[0] = ax[0];
		ext_ax[1] = ax[1];
	}
	
	uint8_t index = decode_table[instr];
	if (index == INVALID_INSTR) {
		runtime_error("Unknown DSP instruction at 0x%X: 0x%04X", pc - 1, instr);
	}
	(this->*encodings[index].handler)(instr);
	
	if (!st[2].empty() && st[2].peek() == prev) {
		uint16_t counter = st[3].pop() - 1;
		if (counter == 0) {
			st[0].pop();
			st[2].pop();
		}
		else {
			st[3].push(counter);
			pc = st[0].peek();
		}
	}
	
	#if STATS
	instrs_executed++;
	#endif
	
	#if BREAKPOINTS
	checkBreakpoints(pc);
	#endif
}

void DSPInterpreter::skip() {
	uint16_t instr = fetch();
	if ((instr & 0xFFE0) == 0x0060) pc++; // bloop
	else if ((instr & 0xFFE0) == 0x0080) pc++; // lri
	else if ((instr & 0xFFE0) == 0x00C0) pc++; // lr
	else if ((instr & 0xFFE0) == 0x00E0) pc++; // sr
	else if ((instr & 0xFEFF) == 0x0240) pc++; // andi
	else if ((instr & 0xFEFF) == 0x0260) pc++; // ori
	else if ((instr & 0xFFF0) == 0x0290) pc++; // jcc
	else if ((instr & 0xFEFF) == 0x02A0) pc++; // andf
	else if ((instr & 0xFEFF) == 0x0200) pc++; // addi
	else if ((instr & 0xFEFF) == 0x0220) pc++; // xori
	else if ((instr & 0xFEFF) == 0x0280) pc++; // cmpi
	else if ((instr & 0xFFF0) == 0x02B0) pc++; // call
	else if ((instr & 0xFEFF) == 0x02C0) pc++; // andcf
	else if ((instr & 0xFF00) == 0x1100) pc++; // bloopi
	else if ((instr & 0xFF00) == 0x1600) pc++; // si
}

bool DSPInterpreter::checkcond(int cond) {
	if (cond == 0) return status.get(O) == status.get(S);
	if (cond == 1) return status.get(O) != status.get(S);
	if (cond == 2) return status.get(O) == status.get(S) && !status.get(Z);
	if (cond == 3) return status.get(O) != status.get(S) || status.get(Z);
	if (cond == 4) return !status.get(Z);
	if (cond == 5) return status.get(Z);
	if (cond == 6) return !status.get(C);
	if (cond == 7) return status.get(C);
	if (cond == 8) return !status.get(AS);
	if (cond == 9) return status.get(AS);
	if (cond == 10) return (status.get(AS) || !status.get(TB)) && !status.get(Z);
	if (cond == 11) return (!status.get(AS) && status.get(TB)) || status.get(Z);
	if (cond == 14) return status.get(O);
	if (cond == 12) return !status.get(LZ);
	if (cond == 13) return status.get(LZ);
	if (cond == 15) return true;
	
	runtime_error("Unsupported DSP condition: %i", cond);
	return false;
}

// Z, S, AS (does not fit into 32 bits) and TB (top two bits of the 32 bit
// value equal) of a 40 bit result [R: Dolphin DSP interpreter]
void DSPInterpreter::updateflags(uint64_t value) {
	int64_t v = (int64_t)(value << 24) >> 24;
	status.set(Z, v == 0);
	status.set(S, v < 0);
	status.set(AS, v != (int32_t)v);
	uint32_t top = ((uint32_t)v) >> 30;
	status.set(TB, top == 0 || top == 3);
}

uint64_t DSPInterpreter::add_with_flags(uint64_t v1, uint64_t v2) {
	v1 &= 0xFFFFFFFFFF;
	v2 &= 0xFFFFFFFFFF;
	
	uint64_t result = v1 + v2;
	bool s1 = v1 >> 39;
	bool s2 = v2 >> 39;
	bool s3 = (result >> 39) & 1;
	status.set(C, result >> 40);
	status.set(O, s1 == s2 && s1 != s3);
	
	result &= 0xFFFFFFFFFF;
	
	updateflags(result);
	return result;
}

// Address register step with the wrap register (circular buffers)
// [R: Dolphin DSP interpreter, dsp_increase_addr_reg]
uint16_t DSPInterpreter::nextaddr(int reg, int16_t step) {
	uint32_t a = ar[reg];
	uint32_t w = wr[reg];
	uint32_t s = (uint32_t)(int32_t)step;
	uint32_t mask = (w | 1) << 1;
	uint32_t result = a + s;
	uint32_t carries = (result ^ a ^ s) & mask;
	if (step >= 0) {
		if (carries > w) {
			result -= w + 1;
		}
	}
	else {
		if ((((result + w + 1) ^ result) & carries) <= w) {
			result += w + 1;
		}
	}
	return result;
}

// $acX.m as instructions read it: with SXM (40 bit mode) set, an
// accumulator that does not fit into 32 bits reads as 0x7FFF or 0x8000
// [R: Dolphin DSP interpreter]
uint16_t DSPInterpreter::acm_saturated(const Acc40 &acc) {
	if (status.get(SXM)) {
		int64_t value = (int64_t)(acc.value << 24) >> 24;
		if (value != (int32_t)value) {
			return value > 0 ? 0x7FFF : 0x8000;
		}
	}
	return acc.m;
}

// Registers 0x18-0x1F as they were when the current instruction started
uint16_t DSPInterpreter::snapreg(int reg) {
	if (reg == AX0L) return ext_ax[0].l;
	if (reg == AX1L) return ext_ax[1].l;
	if (reg == AX0H) return ext_ax[0].h;
	if (reg == AX1H) return ext_ax[1].h;
	if (reg == AC0L) return ext_ac[0].l;
	if (reg == AC1L) return ext_ac[1].l;
	if (reg == AC0M) return acm_saturated(ext_ac[0]);
	return acm_saturated(ext_ac[1]);
}

// Extended opcode in the low 8 (7 for 0x3xxx) bits of an instruction. It
// runs in parallel to the main instruction: it reads the registers as they
// were before the main instruction, and its register writes come after the
// ones of the main instruction [R: Dolphin DSP interpreter, GameCube DSP
// manual]. That is why it runs after the main instruction here, with
// stores taken from the registers saved in step().
void DSPInterpreter::doext(uint16_t instr) {
	uint8_t ext = instr & 0xFF;
	if ((ext & 0xFC) == 0x00) {} // nop
	else if ((ext & 0xFC) == 0x04) { // dr
		ar[ext & 3] = nextaddr(ext & 3, -1);
	}
	else if ((ext & 0xFC) == 0x08) { // ir
		ar[ext & 3] = nextaddr(ext & 3, 1);
	}
	else if ((ext & 0xFC) == 0x0C) { // nr
		ar[ext & 3] = nextaddr(ext & 3, ix[ext & 3]);
	}
	else if ((ext & 0xF0) == 0x10) { // mv
		writereg(AX0L + ((ext >> 2) & 3), snapreg(AC0L + (ext & 3)));
	}
	else if ((ext & 0xE0) == 0x20) { // s, sn
		int d = ext & 3;
		write(ar[d], snapreg(AC0L + ((ext >> 3) & 3)));
		ar[d] = nextaddr(d, ext & 4 ? ix[d] : 1);
	}
	else if ((ext & 0xC0) == 0x40) { // l, ln
		int s = ext & 3;
		writereg(AX0L + ((ext >> 3) & 7), read(ar[s]));
		ar[s] = nextaddr(s, ext & 4 ? ix[s] : 1);
	}
	else if ((ext & 0xC0) == 0x80) { // ls, sl and their n/m variants
		int d = (ext >> 4) & 3;
		int s = ext & 1;
		int kind = (ext >> 1) & 7;
		bool n = kind == 2 || kind == 3 || kind == 4 || kind == 5;
		bool m = kind >= 4;
		if (ext & 2) { // sl
			write(ar[0], snapreg(AC0M + s));
			writereg(AX0L + d, read(ar[3]));
		}
		else { // ls
			writereg(AX0L + d, read(ar[0]));
			write(ar[3], snapreg(AC0M + s));
		}
		ar[0] = nextaddr(0, n ? ix[0] : 1);
		ar[3] = nextaddr(3, m ? ix[3] : 1);
	}
	else { // ld, ldax and their n/m variants
		int d = (ext >> 5) & 1;
		int r = (ext >> 4) & 1;
		int s = ext & 3;
		bool n = ext & 4;
		bool m = ext & 8;
		// [R: Dolphin] if both addresses are in the same 1 KB area, the
		// second load returns the word of the first address
		int src = s == 3 ? d : s;
		uint16_t addr1 = ar[src];
		uint16_t addr2 = (addr1 >> 10) == (ar[3] >> 10) ? addr1 : ar[3];
		uint16_t value1 = read(addr1);
		uint16_t value2 = read(addr2);
		if (s == 3) { // ldax
			writereg(AX0H + r, value1);
			writereg(AX0L + r, value2);
		}
		else { // ld
			writereg(AX0L + d * 2, value1);
			writereg(AX1L + r * 2, value2);
		}
		ar[src] = nextaddr(src, n ? ix[src] : 1);
		ar[3] = nextaddr(3, m ? ix[3] : 1);
	}
}

// Accumulators, AX registers and the product as signed values
// [R: Dolphin DSP interpreter]
int64_t DSPInterpreter::getacc(int r) {
	return (int64_t)(ac[r].value << 24) >> 24;
}

void DSPInterpreter::setacc(int r, int64_t value) {
	ac[r].value = (uint64_t)value & 0xFFFFFFFFFF;
}

int64_t DSPInterpreter::getax(int r) {
	return (int32_t)ax[r].value;
}

int64_t DSPInterpreter::getprod() {
	int64_t value = (int8_t)prod.h;
	value <<= 32;
	int64_t low = (int64_t)prod.m + prod.m2;
	value += (low << 16) | prod.l;
	return (int64_t)((uint64_t)value << 24) >> 24;
}

void DSPInterpreter::setprod(int64_t value) {
	prod.l = value;
	prod.m = value >> 16;
	prod.h = (value >> 32) & 0xFF;
	prod.m2 = 0;
}

int64_t DSPInterpreter::roundprod() {
	int64_t value = getprod();
	if (value & 0x10000) value = (value + 0x8000) & ~0xFFFF;
	else value = (value + 0x7FFF) & ~0xFFFF;
	return value;
}

// sign: 0 signed, 1 unsigned with SU, 2 unsigned a * signed b with SU;
// the product is doubled unless AM is set [R: Dolphin DSP interpreter]
int64_t DSPInterpreter::multiply(uint16_t a, uint16_t b, int sign) {
	int64_t result;
	if (sign == 1 && status.get(SU)) result = (int64_t)a * b;
	else if (sign == 2 && status.get(SU)) result = (int64_t)a * (int16_t)b;
	else result = (int64_t)(int16_t)a * (int16_t)b;
	if (!status.get(AM)) result <<= 1;
	return result;
}

// mulx and its variants: $ax0.l/h (s) times $ax1.l/h (t)
int64_t DSPInterpreter::multiplyx(int s, int t) {
	uint16_t v1 = s ? ax[0].h : ax[0].l;
	uint16_t v2 = t ? ax[1].h : ax[1].l;
	if (!s && !t) return multiply(v1, v2, 1);
	if (!s && t) return multiply(v1, v2, 2);
	if (s && !t) return multiply(v2, v1, 2);
	return multiply(v1, v2, 0);
}

void DSPInterpreter::flags64(int64_t value, bool carry, bool overflow) {
	status.set(C, carry);
	status.set(O, overflow);
	if (overflow) status.set(OS, true);
	updateflags((uint64_t)value);
}

void DSPInterpreter::flags16(int16_t value) {
	status.set(C, false);
	status.set(O, false);
	status.set(Z, value == 0);
	status.set(S, value < 0);
	status.set(AS, false);
	uint16_t top = (uint16_t)value >> 14;
	status.set(TB, top == 0 || top == 3);
}

void DSPInterpreter::addacc(int d, int64_t value) {
	ac[d].value = add_with_flags(ac[d].value, (uint64_t)value);
}

void DSPInterpreter::subacc(int d, int64_t value) {
	ac[d].value = add_with_flags(ac[d].value, (uint64_t)-value);
}

void DSPInterpreter::add(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].value = add_with_flags(ac[d].value, ac[1 - d].value);
	doext(instr & 0xFF);
}

void DSPInterpreter::addax(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 1;
	ac[d].value = add_with_flags(ac[d].value, (uint64_t)getax(s));
	doext(instr & 0xFF);
}

void DSPInterpreter::addis(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].value = add_with_flags(ac[d].value, sign8(instr & 0xFF) << 16);
}

void DSPInterpreter::addr(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 3;
	ac[d].value = add_with_flags(ac[d].value, readreg(24 + s) << 16);
	doext(instr & 0xFF);
}

void DSPInterpreter::andcf(uint16_t instr) {
	uint16_t mask = fetch();
	uint16_t result = ac[(instr >> 8) & 1].m & mask;
	status.set(LZ, result == mask);
}

void DSPInterpreter::andf(uint16_t instr) {
	uint16_t mask = fetch();
	uint16_t result = ac[(instr >> 8) & 1].m & mask;
	status.set(LZ, result == 0);
}

void DSPInterpreter::andi(uint16_t instr) {
	int r = (instr >> 8) & 1;
	ac[r].m &= fetch();
	updateflags(ac[r].value);
}

void DSPInterpreter::andr(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 1;
	ac[d].m &= ax[s].h;
	updateflags(ac[d].value);
	doext(instr & 0x7F);
}

void DSPInterpreter::bloop(uint16_t instr) {
	uint16_t count = readreg(instr & 0x1F);
	uint16_t end = fetch();
	if (count) {
		writereg(ST0, pc);
		writereg(ST2, end);
		writereg(ST3, count);
	}
	else {
		pc = end;
		skip();
	}
}

void DSPInterpreter::bloopi(uint16_t instr) {
	uint16_t count = instr & 0xFF;
	uint16_t end = fetch();
	if (count) {
		writereg(ST0, pc);
		writereg(ST2, end);
		writereg(ST3, count);
	}
	else {
		pc = end;
		skip();
	}
}

void DSPInterpreter::call(uint16_t instr) {
	uint16_t target = fetch();
	if (checkcond(instr & 0xF)) {
		writereg(ST0, pc);
		pc = target;
	}
}

void DSPInterpreter::callr(uint16_t instr) {
	if (checkcond(instr & 0xF)) {
		uint16_t target = readreg((instr >> 5) & 7);
		writereg(ST0, pc);
		pc = target;
	}
}

void DSPInterpreter::clr(uint16_t instr) {
	ac[(instr >> 11) & 1].value = 0;
	updateflags(0);
	doext(instr & 0xFF);
}

void DSPInterpreter::cmp(uint16_t instr) {
	add_with_flags(ac[0].value, -ac[1].value);
	doext(instr & 0xFF);
}

void DSPInterpreter::iar(uint16_t instr) {
	ar[instr & 3] = nextaddr(instr & 3, 1);
}

void DSPInterpreter::ilrr(uint16_t instr) {
	ac[(instr >> 8) & 1].m = read_code(ar[instr & 3]);
}

void DSPInterpreter::ilrri(uint16_t instr) {
	int s = instr & 3;
	ac[(instr >> 8) & 1].m = read_code(ar[s]);
	ar[s] = nextaddr(s, 1);
}

void DSPInterpreter::inc(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].value = add_with_flags(ac[d].value, 1);
	doext(instr & 0xFF);
}

void DSPInterpreter::incm(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].value = add_with_flags(ac[d].value, 1 << 16);
	doext(instr & 0xFF);
}

void DSPInterpreter::jcc(uint16_t instr) {
	uint16_t target = fetch();
	if (checkcond(instr & 0xF)) {
		pc = target;
	}
}

void DSPInterpreter::jmpr(uint16_t instr) {
	if (checkcond(instr & 0xF)) {
		pc = readreg((instr >> 5) & 7);
	}
}

void DSPInterpreter::loop(uint16_t instr) {
	uint16_t count = readreg(instr & 0x1F);
	if (count) {
		writereg(ST0, pc);
		writereg(ST2, pc);
		writereg(ST3, count);
	}
	else {
		skip();
	}
}

void DSPInterpreter::loopi(uint16_t instr) {
	uint16_t count = instr & 0xFF;
	if (count) {
		writereg(ST0, pc);
		writereg(ST2, pc);
		writereg(ST3, count);
	}
	else {
		skip();
	}
}

void DSPInterpreter::lr(uint16_t instr) {
	writereg(instr & 0x1F, read(fetch()));
}

void DSPInterpreter::lri(uint16_t instr) {
	writereg(instr & 0x1F, fetch());
}

void DSPInterpreter::lris(uint16_t instr) {
	writereg(24 + ((instr >> 8) & 7), sign8(instr & 0xFF));
}

void DSPInterpreter::lrr(uint16_t instr) {
	writereg(instr & 0x1F, read(ar[(instr >> 5) & 3]));
}

void DSPInterpreter::lrri(uint16_t instr) {
	int s = (instr >> 5) & 3;
	writereg(instr & 0x1F, read(ar[s]));
	ar[s] = nextaddr(s, 1);
}

void DSPInterpreter::lrrn(uint16_t instr) {
	int s = (instr >> 5) & 3;
	writereg(instr & 0x1F, read(ar[s]));
	ar[s] = nextaddr(s, ix[s]);
}

void DSPInterpreter::lrs(uint16_t instr) {
	writereg(24 + ((instr >> 8) & 7), read(sign8(instr & 0xFF)));
}

void DSPInterpreter::lsl(uint16_t instr) {
	int r = (instr >> 8) & 1;
	ac[r].value <<= instr & 0x3F;
	ac[r].value &= 0xFFFFFFFFFF;
	updateflags(ac[r].value);
}

void DSPInterpreter::lsr(uint16_t instr) {
	int r = (instr >> 8) & 1;
	ac[r].value >>= 64 - (instr & 0x3F);
	updateflags(ac[r].value);
}

void DSPInterpreter::mrr(uint16_t instr) {
	writereg((instr >> 5) & 0x1F, readreg(instr & 0x1F));
}

void DSPInterpreter::nop(uint16_t instr) {}

void DSPInterpreter::orc(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].m |= ac[1 - d].m;
	updateflags(ac[d].value);
	doext(instr & 0x7F);
}

void DSPInterpreter::ori(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].m |= fetch();
	updateflags(ac[d].value);
}

void DSPInterpreter::orr(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 1;
	ac[d].m |= ax[s].h;
	updateflags(ac[d].value);
	doext(instr & 0x7F);
}

void DSPInterpreter::ret(uint16_t instr) {
	if (checkcond(instr & 0xF)) {
		pc = readreg(ST0);
	}
}

void DSPInterpreter::rti(uint16_t instr) {
	if (checkcond(instr & 0xF)) {
		status = readreg(ST1);
		pc = readreg(ST0);
	}
}

void DSPInterpreter::sbclr(uint16_t instr) {
	status.set(1 << ((instr & 7) + 6), false);
}

void DSPInterpreter::sbset(uint16_t instr) {
	status.set(1 << ((instr & 7) + 6), true);
}

void DSPInterpreter::setam(uint16_t instr) {
	status.set(AM, (instr >> 8) & 1);
	doext(instr & 0xFF);
}

void DSPInterpreter::setsu(uint16_t instr) {
	status.set(SU, (instr >> 8) & 1);
	doext(instr & 0xFF);
}

void DSPInterpreter::si(uint16_t instr) {
	write(sign8(instr & 0xFF), fetch());
}

void DSPInterpreter::sr(uint16_t instr) {
	write(fetch(), readreg(instr & 0x1F));
}

void DSPInterpreter::srr(uint16_t instr) {
	int d = (instr >> 5) & 3;
	write(ar[d], readreg(instr & 0x1F));
}

void DSPInterpreter::srri(uint16_t instr) {
	int d = (instr >> 5) & 3;
	write(ar[d], readreg(instr & 0x1F));
	ar[d] = nextaddr(d, 1);
}

void DSPInterpreter::srrn(uint16_t instr) {
	int d = (instr >> 5) & 3;
	write(ar[d], readreg(instr & 0x1F));
	ar[d] = nextaddr(d, ix[d]);
}

void DSPInterpreter::srs(uint16_t instr) {
	write(sign8(instr & 0xFF), readreg(24 + ((instr >> 8) & 7)));
}

void DSPInterpreter::sub(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].value = add_with_flags(ac[d].value, -ac[1 - d].value);
	doext(instr & 0xFF);
}

void DSPInterpreter::subr(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 3;
	ac[d].value = add_with_flags(ac[d].value, -(readreg(24 + s) << 16));
	doext(instr & 0xFF);
}

void DSPInterpreter::sxm(uint16_t instr) {
	status.set(SXM, (instr >> 8) & 1);
	doext(instr & 0xFF);
}

void DSPInterpreter::tst(uint16_t instr) {
	updateflags(ac[(instr >> 11) & 1].value);
	doext(instr & 0xFF);
}

void DSPInterpreter::xorc(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].m ^= ac[1 - d].m;
	updateflags(ac[d].value);
	doext(instr & 0x7F);
}

void DSPInterpreter::xorr(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 1;
	ac[d].m ^= ax[s].h;
	updateflags(ac[d].value);
	doext(instr & 0x7F);
}

void DSPInterpreter::abs(uint16_t instr) {
	int d = (instr >> 11) & 1;
	int64_t value = getacc(d);
	if (value < 0) value = -value;
	setacc(d, value);
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::addaxl(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 1;
	addacc(d, ax[s].l);
	doext(instr & 0xFF);
}

void DSPInterpreter::addp(uint16_t instr) {
	int d = (instr >> 8) & 1;
	addacc(d, getprod());
	doext(instr & 0xFF);
}

void DSPInterpreter::addpaxz(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 1;
	ac[d].value = add_with_flags((uint64_t)roundprod(), (uint64_t)(getax(s) & ~0xFFFF));
	doext(instr & 0xFF);
}

void DSPInterpreter::andc(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].m &= ac[1 - d].m;
	flags16(ac[d].m);
	doext(instr & 0x7F);
}

void DSPInterpreter::asr16(uint16_t instr) {
	int d = (instr >> 11) & 1;
	setacc(d, getacc(d) >> 16);
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::clrl(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int64_t value = getacc(d);
	if (value & 0x10000) value = (value + 0x8000) & ~0xFFFF;
	else value = (value + 0x7FFF) & ~0xFFFF;
	setacc(d, value);
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::clrp(uint16_t instr) {
	prod.l = 0;
	prod.m = 0xFFF0;
	prod.h = 0xFF;
	prod.m2 = 0x10;
	doext(instr & 0xFF);
}

void DSPInterpreter::dec(uint16_t instr) {
	int d = (instr >> 8) & 1;
	subacc(d, 1);
	doext(instr & 0xFF);
}

void DSPInterpreter::decm(uint16_t instr) {
	int d = (instr >> 8) & 1;
	subacc(d, 0x10000);
	doext(instr & 0xFF);
}

void DSPInterpreter::lsl16(uint16_t instr) {
	int d = (instr >> 8) & 1;
	setacc(d, getacc(d) << 16);
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::lsr16(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].value = (ac[d].value & 0xFFFFFFFFFF) >> 16;
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::maddc(uint16_t instr) {
	int s = (instr >> 9) & 1;
	int t = (instr >> 8) & 1;
	setprod(getprod() + multiply(acm_saturated(ac[s]), ax[t].h, 0));
	doext(instr & 0xFF);
}

void DSPInterpreter::madd(uint16_t instr) {
	int s = (instr >> 8) & 1;
	setprod(getprod() + multiply(ax[s].l, ax[s].h, 0));
	doext(instr & 0xFF);
}

void DSPInterpreter::maddx(uint16_t instr) {
	int s = (instr >> 9) & 1;
	int t = (instr >> 8) & 1;
	setprod(getprod() + multiplyx(s, t));
	doext(instr & 0xFF);
}

void DSPInterpreter::mov(uint16_t instr) {
	int d = (instr >> 8) & 1;
	setacc(d, getacc(1 - d));
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::movax(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 1;
	setacc(d, getax(s));
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::movnp(uint16_t instr) {
	int d = (instr >> 8) & 1;
	setacc(d, -getprod());
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::movp(uint16_t instr) {
	int d = (instr >> 8) & 1;
	setacc(d, getprod());
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::movpz(uint16_t instr) {
	int d = (instr >> 8) & 1;
	setacc(d, roundprod());
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::movr(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 3;
	setacc(d, (int64_t)(int16_t)readreg(AX0L + s) << 16);
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::msubc(uint16_t instr) {
	int s = (instr >> 9) & 1;
	int t = (instr >> 8) & 1;
	setprod(getprod() - multiply(acm_saturated(ac[s]), ax[t].h, 0));
	doext(instr & 0xFF);
}

void DSPInterpreter::msub(uint16_t instr) {
	int s = (instr >> 8) & 1;
	setprod(getprod() - multiply(ax[s].l, ax[s].h, 0));
	doext(instr & 0xFF);
}

void DSPInterpreter::msubx(uint16_t instr) {
	int s = (instr >> 9) & 1;
	int t = (instr >> 8) & 1;
	setprod(getprod() - multiplyx(s, t));
	doext(instr & 0xFF);
}

void DSPInterpreter::mul(uint16_t instr) {
	int s = (instr >> 11) & 1;
	setprod(multiply(ax[s].l, ax[s].h, 0));
	doext(instr & 0xFF);
}

void DSPInterpreter::mulac(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 11) & 1;
	int64_t acc = getacc(r) + getprod();
	setprod(multiply(ax[s].l, ax[s].h, 0));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::mulaxh(uint16_t instr) {
	setprod(multiply(ax[0].h, ax[0].h, 0));
	doext(instr & 0xFF);
}

void DSPInterpreter::mulc(uint16_t instr) {
	int s = (instr >> 12) & 1;
	int t = (instr >> 11) & 1;
	setprod(multiply(acm_saturated(ac[s]), ax[t].h, 0));
	doext(instr & 0xFF);
}

void DSPInterpreter::mulcac(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 12) & 1;
	int t = (instr >> 11) & 1;
	int64_t acc = getacc(r) + getprod();
	setprod(multiply(acm_saturated(ac[s]), ax[t].h, 0));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::mulcmv(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 12) & 1;
	int t = (instr >> 11) & 1;
	int64_t acc = getprod();
	setprod(multiply(acm_saturated(ac[s]), ax[t].h, 0));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::mulcmvz(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 12) & 1;
	int t = (instr >> 11) & 1;
	int64_t acc = roundprod();
	setprod(multiply(acm_saturated(ac[s]), ax[t].h, 0));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::mulmv(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 11) & 1;
	int64_t acc = getprod();
	setprod(multiply(ax[s].l, ax[s].h, 0));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::mulmvz(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 11) & 1;
	int64_t acc = roundprod();
	setprod(multiply(ax[s].l, ax[s].h, 0));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::mulx(uint16_t instr) {
	int s = (instr >> 12) & 1;
	int t = (instr >> 11) & 1;
	setprod(multiplyx(s, t));
	doext(instr & 0xFF);
}

void DSPInterpreter::mulxac(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 12) & 1;
	int t = (instr >> 11) & 1;
	int64_t acc = getacc(r) + getprod();
	setprod(multiplyx(s, t));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::mulxmv(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 12) & 1;
	int t = (instr >> 11) & 1;
	int64_t acc = getprod();
	setprod(multiplyx(s, t));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::mulxmvz(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int s = (instr >> 12) & 1;
	int t = (instr >> 11) & 1;
	int64_t acc = roundprod();
	setprod(multiplyx(s, t));
	setacc(r, acc);
	flags64(getacc(r), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::neg(uint16_t instr) {
	int d = (instr >> 8) & 1;
	setacc(d, -getacc(d));
	flags64(getacc(d), false, false);
	doext(instr & 0xFF);
}

void DSPInterpreter::not_(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].m = ~ac[d].m;
	flags16(ac[d].m);
	doext(instr & 0x7F);
}

void DSPInterpreter::nx(uint16_t instr) {
	doext(instr & 0xFF);
}

void DSPInterpreter::subax(uint16_t instr) {
	int d = (instr >> 8) & 1;
	int s = (instr >> 9) & 1;
	subacc(d, getax(s));
	doext(instr & 0xFF);
}

void DSPInterpreter::subp(uint16_t instr) {
	int d = (instr >> 8) & 1;
	subacc(d, getprod());
	doext(instr & 0xFF);
}

void DSPInterpreter::tstaxh(uint16_t instr) {
	flags16(ax[(instr >> 8) & 1].h);
	doext(instr & 0xFF);
}

void DSPInterpreter::tstprod(uint16_t instr) {
	flags64(getprod(), false, false);
	doext(instr & 0xFF);
}

// Compare $acS with $axR.h << 16 [R: Dolphin DSP interpreter]
void DSPInterpreter::cmpaxh(uint16_t instr) {
	int s = (instr >> 11) & 1;
	int r = (instr >> 12) & 1;
	add_with_flags(ac[s].value, (uint64_t)-((int64_t)(int16_t)ax[r].h << 16));
	doext(instr & 0xFF);
}

void DSPInterpreter::dar(uint16_t instr) {
	ar[instr & 3] = nextaddr(instr & 3, -1);
}

void DSPInterpreter::subarn(uint16_t instr) {
	int d = instr & 3;
	ar[d] = nextaddr(d, -(int16_t)ix[d]);
}

void DSPInterpreter::addarn(uint16_t instr) {
	int d = instr & 3;
	ar[d] = nextaddr(d, ix[(instr >> 2) & 3]);
}

void DSPInterpreter::addi(uint16_t instr) {
	int d = (instr >> 8) & 1;
	addacc(d, (int64_t)(int16_t)fetch() << 16);
}

void DSPInterpreter::xori(uint16_t instr) {
	int d = (instr >> 8) & 1;
	ac[d].m ^= fetch();
	flags16(ac[d].m);
	status.set(AS, getacc(d) != (int32_t)getacc(d));
}

void DSPInterpreter::cmpi(uint16_t instr) {
	int d = (instr >> 8) & 1;
	add_with_flags(ac[d].value, (uint64_t)-((int64_t)(int16_t)fetch() << 16));
}

void DSPInterpreter::cmpis(uint16_t instr) {
	int d = (instr >> 8) & 1;
	add_with_flags(ac[d].value, (uint64_t)-((int64_t)sign8(instr & 0xFF) << 16));
}

void DSPInterpreter::ilrrd(uint16_t instr) {
	int s = instr & 3;
	ac[(instr >> 8) & 1].m = read_code(ar[s]);
	ar[s] = nextaddr(s, -1);
}

void DSPInterpreter::ilrrn(uint16_t instr) {
	int s = instr & 3;
	ac[(instr >> 8) & 1].m = read_code(ar[s]);
	ar[s] = nextaddr(s, ix[s]);
}

void DSPInterpreter::lrrd(uint16_t instr) {
	int s = (instr >> 5) & 3;
	writereg(instr & 0x1F, read(ar[s]));
	ar[s] = nextaddr(s, -1);
}

void DSPInterpreter::srrd(uint16_t instr) {
	int d = (instr >> 5) & 3;
	write(ar[d], readreg(instr & 0x1F));
	ar[d] = nextaddr(d, -1);
}

void DSPInterpreter::asl(uint16_t instr) {
	int r = (instr >> 8) & 1;
	setacc(r, getacc(r) << (instr & 0x3F));
	flags64(getacc(r), false, false);
}

void DSPInterpreter::asr(uint16_t instr) {
	int r = (instr >> 8) & 1;
	int shift = (0x40 - (instr & 0x3F)) & 0x3F;
	setacc(r, getacc(r) >> shift);
	flags64(getacc(r), false, false);
}
