
#include "hardware/uvd.h"

#include "physicalmemory.h"

#include "common/logger.h"


UVDController::UVDController(PhysicalMemory *physmem) :
	core(this), decoder(physmem)
{
	this->physmem = physmem;
	stop = false;
	work = false;
	running = false;
	enabled = false;
	restart = false;
	for (auto &value : regs) value = 0;
	trap = false;
}

UVDController::~UVDController() {
	stop_vcpu();
	{
		std::lock_guard<std::mutex> guard(wake_lock);
		stop = true;
	}
	wake.notify_one();
	if (thread.joinable()) thread.join();
}

void UVDController::reset() {
	stop_vcpu();
	for (auto &value : regs) value = 0;
	trap = false;
}

bool UVDController::is_register(uint32_t addr) {
	return (UVD_START <= addr && addr < UVD_END) || addr == SRBM_STATUS ||
		addr == SRBM_SOFT_RESET || addr == CLOCK_CONTROL;
}

bool UVDController::check_interrupts() {
	return trap.exchange(false);
}


// Registers as the PPC sees them

uint32_t UVDController::read(uint32_t addr) {
	// Bit 19 is the busy bit of the memory interface, uvd.rpl waits for it
	// before it sets the cache areas [RE: wait_for_uvd_not_busy]. Accesses
	// of the VCPU are done at once here.
	if (addr == SRBM_STATUS) return 0;
	return read_register(addr & 0xFFFF);
}

void UVDController::write(uint32_t addr, uint32_t value) {
	if (addr == SRBM_SOFT_RESET) {
		if (value & ~SRBM_RESET_UVD) {
			Logger::warning("Unknown SRBM soft reset bits: 0x%08X", value);
		}
		if (value & SRBM_RESET_UVD) reset();
		reg(addr) = value;
	}
	else if (addr == SOFT_RESET) {
		uint32_t old = reg(addr);
		if (value & RESET_VCPU) {
			stop_vcpu();
			reg(STATUS) = 0; // set again by the firmware [V]
		}
		reg(addr) = value;
		if ((old & RESET_VCPU) && !(value & RESET_VCPU)) start_vcpu();
	}
	else if (addr == TRAP_ACK) {} // the interrupt is an entry in the IH ring
	else {
		reg(addr) = value;
		if (addr == RBC_RB_WPTR || addr == RB_ARB_CTRL) wake_vcpu();
	}
}


// The VCPU runs on its own host thread like the command processor (see
// CPController::thread_func), so the time it needs depends on the host [V].

void UVDController::start_vcpu() {
	{
		std::lock_guard<std::mutex> guard(wake_lock);
		if (!thread.joinable()) {
			thread = std::thread(&UVDController::thread_func, this);
		}
		restart = true;
		enabled = true;
		work = true;
	}
	wake.notify_one();
}

void UVDController::stop_vcpu() {
	std::unique_lock<std::mutex> guard(wake_lock);
	enabled = false;
	parked.wait(guard, [this] { return !running; });
}

void UVDController::wake_vcpu() {
	{
		std::lock_guard<std::mutex> guard(wake_lock);
		work = true;
	}
	wake.notify_one();
}

void UVDController::thread_func() {
	std::unique_lock<std::mutex> guard(wake_lock);
	while (true) {
		wake.wait(guard, [this] { return stop || (work && enabled); });
		if (stop) return;
		work = false;
		running = true;
		if (restart) {
			restart = false;
			uint32_t base = reg(LMI_ADDR_EXT) << 28;
			for (int i = 0; i < 3; i++) {
				cache_base[i] = base | (reg(VCPU_CACHE_OFFSET0 + i * 8) << 3);
				cache_size[i] = reg(VCPU_CACHE_SIZE0 + i * 8) << 3;
				Logger::info("UVD cache %i: 0x%08X (0x%X)", i, cache_base[i], cache_size[i]);
			}
			ib_left = 0;
			packet_left = 0;
			command_pending = false;
			engine_pending = false;
			stall_logged = false;
			decoder.reset();
			core.reset(VCPU_RESET_PC);
		}
		guard.unlock();

		// The firmware polls for commands in a loop. After 0x800 rounds
		// without one it clears the busy bit, then there is nothing to do
		// until the PPC writes to the ring.
		idle = false;
		while (enabled && !core.halted()) {
			process_ring();
			if (idle && !command_pending && !engine_pending) break;
			int count = core.run(BATCH);
			if (count == 0 && !core.halted() && !stall_logged) {
				Logger::error("UVD: the firmware waits for an answer that was not requested (pc = 0x%08X)", core.pc());
				stall_logged = true;
				break;
			}
		}

		guard.lock();
		running = false;
		parked.notify_all();
	}
}


// Ring buffer controller (RBC). Packets are type 0 packets of the PM4 format:
// bits 0-15 register index, 16-29 number of values - 1 [R]. uvd.rpl writes
// pairs of register index and value only [RE: pm4_add].

bool UVDController::fetch_ring(uint32_t *value, bool *from_ring) {
	if (ib_left) {
		*value = physmem->read<uint32_t>(ib_addr);
		*from_ring = false;
		ib_addr += 4;
		ib_left--;
		return true;
	}

	if (reg(RB_ARB_CTRL) & RB_HALT) return false;
	uint32_t size = 1 << ((reg(RBC_RB_CNTL) & 0x1F) - 2); // the register has log2 of the bytes
	uint32_t rptr = reg(RBC_RB_RPTR);
	if (rptr == reg(RBC_RB_WPTR)) return false;
	*value = physmem->read<uint32_t>(reg(RBC_RB_BASE) + rptr * 4);
	*from_ring = true;
	reg(RBC_RB_RPTR) = (rptr + 1) & (size - 1);
	return true;
}

void UVDController::process_ring() {
	uint32_t value;
	bool from_ring;
	while (!command_pending && !engine_pending && fetch_ring(&value, &from_ring)) {
		idle = false;
		if (packet_left) {
			write_packet(REGISTER_BASE + packet_reg * 4, value, from_ring);
			packet_reg++;
			packet_left--;
		}
		else if (value >> 30) {
			Logger::warning("Unknown UVD packet: 0x%08X", value);
		}
		else {
			packet_reg = value & 0xFFFF;
			packet_left = ((value >> 16) & 0x3FFF) + 1;
		}
	}
}

void UVDController::write_packet(uint32_t addr, uint32_t value, bool from_ring) {
	switch (addr) {
		case NO_OP: break;
		case VCPU_CMD:
			// The firmware tells commands of the ring from commands of an
			// indirect buffer by bit 31 [RE: 0x600012BC, the same command
			// number is a message in one and a fence in the other case]
			reg(addr) = value | (from_ring ? CMD_FROM_RING : 0);
			command_pending = true;
			core.triggerInterrupt(INT_COMMAND);
			break;
		case ENGINE_CNTL:
			// Starts the decoding of the picture that the messages before
			// describe. The next command has to wait: a fence that comes
			// before the picture is started is written at once [RE:
			// 0x600012BC]. The firmware clears and sets ENGINE_DONE around
			// the decoding, and sets it if there is nothing to decode.
			reg(addr) = value;
			reg(SYS_INT_STATUS) |= SYS_INT_ENGINE;
			engine_pending = true;
			core.triggerInterrupt(INT_ENGINE);
			break;
		case RBC_IB_SIZE:
			reg(addr) = value;
			ib_addr = reg(RBC_IB_BASE);
			ib_left = value;
			break;
		default:
			if (is_register(addr)) reg(addr) = value;
			else Logger::warning("Unknown UVD packet register: 0x%X (0x%08X)", addr, value);
	}
}


// Registers as the VCPU sees them

uint32_t UVDController::read_register(uint32_t offset) {
	uint32_t value;
	if (decoder.read(offset, &value)) return value;

	value = reg(offset);
	switch (REGISTER_BASE + offset) {
		// All reads (bit 0) and writes (bits 1 and 5) of the memory
		// interface are done [RE: the firmware waits for bits 0 and 1 before
		// it changes clocks, for bit 5 after a fence]
		case LMI_STATUS: return 0x23;
		// Bit 3 reports that the memory interface has stopped after the
		// firmware cleared bit 1 [RE]
		case LMI_CTRL2: return value | 8;
	}
	return value;
}

void UVDController::write_register(uint32_t offset, uint32_t value) {
	switch (REGISTER_BASE + offset) {
		case SYS_INT_ACK: reg(SYS_INT_STATUS) &= ~value; return;
		case TRAP_ACK: trap = true; return;
		case CMD_DONE: command_pending = false; break;
		case ENGINE_DONE:
			if (value & 1) engine_pending = false;
			break;
		case STATUS:
			if ((value & STATUS_READY) && !(reg(STATUS) & STATUS_READY)) {
				Logger::info("UVD firmware is ready");
			}
			else if (!(value & STATUS_BUSY)) idle = true;
			break;
	}
	reg(offset) = value;
	decoder.write(offset, value);
}


// Memory of the VCPU: code and data of the firmware in three cache areas,
// two windows into the memory of the messages and the registers. The memory
// interface swaps the bytes of 32 bit words (LMI_SWAP_CNTL) [RE: uvd.rpl
// prepares the messages for it].

uint32_t UVDController::memory_address(uint32_t addr) {
	uint32_t area = (addr >> 24) - 0x60;
	uint32_t offset = addr & 0xFFFFFF;
	if (area < 3 && offset < cache_size[area]) return cache_base[area] + offset;

	uint32_t base = reg(LMI_ADDR_EXT) << 28;
	if (0x80000000 <= addr && addr < 0x90000000) {
		return base | (((reg(VCPU_WINDOW0) << 3) + (addr & 0xFFFFFFF)) & 0xFFFFFFF);
	}
	if (addr >= 0xC0000000 && addr < 0xD0000000) {
		return base | (((reg(VCPU_WINDOW1) << 3) + (addr & 0xFFFFFFF)) & 0xFFFFFFF);
	}
	return 0;
}

uint32_t UVDController::xtensaRead(uint32_t addr, int size) {
	if ((addr & 0xFFFF0000) == VCPU_REGISTERS) {
		return read_register(addr & 0xFFFC);
	}
	uint32_t phys = memory_address(addr);
	if (!phys) {
		Logger::warning("Unknown UVD memory read: 0x%08X (pc = 0x%08X)", addr, core.pc());
		return 0;
	}
	if (size == 1) return physmem->read<uint8_t>(phys ^ 3);
	if (size == 2) return physmem->read<uint16_t>(phys ^ 2);
	return physmem->read<uint32_t>(phys);
}

void UVDController::xtensaWrite(uint32_t addr, uint32_t value, int size) {
	if ((addr & 0xFFFF0000) == VCPU_REGISTERS) {
		write_register(addr & 0xFFFC, value);
		return;
	}
	uint32_t phys = memory_address(addr);
	if (!phys) {
		Logger::warning("Unknown UVD memory write: 0x%08X (0x%08X, pc = 0x%08X)", addr, value, core.pc());
		return;
	}
	if (size == 1) physmem->write<uint8_t>(phys ^ 3, value);
	else if (size == 2) physmem->write<uint16_t>(phys ^ 2, value);
	else physmem->write<uint32_t>(phys, value);
}

bool UVDController::xtensaInputReady() { return decoder.ready(); }
uint32_t UVDController::xtensaInputPop() { return decoder.pop(); }
bool UVDController::xtensaOutputReady(int queue) { return true; }

void UVDController::xtensaOutputPush(int queue, uint32_t value) {
	if (queue == 0) decoder.push(value);
	// The second queue belongs to the VC-1 path [RE: 0x60011CE4]
	else Logger::warning("Unknown UVD queue 1 command: 0x%08X", value);
}
