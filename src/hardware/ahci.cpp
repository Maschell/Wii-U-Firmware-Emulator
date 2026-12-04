
#include "hardware/ahci.h"
#include "hardware/sata.h"
#include "physicalmemory.h"

#include "common/endian.h"
#include "common/logger.h"

#include <cstring>


// Register values of a retail console [B: read with Mocha kernel reads]
static const uint32_t CAP_VALUE = 0x7720FF81;
static const uint32_t PI_VALUE = 3;
static const uint32_t VS_VALUE = 0x00010200;
static const uint32_t CCC_CTL_RESET = 0x000101F8;

// PxCMD after reset, as port 1 (no device, never started) reads [B]:
// SUD, POD, ISS and HPCP
static const uint32_t PORT_CMD_RESET = 0x00042006;

// PxSSTS with a device: DET 3 (device and PHY communication), SPD 1
// (generation 1), IPM 1 (active) [B]
static const uint32_t SSTS_ONLINE = 0x113;

// PxTFD of an idle drive [B]; 0x7F without a device [B: port 1]
static const uint32_t TFD_IDLE = 0x50;
static const uint32_t TFD_NO_DEVICE = 0x7F;

enum GHCBits {
	GHC_HR = 1 << 0,
	GHC_IE = 1 << 1,
	GHC_AE = 1u << 31
};

enum PortCMDBits {
	CMD_ST = 1 << 0,
	CMD_CLO = 1 << 3,
	CMD_FRE = 1 << 4,
	CMD_CCS_SHIFT = 8,
	CMD_CCS_MASK = 0x1F << 8,
	CMD_FR = 1 << 14,
	CMD_CR = 1 << 15
};

enum PortISBits {
	IS_DHRS = 1 << 0,
	IS_DPS = 1 << 5,
	IS_TFES = 1 << 30
};

// Command header, AHCI 1.2, 4.2.2
enum CommandHeaderBits {
	HEADER_CFL_MASK = 0x1F,
	HEADER_A = 1 << 5,
	HEADER_W = 1 << 6
};

// Offsets in the received FIS area (AHCI 1.2, 4.2.1) and command table (4.2.3)
static const uint32_t RFIS_OFFSET = 0x40;
static const uint32_t ACMD_OFFSET = 0x40;
static const uint32_t PRDT_OFFSET = 0x80;

static const uint8_t FIS_TYPE_REG_H2D = 0x27;
static const uint8_t FIS_TYPE_REG_D2H = 0x34;


AHCIController::AHCIController(PhysicalMemory *physmem) {
	this->physmem = physmem;
	for (int i = 0; i < NUM_PORTS; i++) {
		ports[i].device = nullptr;
	}
}

void AHCIController::attach(int port, SATADevice *device) {
	ports[port].device = device;
}

void AHCIController::reset() {
	ccc_ctl = CCC_CTL_RESET;

	sata_int_state = 0;
	sata_int_mask = 0;

	d160888 = 0;
	d160894 = 0;
	d160898 = 0;

	reset_hba();
}

// Power on and GHC.HR: all ports return to their reset state and send a
// COMRESET to their device (AHCI 1.2, 10.4.3). GHC.AE is cleared because
// CAP.SAM is 0.
void AHCIController::reset_hba() {
	ghc = 0;
	is = 0;
	for (int i = 0; i < NUM_PORTS; i++) {
		reset_port(i);
		reset_device(i);
	}
}

void AHCIController::reset_port(int index) {
	Port &port = ports[index];
	port.clb = 0;
	port.fb = 0;
	port.is = 0;
	port.ie = 0;
	port.cmd = PORT_CMD_RESET;
	port.sctl = 0;
	port.serr = 0;
	port.ci = 0;
	port.srst = false;
	port.stopped = false;
}

// COMRESET: the device keeps BSY set until it is ready and then sends its
// signature in a register FIS (AHCI 1.2, 10.4.1)
void AHCIController::reset_device(int index) {
	Port &port = ports[index];
	port.sig = 0xFFFFFFFF;
	if (port.device) {
		port.device->reset();
		port.ssts = SSTS_ONLINE;
		port.tfd = ATAStatus::STATUS_BSY;
		port.signature_pending = true;
	}
	else {
		port.ssts = 0;
		port.tfd = TFD_NO_DEVICE;
		port.signature_pending = false;
	}
}

uint32_t AHCIController::read(uint32_t addr) {
	if (AHCI_PORT_BASE <= addr && addr < AHCI_PORT_END) {
		int index = (addr - AHCI_PORT_BASE) / 0x80;
		return read_port(index, (addr - AHCI_PORT_BASE) % 0x80);
	}

	switch (addr) {
		case AHCI_CAP: return CAP_VALUE;
		case AHCI_GHC: return ghc;
		case AHCI_IS: return is;
		case AHCI_PI: return PI_VALUE;
		case AHCI_VS: return VS_VALUE;
		case AHCI_CCC_CTL: return ccc_ctl;
		case AHCI_CCC_PORTS: return 0;
		case AHCI_EM_LOC: return 0;
		case AHCI_EM_CTL: return 0;
		case AHCI_CAP2: return 0;
		case AHCI_BOHC: return 0;

		case AHCI_SATA_INT_STATE: return sata_int_state;
		case AHCI_SATA_INT_MASK: return sata_int_mask;

		case AHCI_D160888: return d160888;
		case AHCI_D160894: return d160894;
		case AHCI_D160898: return d160898;
	}

	Logger::warning("Unknown ahci read: 0x%X", addr);
	return 0;
}

void AHCIController::write(uint32_t addr, uint32_t value) {
	if (AHCI_PORT_BASE <= addr && addr < AHCI_PORT_END) {
		int index = (addr - AHCI_PORT_BASE) / 0x80;
		write_port(index, (addr - AHCI_PORT_BASE) % 0x80, value);
	}
	else if (addr == AHCI_GHC) {
		if (value & GHC_HR) {
			reset_hba();
		}
		else {
			ghc = value & (GHC_IE | GHC_AE);
		}
	}
	else if (addr == AHCI_IS) is &= ~value;
	else if (addr == AHCI_CCC_CTL) ccc_ctl = value;

	else if (addr == AHCI_SATA_INT_STATE) sata_int_state &= ~value;
	else if (addr == AHCI_SATA_INT_MASK) sata_int_mask = value;

	else if (addr == AHCI_D160884) {}
	else if (addr == AHCI_D160888) d160888 = value;
	else if (addr == AHCI_D160894) d160894 = value;
	else if (addr == AHCI_D160898) d160898 = value;

	else {
		Logger::warning("Unknown ahci write: 0x%X (0x%08X)", addr, value);
	}
}

uint32_t AHCIController::read_port(int index, uint32_t offset) {
	Port &port = ports[index];
	switch (offset) {
		case PORT_CLB: return port.clb;
		case PORT_CLBU: return 0;
		case PORT_FB: return port.fb;
		case PORT_FBU: return 0;
		case PORT_IS: return port.is;
		case PORT_IE: return port.ie;
		case PORT_CMD: return port.cmd;
		case PORT_TFD: return port.tfd;
		case PORT_SIG: return port.sig;
		case PORT_SSTS: return port.ssts;
		case PORT_SCTL: return port.sctl;
		case PORT_SERR: return port.serr;
		case PORT_SACT: return 0;
		case PORT_CI: return port.ci;
		case PORT_SNTF: return 0;
		case PORT_FBS: return 0;
	}

	Logger::warning("Unknown ahci port %i read: 0x%X", index, offset);
	return 0;
}

void AHCIController::write_port(int index, uint32_t offset, uint32_t value) {
	Port &port = ports[index];
	if (offset == PORT_CLB) port.clb = value & ~0x3FF;
	else if (offset == PORT_FB) port.fb = value & ~0xFF;
	else if (offset == PORT_CLBU || offset == PORT_FBU) {
		if (value) Logger::warning("AHCI: 64-bit address on port %i", index);
	}
	else if (offset == PORT_IS) port.is &= ~value;
	else if (offset == PORT_IE) port.ie = value;
	else if (offset == PORT_CMD) {
		// Clearing ST stops the command list and clears PxCI (AHCI 1.2, 3.3.14)
		if (!(value & CMD_ST)) {
			port.ci = 0;
			port.stopped = false;
		}
		// CLO clears BSY and DRQ in PxTFD and then clears itself
		if (value & CMD_CLO) {
			port.tfd &= ~(ATAStatus::STATUS_BSY | ATAStatus::STATUS_DRQ);
		}

		// FR follows FRE. CR stays clear: the emulated HBA runs a command at
		// once, and the drive of a retail console reads CR clear while idle [B].
		uint32_t ccs = port.cmd & CMD_CCS_MASK;
		port.cmd = (value & ~(CMD_CLO | CMD_CCS_MASK | CMD_FR | CMD_CR)) | ccs;
		if (value & CMD_FRE) port.cmd |= CMD_FR;
	}
	else if (offset == PORT_SCTL) {
		// DET = 1 holds COMRESET on the link, DET = 0 releases it
		bool comreset = (port.sctl & 0xF) == 1;
		port.sctl = value;
		if ((value & 0xF) == 1) {
			port.ssts = 0;
			port.sig = 0xFFFFFFFF;
			port.tfd = port.device ? ATAStatus::STATUS_BSY : TFD_NO_DEVICE;
			port.signature_pending = false;
		}
		else if (comreset) {
			reset_device(index);
		}
	}
	else if (offset == PORT_SERR) port.serr &= ~value;
	else if (offset == PORT_CI) {
		if (port.cmd & CMD_ST) {
			port.ci |= value;
		}
	}
	else if (offset == PORT_SACT) {
		if (value) Logger::warning("AHCI: native command queuing is not emulated");
	}
	else {
		Logger::warning("Unknown ahci port %i write: 0x%X (0x%08X)", index, offset, value);
	}
}

void AHCIController::update() {
	for (int index = 0; index < NUM_PORTS; index++) {
		Port &port = ports[index];
		if (!port.device) continue;

		if (port.signature_pending) {
			if (port.device->busy()) continue;
			port.signature_pending = false;
			port.sig = port.device->signature();
			post_d2h_fis(index, TFD_IDLE, 0, true);
		}

		if (port.ci && (port.cmd & CMD_ST) && !port.stopped && !port.device->busy()) {
			// Commands are taken in order of the slots, starting behind the
			// last one (AHCI 1.2, 5.3.2.1)
			int current = (port.cmd & CMD_CCS_MASK) >> CMD_CCS_SHIFT;
			for (int i = 1; i <= 32; i++) {
				int slot = (current + i) % 32;
				if (port.ci & (1u << slot)) {
					process_command(index, slot);
					break;
				}
			}
		}
	}

	for (int index = 0; index < NUM_PORTS; index++) {
		if (ports[index].is & ports[index].ie) {
			is |= 1 << index;
		}
	}

	if ((ghc & GHC_IE) && is) {
		if (is & 1) sata_int_state |= 1 << 3;
		if (is & 2) sata_int_state |= 1 << 5;
	}
}

bool AHCIController::check_interrupts() {
	return sata_int_state & sata_int_mask;
}

void AHCIController::process_command(int index, int slot) {
	Port &port = ports[index];
	port.cmd = (port.cmd & ~CMD_CCS_MASK) | (slot << CMD_CCS_SHIFT);

	uint32_t header = port.clb + slot * 0x20;
	uint32_t flags = read_le32(header);
	uint32_t table = read_le32(header + 8);
	int entries = flags >> 16;

	uint8_t fis[0x40];
	physmem->read(table, fis, sizeof(fis));
	if (fis[0] != FIS_TYPE_REG_H2D) {
		Logger::warning("AHCI: unsupported FIS type 0x%02X on port %i", fis[0], index);
		port.ci &= ~(1u << slot);
		return;
	}

	// Register FIS with C = 0: only the device control register changes.
	// SRST resets the device when it is cleared again (ATA8-ACS, 13.2).
	if (!(fis[1] & 0x80)) {
		bool srst = fis[15] & 0x04;
		if (port.srst && !srst) {
			reset_device(index);
		}
		port.srst = srst;
		port.ci &= ~(1u << slot);
		return;
	}

	Buffer data_out;
	if (flags & HEADER_W) {
		data_out = read_prdt(table, entries);
	}

	Buffer data_in;
	ATAStatus status;
	if (fis[2] == SATADevice::ATA_PACKET) {
		if (!(flags & HEADER_A)) {
			Logger::warning("AHCI: PACKET command without the ATAPI bit on port %i", index);
		}
		uint8_t cdb[16];
		physmem->read(table + ACMD_OFFSET, cdb, sizeof(cdb));
		status = port.device->packet(cdb, data_out, &data_in);
	}
	else {
		status = port.device->command(fis, data_out, &data_in);
	}

	bool prd_interrupt = false;
	uint32_t transferred = 0;
	if (data_in.size()) {
		transferred = write_prdt(table, entries, data_in, &prd_interrupt);
	}
	else if (flags & HEADER_W) {
		transferred = data_out.size();
	}
	write_le32(header + 4, transferred);

	post_d2h_fis(index, status.status, status.error, false);

	if (status.status & ATAStatus::STATUS_ERR) {
		// Task file error: PxCI keeps the bit of the failed command and the
		// port stops until software clears ST (AHCI 1.2, 6.1.2)
		port.is |= IS_TFES;
		port.stopped = true;
	}
	else {
		port.ci &= ~(1u << slot);
		port.is |= IS_DHRS;
		if (prd_interrupt) port.is |= IS_DPS;
	}
}

// Device to Host register FIS (SATA 3.0, 10.3.5). Updates PxTFD; the copy in
// the received FIS area is only written while FIS receive is enabled. The
// first FIS after a reset carries the signature of the device.
void AHCIController::post_d2h_fis(int index, uint8_t status, uint8_t error, bool signature) {
	Port &port = ports[index];
	port.tfd = (error << 8) | status;

	if (port.cmd & CMD_FRE) {
		uint8_t fis[0x14] = {0};
		fis[0] = FIS_TYPE_REG_D2H;
		fis[1] = 0x40; // interrupt
		fis[2] = status;
		fis[3] = error;
		if (signature) {
			// LBA low/mid/high and sector count carry the signature
			fis[4] = port.sig >> 8;
			fis[5] = port.sig >> 16;
			fis[6] = port.sig >> 24;
			fis[12] = port.sig;
		}
		physmem->write(port.fb + RFIS_OFFSET, fis, sizeof(fis));
	}
}

// Physical region descriptor table: a little endian data base address and
// a byte count minus one in bits 0-21, bit 31 asks for an interrupt
// (AHCI 1.2, 4.2.3.3)
Buffer AHCIController::read_prdt(uint32_t table, int entries) {
	uint32_t total = 0;
	for (int i = 0; i < entries; i++) {
		total += (read_le32(table + PRDT_OFFSET + i * 0x10 + 0xC) & 0x3FFFFF) + 1;
	}

	Buffer data(total);
	uint32_t offset = 0;
	for (int i = 0; i < entries; i++) {
		uint32_t entry = table + PRDT_OFFSET + i * 0x10;
		uint32_t address = read_le32(entry) & ~1;
		uint32_t size = (read_le32(entry + 0xC) & 0x3FFFFF) + 1;
		physmem->read(address, data.get() + offset, size);
		offset += size;
	}
	return data;
}

uint32_t AHCIController::write_prdt(uint32_t table, int entries, Buffer data, bool *interrupt) {
	uint32_t offset = 0;
	for (int i = 0; i < entries && offset < data.size(); i++) {
		uint32_t entry = table + PRDT_OFFSET + i * 0x10;
		uint32_t address = read_le32(entry) & ~1;
		uint32_t count = read_le32(entry + 0xC);
		uint32_t size = (count & 0x3FFFFF) + 1;
		if (size > data.size() - offset) {
			size = data.size() - offset;
		}
		physmem->write(address, data.get() + offset, size);
		offset += size;
		if (count & 0x80000000) *interrupt = true;
	}
	if (offset < data.size()) {
		Logger::warning("AHCI: device sent 0x%X bytes, the PRD table only holds 0x%X", data.size(), offset);
	}
	return offset;
}

uint32_t AHCIController::read_le32(uint32_t addr) {
	return Endian::swap32(physmem->read<uint32_t>(addr));
}

void AHCIController::write_le32(uint32_t addr, uint32_t value) {
	physmem->write<uint32_t>(addr, Endian::swap32(value));
}
