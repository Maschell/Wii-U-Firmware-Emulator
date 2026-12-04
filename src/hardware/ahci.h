
#pragma once

#include "common/buffer.h"

#include <cstdint>


class PhysicalMemory;
class SATADevice;


// SATA host controller of Latte at 0x0D160000: an AHCI 1.2 HBA with two
// ports [B: CAP 0x7720FF81, PI 3, VS 0x00010200 on a retail console] and a
// Latte specific interrupt block at +0x800. Port 0 has the disc drive, port
// 1 has no device on a retail console. IOS-FS uses it through its AHCI
// driver (ahci_drv_*.c). The command headers, command tables and received
// FISes are little endian, the driver swaps them before it issues a command
// [RE: FS_ahciDrvSwapHBAEndian 107c62b8].
//
// Only the ARM (IOSU) accesses the controller, so no lock is needed.
class AHCIController {
public:
	enum Register {
		AHCI_CAP = 0xD160400,
		AHCI_GHC = 0xD160404,
		AHCI_IS = 0xD160408,
		AHCI_PI = 0xD16040C,
		AHCI_VS = 0xD160410,
		AHCI_CCC_CTL = 0xD160414,
		AHCI_CCC_PORTS = 0xD160418,
		AHCI_EM_LOC = 0xD16041C,
		AHCI_EM_CTL = 0xD160420,
		AHCI_CAP2 = 0xD160424,
		AHCI_BOHC = 0xD160428,

		AHCI_PORT_BASE = 0xD160500,
		AHCI_PORT_END = 0xD160600,

		// Latte interrupt block. Bit 3 is the HBA interrupt of port 0, bit 5
		// of port 1, bit 0 a callback of ODM (disc insertion) [RE:
		// FSAHCI_ISRThreadEntry 107c80e0, FS_ahciDrvSetIRQ1cb 107bf014].
		// The block raises ARM interrupt LT bit 6 (IOSU device id 0x24, the
		// third word of SATACTRLPROP; the kernel event table holds the ISR
		// message there [B]). Device id 0x1A (AHBALL bit 28) is a debug
		// interrupt of the drive and is not emulated.
		AHCI_SATA_INT_STATE = 0xD160800,
		AHCI_SATA_INT_MASK = 0xD160804,

		// PHY setup of the BSP [RE: bsp:SATA:SubsysInit e6008668]
		AHCI_D160884 = 0xD160884,
		AHCI_D160888 = 0xD160888,
		AHCI_D160894 = 0xD160894,
		AHCI_D160898 = 0xD160898
	};

	enum PortRegister {
		PORT_CLB = 0,
		PORT_CLBU = 4,
		PORT_FB = 8,
		PORT_FBU = 0xC,
		PORT_IS = 0x10,
		PORT_IE = 0x14,
		PORT_CMD = 0x18,
		PORT_TFD = 0x20,
		PORT_SIG = 0x24,
		PORT_SSTS = 0x28,
		PORT_SCTL = 0x2C,
		PORT_SERR = 0x30,
		PORT_SACT = 0x34,
		PORT_CI = 0x38,
		PORT_SNTF = 0x3C,
		PORT_FBS = 0x40
	};

	static const int NUM_PORTS = 2;

	AHCIController(PhysicalMemory *physmem);

	// Connects a device to a port. The controller does not own it.
	void attach(int port, SATADevice *device);

	void reset();

	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);

	void update();
	bool check_interrupts();

private:
	struct Port {
		SATADevice *device;

		uint32_t clb;
		uint32_t fb;
		uint32_t is;
		uint32_t ie;
		uint32_t cmd;
		uint32_t tfd;
		uint32_t sig;
		uint32_t ssts;
		uint32_t sctl;
		uint32_t serr;
		uint32_t ci;

		// The device was reset and has not sent its signature yet
		bool signature_pending;
		// SRST is set in the device control register
		bool srst;
		// A command failed: the port stops until software clears ST
		bool stopped;
	};

	void reset_hba();
	void reset_port(int index);
	void reset_device(int index);

	uint32_t read_port(int index, uint32_t offset);
	void write_port(int index, uint32_t offset, uint32_t value);

	void process_command(int index, int slot);
	void post_d2h_fis(int index, uint8_t status, uint8_t error, bool signature);
	Buffer read_prdt(uint32_t table, int entries);
	uint32_t write_prdt(uint32_t table, int entries, Buffer data, bool *interrupt);

	uint32_t read_le32(uint32_t addr);
	void write_le32(uint32_t addr, uint32_t value);

	PhysicalMemory *physmem;

	Port ports[NUM_PORTS];

	uint32_t ghc;
	uint32_t is;
	uint32_t ccc_ctl;

	uint32_t sata_int_mask;
	uint32_t sata_int_state;

	uint32_t d160888;
	uint32_t d160894;
	uint32_t d160898;
};
