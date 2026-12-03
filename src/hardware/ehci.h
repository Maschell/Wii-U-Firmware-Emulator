
#pragma once

#include "hardware/usb.h"

#include <cstdint>


class PhysicalMemory;
class EmulatedClock;


class EHCIPort {
public:
	void reset();

	uint32_t read_status();
	void write_status(uint32_t value);

	// Called when CONFIGFLAG changes: ports go to the companion while it is 0
	void route(bool to_ehci);

	USBDevice *enabled_device();

	USBDevice *device;
	bool change; // a change bit went from 0 to 1 (USBSTS PCD)

private:
	bool connected();

	bool connect_change;
	bool enabled;
	bool enable_change;
	bool suspended;
	bool resetting;
	bool power;
	bool owner;
	uint32_t control; // wake/test/indicator bits, kept as written
};


// EHCI 1.0 host controller. The memory structures (QH, qTD, periodic frame
// list) are little endian: the IOSU driver swaps them before it hands them
// over [RE: IOS-USB FUN_10126e0c, FUN_10126d50].
class EHCIController {
public:
	enum Register {
		// Capability registers
		CAPLENGTH = 0,
		HCSPARAMS = 4,
		HCCPARAMS = 8,
		HCSP_PORTROUTE = 0xC,

		// Operational registers, at CAPLENGTH
		USBCMD = 0x10,
		USBSTS = 0x14,
		USBINTR = 0x18,
		FRINDEX = 0x1C,
		CTRLDSSEGMENT = 0x20,
		PERIODICLISTBASE = 0x24,
		ASYNCLISTADDR = 0x28,
		CONFIGFLAG = 0x50,
		PORTSC = 0x54,

		// Latte specific, written by the IOSU BSP at fixed offsets
		// [RE: bsp FUN_e6002478, bsp:USB:Latte:CtrlChicken:init]
		EHCI_A4 = 0xA4, // PHY control, 0x2000 per port
		EHCI_B0 = 0xB0,
		EHCI_B4 = 0xB4,
		EHCI_CC = 0xCC
	};

	EHCIController(PhysicalMemory *physmem, EmulatedClock *clock, int num_ports);

	void reset();
	void update();

	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);

	bool check_interrupts();

	void attach(int port, USBDevice *device);

private:
	enum Status {
		STS_USBINT = 1 << 0,
		STS_USBERRINT = 1 << 1,
		STS_PCD = 1 << 2,
		STS_FLR = 1 << 3,
		STS_HSE = 1 << 4,
		STS_IAA = 1 << 5,
		STS_HCHALTED = 1 << 12,
		STS_RECLAMATION = 1 << 13,
		STS_PSS = 1 << 14,
		STS_ASS = 1 << 15
	};

	enum Command {
		CMD_RS = 1 << 0,
		CMD_HCRESET = 1 << 1,
		CMD_PSE = 1 << 4,
		CMD_ASE = 1 << 5,
		CMD_IAAD = 1 << 6
	};

	void reset_operational();
	void update_port_changes();

	void process_microframe();
	void process_periodic();
	void process_async();
	void process_qh(uint32_t addr, bool periodic);
	USBResult execute_qtd(uint32_t *qh, USBDevice *device, bool periodic);

	USBDevice *find_device(int address);

	uint32_t read_le32(uint32_t addr);
	void write_le32(uint32_t addr, uint32_t value);

	uint32_t usbcmd;
	uint32_t usbsts;
	uint32_t usbintr;
	uint32_t frindex;
	uint32_t ctrlsegment;
	uint32_t periodiclist;
	uint32_t asynclist;
	uint32_t configflag;
	uint32_t a4;

	uint64_t next_microframe;
	bool isochronous_logged;
	bool split_logged;

	int num_ports;
	EHCIPort ports[4];

	PhysicalMemory *physmem;
	EmulatedClock *clock;
};
