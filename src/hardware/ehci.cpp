
#include "hardware/ehci.h"
#include "hardware/clock.h"
#include "physicalmemory.h"

#include "common/endian.h"
#include "common/logger.h"

#include <algorithm>
#include <cstring>


// Port status and control (EHCI 1.0 spec, 2.3.9)
enum PortStatus {
	PORT_CCS = 1 << 0,
	PORT_CSC = 1 << 1,
	PORT_PE = 1 << 2,
	PORT_PEC = 1 << 3,
	PORT_OCC = 1 << 5,
	PORT_SUSPEND = 1 << 7,
	PORT_PR = 1 << 8,
	PORT_LINE_K = 1 << 10,
	PORT_LINE_J = 1 << 11,
	PORT_PP = 1 << 12,
	PORT_PO = 1 << 13,
	PORT_CONTROL = 0x7FC000 // indicator, test, wake bits
};

// qTD token (EHCI 1.0 spec, 3.5.3)
enum QTDToken {
	QTD_PING = 1 << 0,
	QTD_XACTERR = 1 << 3,
	QTD_HALTED = 1 << 6,
	QTD_ACTIVE = 1 << 7,
	QTD_IOC = 1 << 15,
	QTD_DT = 1u << 31
};

enum QTDPid {
	PID_OUT, PID_IN, PID_SETUP
};

// Link pointer types (EHCI 1.0 spec, 3.1)
enum LinkType {
	LINK_ITD, LINK_QH, LINK_SITD, LINK_FSTN
};

// Number of elements a schedule walk follows before it gives up. A broken
// list would otherwise hang the emulator.
static const int MAX_LINKS = 256;


void EHCIPort::reset() {
	connect_change = false;
	enabled = false;
	enable_change = false;
	suspended = false;
	resetting = false;
	power = true;
	owner = true;
	control = 0;
	change = false;
}

bool EHCIPort::connected() {
	return device && power && !owner;
}

USBDevice *EHCIPort::enabled_device() {
	if (connected() && enabled && !suspended) {
		return device;
	}
	return nullptr;
}

uint32_t EHCIPort::read_status() {
	uint32_t value = control;
	if (connected()) {
		value |= PORT_CCS;
		if (!enabled) {
			// Line status is valid while the port is not enabled. A low speed
			// device idles in the K state, a full/high speed device in J.
			value |= device->speed() == USBDevice::SPEED_LOW ? PORT_LINE_K : PORT_LINE_J;
		}
	}
	if (connect_change) value |= PORT_CSC;
	if (enabled) value |= PORT_PE;
	if (enable_change) value |= PORT_PEC;
	if (suspended) value |= PORT_SUSPEND;
	if (resetting) value |= PORT_PR;
	if (power) value |= PORT_PP;
	if (owner) value |= PORT_PO;
	return value;
}

void EHCIPort::write_status(uint32_t value) {
	if (value & PORT_CSC) connect_change = false;
	if (value & PORT_PEC) enable_change = false;

	// Software can only disable the port; the controller enables it at the
	// end of a reset.
	if (!(value & PORT_PE)) enabled = false;

	suspended = enabled && (value & PORT_SUSPEND);

	if ((value & PORT_PR) && !resetting) {
		resetting = true;
		enabled = false;
		if (device) device->reset();
	}
	else if (!(value & PORT_PR) && resetting) {
		resetting = false;
		// Only a high speed device enables the port. Software then hands a
		// full or low speed device to the companion controller.
		if (connected() && device->speed() == USBDevice::SPEED_HIGH) {
			enabled = true;
		}
	}

	bool was_connected = connected();
	owner = value & PORT_PO;
	if (connected() != was_connected) {
		enabled = false;
		connect_change = true;
		change = true;
	}

	control = value & PORT_CONTROL;
}

void EHCIPort::route(bool to_ehci) {
	bool was_connected = connected();
	owner = !to_ehci;
	if (connected() != was_connected) {
		enabled = false;
		connect_change = true;
		change = true;
	}
}


EHCIController::EHCIController(PhysicalMemory *physmem, EmulatedClock *clock, int num_ports) {
	this->physmem = physmem;
	this->clock = clock;
	this->num_ports = num_ports;

	for (int i = 0; i < 4; i++) {
		ports[i].device = nullptr;
	}
}

void EHCIController::attach(int port, USBDevice *device) {
	ports[port].device = device;
}

void EHCIController::reset() {
	a4 = 0;
	reset_operational();
}

void EHCIController::reset_operational() {
	usbcmd = 0x80000;
	usbsts = STS_HCHALTED;
	usbintr = 0;
	frindex = 0;
	ctrlsegment = 0;
	periodiclist = 0;
	asynclist = 0;
	configflag = 0;

	next_microframe = 0;
	isochronous_logged = false;
	split_logged = false;

	for (int i = 0; i < 4; i++) {
		ports[i].reset();
		if (ports[i].device) {
			ports[i].device->reset();
		}
	}
}

uint32_t EHCIController::read(uint32_t addr) {
	switch (addr) {
		// HCIVERSION 1.00, CAPLENGTH 0x10 [V]: the driver takes the offset of
		// the operational registers from here [RE: IOS-USB FUN_10129d30], the
		// value of the real controller is not known.
		case CAPLENGTH: return 0x01000010;

		// N_PORTS, N_PCC, one companion controller (N_CC). No port power
		// control (PPC = 0) [V]. Ports per controller from the PHY setup of
		// the BSP: EHCI-0 4, EHCI-1 2, EHCI-2 1 [RE: bsp FUN_e6002478].
		case HCSPARAMS: return num_ports | (num_ports << 8) | (1 << 12);

		// Programmable frame list (the driver uses 512 entries), isochronous
		// scheduling threshold 1 [V], 32-bit addressing
		case HCCPARAMS: return (1 << 1) | (1 << 4);
		case HCSP_PORTROUTE: return 0;

		case USBCMD: return usbcmd;
		case USBSTS: return usbsts;
		case USBINTR: return usbintr;
		case FRINDEX: return frindex;
		case CTRLDSSEGMENT: return ctrlsegment;
		case PERIODICLISTBASE: return periodiclist;
		case ASYNCLISTADDR: return asynclist;
		case CONFIGFLAG: return configflag;
		case EHCI_A4: return a4;
	}

	if (PORTSC <= addr && addr < PORTSC + num_ports * 4) {
		return ports[(addr - PORTSC) / 4].read_status();
	}

	Logger::warning("Unknown ehci read: 0x%X", addr);
	return 0;
}

void EHCIController::write(uint32_t addr, uint32_t value) {
	if (addr == USBCMD) {
		if (value & CMD_HCRESET) {
			reset_operational();
			return;
		}

		if ((value & CMD_RS) && !(usbcmd & CMD_RS)) {
			next_microframe = clock->now() * 8000 + EmulatedClock::FREQUENCY;
		}

		// Software can only set IAAD, the controller clears it
		usbcmd = value | (usbcmd & CMD_IAAD);

		usbsts &= ~(STS_HCHALTED | STS_PSS | STS_ASS);
		if (!(usbcmd & CMD_RS)) usbsts |= STS_HCHALTED;
		if (usbcmd & CMD_PSE) usbsts |= STS_PSS;
		if (usbcmd & CMD_ASE) usbsts |= STS_ASS;
	}
	else if (addr == USBSTS) usbsts &= ~(value & 0x3F);
	else if (addr == USBINTR) usbintr = value & 0x3F;
	else if (addr == FRINDEX) frindex = value & 0x3FFF;
	else if (addr == CTRLDSSEGMENT) ctrlsegment = value;
	else if (addr == PERIODICLISTBASE) periodiclist = value & ~0xFFF;
	else if (addr == ASYNCLISTADDR) asynclist = value & ~0x1F;
	else if (addr == CONFIGFLAG) {
		configflag = value & 1;
		for (int i = 0; i < num_ports; i++) {
			ports[i].route(configflag);
		}
		update_port_changes();
	}
	else if (addr == EHCI_A4) a4 = value;
	else if (addr == EHCI_B0) {}
	else if (addr == EHCI_B4) {}
	else if (addr == EHCI_CC) {}
	else if (PORTSC <= addr && addr < PORTSC + num_ports * 4) {
		ports[(addr - PORTSC) / 4].write_status(value);
		update_port_changes();
	}
	else {
		Logger::warning("Unknown ehci write: 0x%X (0x%08X)", addr, value);
	}
}

void EHCIController::update_port_changes() {
	for (int i = 0; i < num_ports; i++) {
		if (ports[i].change) {
			ports[i].change = false;
			usbsts |= STS_PCD;
		}
	}
}

bool EHCIController::check_interrupts() {
	return usbsts & usbintr;
}

void EHCIController::update() {
	if (!(usbcmd & CMD_RS)) return;

	// One microframe is 125 us of emulated time
	if (clock->now() * 8000 >= next_microframe) {
		next_microframe += EmulatedClock::FREQUENCY;
		process_microframe();
	}
}

void EHCIController::process_microframe() {
	int frame_list_size = 1024 >> ((usbcmd >> 2) & 3);

	frindex = (frindex + 1) & 0x3FFF;
	if ((frindex & (frame_list_size * 8 - 1)) == 0) {
		usbsts |= STS_FLR;
	}

	if (usbcmd & CMD_PSE) process_periodic();
	if (usbcmd & CMD_ASE) process_async();

	// The driver may now free the structures it unlinked from the
	// asynchronous schedule
	if (usbcmd & CMD_IAAD) {
		usbcmd &= ~CMD_IAAD;
		usbsts |= STS_IAA;
	}
}

void EHCIController::process_periodic() {
	int frame_list_size = 1024 >> ((usbcmd >> 2) & 3);
	int index = (frindex >> 3) & (frame_list_size - 1);

	uint32_t link = read_le32(periodiclist + index * 4);
	for (int i = 0; i < MAX_LINKS && !(link & 1); i++) {
		uint32_t addr = link & ~0x1F;
		int type = (link >> 1) & 3;
		if (type == LINK_QH) {
			process_qh(addr, true);
		}
		else if (type == LINK_ITD || type == LINK_SITD) {
			// The driver puts an idle iTD at the head of every frame
			// [RE: IOS-USB FUN_10129d30]. Isochronous transfers (camera,
			// microphone) are not implemented.
			bool active = false;
			if (type == LINK_ITD) {
				for (int j = 1; j <= 8; j++) {
					if (read_le32(addr + j * 4) & 0x80000000) active = true;
				}
			}
			else {
				active = read_le32(addr + 12) & 0x80;
			}
			if (active && !isochronous_logged) {
				Logger::warning("EHCI isochronous transfers not implemented");
				isochronous_logged = true;
			}
		}
		link = read_le32(addr);
	}
}

void EHCIController::process_async() {
	uint32_t start = asynclist;
	uint32_t addr = start;
	for (int i = 0; i < MAX_LINKS; i++) {
		process_qh(addr, false);

		uint32_t link = read_le32(addr);
		if (link & 1) break;
		addr = link & ~0x1F;
		if (addr == start) break;
	}
}

// Queue head (EHCI 1.0 spec, 3.6): dword 0 horizontal link, 1 endpoint
// characteristics, 2 endpoint capabilities, 3 current qTD, 4-11 transfer
// overlay (next qTD, alternate next qTD, token, buffer pointers 0-4).
void EHCIController::process_qh(uint32_t addr, bool periodic) {
	uint32_t qh[12];
	for (int i = 0; i < 12; i++) {
		qh[i] = read_le32(addr + i * 4);
	}

	if (periodic) {
		int smask = qh[2] & 0xFF;
		if (!(smask & (1 << (frindex & 7)))) return;
	}

	USBDevice *device = find_device(qh[1] & 0x7F);

	// An asynchronous queue head runs all its qTDs that complete in this
	// microframe; a periodic one runs one transaction.
	bool modified = false;
	for (int i = 0; i < MAX_LINKS; i++) {
		if (!(qh[6] & QTD_ACTIVE)) {
			if (qh[6] & QTD_HALTED) break;

			uint32_t next = qh[4];
			if (next & 1) break;

			uint32_t qtd[8];
			for (int j = 0; j < 8; j++) {
				qtd[j] = read_le32((next & ~0x1F) + j * 4);
			}
			if (!(qtd[2] & QTD_ACTIVE)) break;

			// Load the qTD into the overlay. With DTC = 0 the queue head
			// keeps the data toggle.
			bool toggle_from_qtd = qh[1] & (1 << 14);
			uint32_t dt = qh[6] & QTD_DT;
			qh[3] = next & ~0x1F;
			memcpy(&qh[4], qtd, sizeof(qtd));
			if (!toggle_from_qtd) {
				qh[6] = (qh[6] & ~QTD_DT) | dt;
			}
			modified = true;
		}

		// Full and low speed devices behind a hub need split transactions
		if (((qh[1] >> 12) & 3) != 2) {
			if (!split_logged) {
				Logger::warning("EHCI split transactions not implemented");
				split_logged = true;
			}
			break;
		}
		
		USBResult result = execute_qtd(qh, device, periodic);
		if (result == USB_NAK) break;
		modified = true;
		if ((qh[6] & QTD_ACTIVE) || periodic) break;
	}
	
	// Like the hardware, write the overlay back only after a transaction
	if (modified) {
		for (int i = 3; i < 12; i++) {
			write_le32(addr + i * 4, qh[i]);
		}
	}
}

// Runs the transfer in the overlay of the queue head. On NAK nothing changes;
// otherwise the overlay and the qTD hold the result.
USBResult EHCIController::execute_qtd(uint32_t *qh, USBDevice *device, bool periodic) {
	uint32_t token = qh[6];
	int pid = (token >> 8) & 3;
	uint32_t total = (token >> 16) & 0x7FFF;
	int page = (token >> 12) & 7;
	uint32_t offset = qh[7] & 0xFFF;

	int endpoint = (qh[1] >> 8) & 0xF;
	uint32_t max_packet = (qh[1] >> 16) & 0x7FF;
	if (max_packet == 0) max_packet = 1;

	uint32_t length = total;
	if (periodic) {
		int mult = std::max<int>(1, qh[2] >> 30);
		length = std::min(total, max_packet * mult);
	}

	// Physical address of byte i of the transfer: buffer pointer pages
	// (dwords 7-11 of the queue head)
	auto buffer_address = [&](uint32_t i) {
		uint32_t pos = offset + i;
		int index = page + pos / 0x1000;
		if (index > 4) return 0u;
		return (qh[7 + index] & ~0xFFF) + (pos & 0xFFF);
	};

	USBResult result;
	uint32_t transferred = 0;
	if (!device) {
		result = USB_NO_RESPONSE;
	}
	else if (pid == PID_IN) {
		Buffer data;
		result = device->in(endpoint, &data, length);
		if (result == USB_ACK) {
			transferred = std::min<uint32_t>(data.size(), length);
			for (uint32_t i = 0; i < transferred; i++) {
				physmem->write<uint8_t>(buffer_address(i), data.get()[i]);
			}
		}
	}
	else {
		Buffer data(length);
		for (uint32_t i = 0; i < length; i++) {
			data.get()[i] = physmem->read<uint8_t>(buffer_address(i));
		}

		if (pid == PID_SETUP) {
			if (length != 8) {
				Logger::warning("EHCI setup packet has invalid size: %i", length);
				result = USB_STALL;
			}
			else {
				result = device->setup(USBSetupPacket::parse(data.get()));
			}
		}
		else {
			result = device->out(endpoint, data);
		}
		transferred = length;
	}

	if (result == USB_NAK) {
		return USB_NAK;
	}

	uint32_t qtd_addr = qh[3];

	if (result != USB_ACK) {
		// STALL halts the queue; no answer at all is a transaction error
		token &= ~QTD_ACTIVE;
		token |= QTD_HALTED;
		if (result == USB_NO_RESPONSE) token |= QTD_XACTERR;
		usbsts |= STS_USBERRINT;
		if (token & QTD_IOC) usbsts |= STS_USBINT;
	}
	else {
		uint32_t packets = std::max<uint32_t>(1, (transferred + max_packet - 1) / max_packet);
		if (packets & 1) token ^= QTD_DT;

		total -= transferred;
		offset += transferred;
		page += offset / 0x1000;
		offset &= 0xFFF;

		bool short_packet = pid == PID_IN && transferred < length;
		if (total == 0 || short_packet) {
			token &= ~QTD_ACTIVE;
			if (token & QTD_IOC) usbsts |= STS_USBINT;
			if (short_packet) {
				// EHCI 1.0 spec, 4.15.1.2: a short packet also raises USBINT
				usbsts |= STS_USBINT;
				if (!(qh[5] & 1)) qh[4] = qh[5] & ~0x1F;
			}
		}
		token = (token & ~(0x7FFF << 16) & ~(7 << 12)) | (total << 16) | ((page & 7) << 12);
		qh[7] = (qh[7] & ~0xFFF) | offset;
	}

	qh[6] = token;

	// Write the results back to the qTD
	write_le32(qtd_addr + 8, token);
	write_le32(qtd_addr + 12, qh[7]);

	return result;
}

USBDevice *EHCIController::find_device(int address) {
	for (int i = 0; i < num_ports; i++) {
		USBDevice *device = ports[i].enabled_device();
		if (device && device->address() == address) {
			return device;
		}
	}
	return nullptr;
}

uint32_t EHCIController::read_le32(uint32_t addr) {
	return Endian::swap32(physmem->read<uint32_t>(addr));
}

void EHCIController::write_le32(uint32_t addr, uint32_t value) {
	physmem->write<uint32_t>(addr, Endian::swap32(value));
}
