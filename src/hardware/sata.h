#pragma once

#include "common/buffer.h"

#include <cstdint>


// Status and error register of an ATA device after a command, as the device
// reports them in its Device to Host register FIS (ATA8-ACS, 6.1 and 6.2).
struct ATAStatus {
	enum Status {
		STATUS_ERR = 0x01,
		STATUS_DRQ = 0x08,
		STATUS_DSC = 0x10,
		STATUS_DRDY = 0x40,
		STATUS_BSY = 0x80
	};

	uint8_t status;
	uint8_t error;
};


// A device on a SATA port as seen by the host controller. The controller
// fetches the commands from memory and moves the data, the device executes
// them.
class SATADevice {
public:
	enum Command {
		ATA_IDENTIFY_DEVICE = 0xEC,
		ATA_PACKET = 0xA0
	};

	virtual ~SATADevice() {}

	// COMRESET or software reset: the device restarts and reports its
	// signature (ATA8-ACS, 9.12)
	virtual void reset() = 0;
	virtual uint32_t signature() = 0;

	// The device sets BSY until it accepts commands, e.g. while it spins up
	// after a reset
	virtual bool busy() = 0;

	// ATA command other than PACKET. 'fis' is the Host to Device register FIS.
	virtual ATAStatus command(const uint8_t *fis, Buffer data_out, Buffer *data_in) = 0;

	// PACKET command of an ATAPI device. 'cdb' is the 16 byte command packet.
	// data_out holds the data of a write command (empty otherwise). The
	// device stores the data of a read command in data_in.
	virtual ATAStatus packet(const uint8_t *cdb, Buffer data_out, Buffer *data_in) = 0;
};
