
#include "hardware/odd.h"
#include "hardware/clock.h"

#include "common/logger.h"

#include <cstring>


// After a reset the drive keeps BSY set for about 0.5 s: on a retail
// console "link ready" (after the HBA reset) and "device ready" (BSY clear)
// are 0.5 s apart [V: AHCI_DRV trace in the syslog of a retail console].
static const uint64_t SPIN_UP_TIME = EmulatedClock::FREQUENCY / 2;

// ATAPI signature (ATA8-ACS, table 184)
static const uint32_t ATAPI_SIGNATURE = 0xEB140101;

// Answer to the vendor INQUIRY (0x20 bytes), read from the ODM context of a
// retail console (ODMContext +0x40964) [B]. Byte 2 is the vendor and byte 3
// the device: ODM accepts vendor 0 with device 4 or 5 as a retail drive
// [RE: FSODM_AdvanceStateMachine 10736fc0, ODM_STATE_INITIAL]. Bytes 4-7
// are a date.
static const uint8_t inquiry_data[0x20] = {
	0x00, 0x00, 0x00, 0x04, 0x20, 0x13, 0x08, 0x21,
	0x41, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// Vendor specific bytes 0x12-0x15 of the sense data. ODM reads byte 0x12 as
// the disc type (1 Wii U, 2 Wii, 0x10 cleaning disc) and byte 0x14 as the
// drive state (0 disc ready, 1 no disc, 2/6 becoming ready, 4 motor
// stopped); byte 0x13 = 1 asks ODM to load a disc that is in the slot
// [RE: FSODM_AdvanceStateMachine, FSODM_AdvanceNoDisc 10736ae4].
enum SenseDriveState {
	DRIVE_STATE_DISC_READY = 0,
	DRIVE_STATE_NO_DISC = 1
};


ODDDevice::ODDDevice(EmulatedClock *clock) {
	this->clock = clock;
}

void ODDDevice::reset() {
	ready_time = clock->now() + SPIN_UP_TIME;

	// Power on or bus reset: the first REQUEST SENSE reports it [V]
	sense_valid = true;
	sense_key = SENSE_UNIT_ATTENTION;
	sense_asc = 0x29;
	sense_ascq = 0;

	random_state = 0x0DD0DD01;
}

uint32_t ODDDevice::signature() {
	return ATAPI_SIGNATURE;
}

bool ODDDevice::busy() {
	return clock->now() < ready_time;
}

bool ODDDevice::disc_present() {
	return false;
}

ATAStatus ODDDevice::good() {
	ATAStatus status;
	status.status = ATAStatus::STATUS_DRDY | ATAStatus::STATUS_DSC;
	status.error = 0;
	return status;
}

// CHECK CONDITION: ERR in the status register, the sense key in bits 4-7 of
// the error register (ATA8-ACS, 7.18.4). The AHCI driver hands the error
// register to ODM as "senseKey" [RE: FS_ahciDrvProcessCompletedTxns 107c7b70].
ATAStatus ODDDevice::check_condition(int key, int asc, int ascq) {
	sense_valid = true;
	sense_key = key;
	sense_asc = asc;
	sense_ascq = ascq;

	ATAStatus status;
	status.status = ATAStatus::STATUS_DRDY | ATAStatus::STATUS_DSC | ATAStatus::STATUS_ERR;
	status.error = key << 4;
	return status;
}

ATAStatus ODDDevice::command(const uint8_t *fis, Buffer data_out, Buffer *data_in) {
	// A packet device aborts IDENTIFY DEVICE (ATA8-ACS, 7.16)
	if (fis[2] != ATA_IDENTIFY_DEVICE) {
		Logger::warning("ODD: unknown ATA command 0x%02X", fis[2]);
	}

	ATAStatus status;
	status.status = ATAStatus::STATUS_DRDY | ATAStatus::STATUS_ERR;
	status.error = 0x04; // ABRT
	return status;
}

ATAStatus ODDDevice::packet(const uint8_t *cdb, Buffer data_out, Buffer *data_in) {
	switch (cdb[0]) {
		case ATAPI_REQUEST_SENSE: return request_sense(cdb, data_in);
		case ATAPI_AUTHENTICATE: return authenticate(cdb, data_out, data_in);
		case ATAPI_START_STOP_UNIT: return start_stop_unit(cdb);
		case ATAPI_INQUIRY: return inquiry(data_in);
		case ATAPI_FREC: return frec(cdb);

		case ATAPI_READ:
		case ATAPI_TEST_UNIT_READY:
			if (!disc_present()) {
				return check_condition(SENSE_NOT_READY, 0x3A, 0); // medium not present
			}
			break;
	}

	Logger::warning("ODD: unknown packet command 0x%02X", cdb[0]);
	return check_condition(SENSE_ILLEGAL_REQUEST, 0x20, 0); // invalid command operation code
}

// Fixed format sense data (SPC-3, 4.5.3), 0x20 bytes with the vendor
// specific drive state. ODM always asks for 0x20 bytes and checks the
// transfer size [RE: FS_ahciDrvAtapiCfRequestSense 107beca0].
ATAStatus ODDDevice::request_sense(const uint8_t *cdb, Buffer *data_in) {
	uint8_t data[0x20] = {0};
	data[0] = 0x70; // current error, fixed format
	data[7] = sizeof(data) - 8; // additional sense length
	if (sense_valid) {
		data[2] = sense_key;
		data[12] = sense_asc;
		data[13] = sense_ascq;
	}
	else if (!disc_present()) {
		// Without a pending error the drive reports why it is not ready [V]
		data[2] = SENSE_NOT_READY;
		data[12] = 0x3A;
	}
	data[0x14] = disc_present() ? DRIVE_STATE_DISC_READY : DRIVE_STATE_NO_DISC;
	sense_valid = false;

	size_t length = cdb[4] < sizeof(data) ? cdb[4] : sizeof(data);
	*data_in = Buffer(data, length, Buffer::CreateCopy);
	return good();
}

// Drive authentication, four stages selected by byte 1
// [RE: FSODM_methodPoweronAuth 10739bf0, FS_ahciDrvAtapiAuthenticate 107be79c]:
// 0: the drive sends a 0x20 byte challenge, 1: the console sends its answer,
// 2: the drive sends its 16 byte random value, 3: the console sends its
// random value. Both sides derive the session key for the bus encryption
// from the two random values. The emulated drive does not check the answer
// of stage 1: it has no drive key, and a retail drive accepts the answer of
// its own console.
ATAStatus ODDDevice::authenticate(const uint8_t *cdb, Buffer data_out, Buffer *data_in) {
	switch (cdb[1]) {
		case 0:
			*data_in = random_bytes(0x20);
			return good();

		case 2: {
			// Bytes 0x10-0x1F read 0xEE on a retail console (ODMContext
			// +0x40080, behind the 16 byte random value) [B]
			uint8_t data[0x20];
			memset(data, 0xEE, sizeof(data));
			random_bytes(0x10).read(data, 0, 0x10);
			*data_in = Buffer(data, sizeof(data), Buffer::CreateCopy);
			return good();
		}

		case 1:
		case 3:
			return good();
	}

	Logger::warning("ODD: unknown authentication stage %i", cdb[1]);
	return check_condition(SENSE_ILLEGAL_REQUEST, 0x24, 0); // invalid field in command packet
}

// Byte 1: bit 0 immediate, bits 1-4 the operation; 0x0E loads a disc from
// the slot, 0x16 runs a cleaning disc [RE: FS_ahciDrvAtapiCFStartStopUnit 107bf620].
ATAStatus ODDDevice::start_stop_unit(const uint8_t *cdb) {
	int operation = cdb[1] & 0x1E;
	if ((operation == 0x0E || operation == 0x16) && !disc_present()) {
		return check_condition(SENSE_NOT_READY, 0x3A, 0);
	}
	return good();
}

ATAStatus ODDDevice::inquiry(Buffer *data_in) {
	*data_in = Buffer((void *)inquiry_data, sizeof(inquiry_data), Buffer::CreateCopy);
	return good();
}

// FREC commands, byte 1 selects the operation. 0x02 and 0x12 set up the
// preload cache, ODM sends 0x02 after the authentication
// [RE: atapiCfFrecReadSpecial 107bf2b8, FUN_107393a0]. Reading (0x00) and
// writing (0x10) the FREC data are not emulated.
ATAStatus ODDDevice::frec(const uint8_t *cdb) {
	if (cdb[1] == 0x02 || cdb[1] == 0x12) {
		return good();
	}

	Logger::warning("ODD: unknown FREC command 0x%02X", cdb[1]);
	return check_condition(SENSE_ILLEGAL_REQUEST, 0x24, 0);
}

// Random values of the authentication. A fixed xorshift sequence keeps runs
// reproducible [V].
Buffer ODDDevice::random_bytes(size_t size) {
	Buffer buffer(size);
	uint8_t *data = buffer.get();
	for (size_t i = 0; i < size; i++) {
		random_state ^= random_state << 13;
		random_state ^= random_state >> 17;
		random_state ^= random_state << 5;
		data[i] = random_state;
	}
	return buffer;
}
