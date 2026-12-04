#pragma once

#include "hardware/sata.h"

#include <cstdint>


class EmulatedClock;


// The optical disc drive (ODD) of the Wii U, an ATAPI device on port 0 of the
// AHCI controller. IOS-FS (AHCI driver ahci_drv_*.c, disc manager ODM
// odm_*.c) only uses vendor specific packet commands and REQUEST SENSE
// [RE: FS_ahciDrvAtapi* 107be54c-107bf620]. The emulated drive is a retail
// drive without a disc: it answers the commands that ODM sends until it
// reaches ODM_STATE_NO_DISC, like the drive of a retail console without a
// disc.
class ODDDevice : public SATADevice {
public:
	enum Command {
		ATAPI_REQUEST_SENSE = 0x03,
		ATAPI_AUTHENTICATE = 0xF1,
		ATAPI_START_STOP_UNIT = 0xF2,
		ATAPI_READ = 0xF3,
		ATAPI_TEST_UNIT_READY = 0xF4,
		ATAPI_INQUIRY = 0xF5,
		ATAPI_FREC = 0xFB
	};

	enum SenseKey {
		SENSE_NO_SENSE = 0,
		SENSE_NOT_READY = 2,
		SENSE_ILLEGAL_REQUEST = 5,
		SENSE_UNIT_ATTENTION = 6
	};

	ODDDevice(EmulatedClock *clock);

	void reset();
	uint32_t signature();
	bool busy();

	ATAStatus command(const uint8_t *fis, Buffer data_out, Buffer *data_in);
	ATAStatus packet(const uint8_t *cdb, Buffer data_out, Buffer *data_in);

	// Disc slot: without a disc the cover switch reads open
	bool disc_present();

private:
	ATAStatus good();
	ATAStatus check_condition(int key, int asc, int ascq);

	ATAStatus request_sense(const uint8_t *cdb, Buffer *data_in);
	ATAStatus authenticate(const uint8_t *cdb, Buffer data_out, Buffer *data_in);
	ATAStatus start_stop_unit(const uint8_t *cdb);
	ATAStatus inquiry(Buffer *data_in);
	ATAStatus frec(const uint8_t *cdb);

	Buffer random_bytes(size_t size);

	EmulatedClock *clock;

	uint64_t ready_time;

	bool sense_valid;
	uint8_t sense_key;
	uint8_t sense_asc;
	uint8_t sense_ascq;

	uint32_t random_state;
};
