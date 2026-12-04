#pragma once

#include <cstdint>


class ODDDevice;


// Disc interface registers at 0x0D006000. On Latte they belong to the
// DI2SATA bridge that connects the Wii style disc interface to the drive on
// the SATA port; IOS-FS names them DI2SATA_SR_IDX, DI2SATA_CVR and
// DI2SATA_CR [RE: FS_ahciDrvPrintRegisters 107bf768]. IOS-FS only reads the
// cover bit to find out whether there is a disc in the slot
// [RE: FSODM_GetDICoverState 107be500]. DI commands (DICR TSTART) are not
// emulated.
//
// Only the ARM (IOSU) accesses the registers.
class DIController {
public:
	enum Register {
		DI_SR = 0xD006000,
		DI_CVR = 0xD006004,
		DI_CR = 0xD00601C
	};

	DIController(ODDDevice *drive);

	void reset();

	uint32_t read(uint32_t addr);
	void write(uint32_t addr, uint32_t value);

private:
	ODDDevice *drive;

	uint32_t sr;
	uint32_t cvr;
};
