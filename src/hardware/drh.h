
#pragma once

#include "hardware/usb.h"

#include <deque>
#include <mutex>
#include <vector>
#include <cstdint>


class EmulatedClock;


// Controls of a GamePad, set by the host (debugger commands)
struct DRCInput {
	// Button bits as in VPADStatus.hold:
	// 0x8000 A, 0x4000 B, 0x2000 X, 0x1000 Y, 0x800 left, 0x400 right,
	// 0x200 up, 0x100 down, 0x80 ZL, 0x40 ZR, 0x20 L, 0x10 R, 0x8 plus,
	// 0x4 minus, 0x2 home, 0x10000 right stick, 0x20000 left stick, 0x40000 TV
	uint32_t buttons;

	// Left x, left y, right x, right y, from -1 to 1 (up and right positive)
	float sticks[4];

	// Touch screen: touched, and the position from 0 to 1 (left to right, top
	// to bottom of the GamePad screen)
	bool touch;
	float touch_x, touch_y;
};


// The DRH is the chip in the console that talks to the GamePads (DRC) over
// radio. For IOSU it is a high speed USB device on EHCI-2: IOS-PAD binds
// ccr_hid to every HID interface (at most two, one per DRC) and ccr_cdc to a
// CDC data interface with a bulk IN and a bulk OUT endpoint
// [RE: IOS-PAD __ccr_hid_attach_add_interface 11f5905c,
// __ccr_cdc_attach_add_interface 11f56674, ccr_cdc_classdrv_reg 11f5632c].
// Every interrupt IN transfer of a HID interface carries the 128 byte input
// report of one DRC, which IOS-PAD copies unchanged to the PPC.
//
// The CDC interface carries the command protocol of the DRH firmware (see
// drh.cpp). The emulated DRH answers it like a DRH with one GamePad (DRC 0)
// that is connected from the start.
class DRHDevice : public USBDevice {
public:
	enum Endpoint {
		EP_CDC_IN = 1,
		EP_CDC_OUT = 2,
		EP_HID0_IN = 3,
		EP_HID1_IN = 4
	};

	DRHDevice(EmulatedClock *clock);

	void reset();
	Speed speed();

	// Called by the host, may run on another thread than the emulation.
	// press() holds the buttons for a short time only.
	DRCInput input();
	void set_input(const DRCInput &input);
	void press(uint32_t buttons);

protected:
	Buffer get_descriptor(int type, int index);
	USBResult control_request(const USBSetupPacket &packet, Buffer *data);

	USBResult endpoint_in(int endpoint, Buffer *data, uint32_t max_length);
	USBResult endpoint_out(int endpoint, Buffer data);

private:
	typedef std::vector<uint8_t> Bytes;

	void process_cdc_message(Buffer data);
	bool process_cdc_request(int target, int service, int method, Bytes &payload, Bytes *response);

	Bytes firmware_version(int target);
	Bytes system_info(int target);
	Bytes station_list();
	Bytes uic_eeprom();

	Bytes input_report();
	static void touch_samples(float x, float y, uint8_t *samples);

	std::deque<Bytes> cdc_messages;

	std::mutex input_mutex;
	DRCInput drc_input;
	uint32_t pressed_buttons;
	uint64_t press_end;

	uint64_t next_report;
	uint16_t report_sequence;

	EmulatedClock *clock;
};
