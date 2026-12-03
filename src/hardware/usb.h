
#pragma once

#include "common/buffer.h"

#include <cstdint>


enum USBVendor {
	VENDOR_NINTENDO = 0x57E
};

enum USBNintendoProduct {
	NINTENDO_BLUETOOTH = 0x305
};


// USB 2.0 spec, 9.3. Multi-byte fields are little endian on the bus.
struct USBSetupPacket {
	uint8_t type;
	uint8_t request;
	uint16_t value;
	uint16_t index;
	uint16_t length;

	static USBSetupPacket parse(const uint8_t *bytes);
};


// How the device answers a transaction on the bus.
enum USBResult {
	USB_ACK,
	USB_NAK,
	USB_STALL,
	USB_NO_RESPONSE
};


// A USB device as seen by a host controller. The base class implements the
// default control pipe (endpoint 0) with the standard requests of the USB 2.0
// spec, chapter 9. A device class provides its descriptors and answers class
// and vendor requests and the transfers on its other endpoints.
class USBDevice {
public:
	enum Request {
		GET_STATUS = 0,
		CLEAR_FEATURE = 1,
		SET_FEATURE = 3,
		SET_ADDRESS = 5,
		GET_DESCRIPTOR = 6,
		GET_CONFIGURATION = 8,
		SET_CONFIGURATION = 9,
		GET_INTERFACE = 0xA,
		SET_INTERFACE = 0xB
	};

	enum Descriptor {
		DEVICE = 1,
		CONFIGURATION = 2,
		STRING = 3,
		INTERFACE = 4,
		ENDPOINT = 5
	};

	enum Speed {
		SPEED_LOW, SPEED_FULL, SPEED_HIGH
	};

	virtual ~USBDevice() {}

	// Bus reset (port reset): back to the default state with address 0.
	virtual void reset();

	virtual Speed speed() = 0;

	int address();

	// Transactions addressed to this device. An IN transaction returns at
	// most max_length bytes.
	USBResult setup(const USBSetupPacket &packet);
	USBResult in(int endpoint, Buffer *data, uint32_t max_length);
	USBResult out(int endpoint, Buffer data);

protected:
	virtual Buffer get_descriptor(int type, int index) = 0;

	// Class and vendor requests on the default control pipe. For a request
	// with an OUT data stage, data holds the received data; for an IN data
	// stage, the response goes into data.
	virtual USBResult control_request(const USBSetupPacket &packet, Buffer *data);

	virtual void set_configuration(int value);
	virtual void set_interface(int interface, int alternate);

	// Transfers on the endpoints other than endpoint 0.
	virtual USBResult endpoint_in(int endpoint, Buffer *data, uint32_t max_length);
	virtual USBResult endpoint_out(int endpoint, Buffer data);

	int configuration;

private:
	enum ControlStage {
		CONTROL_IDLE,
		CONTROL_DATA_IN,
		CONTROL_DATA_OUT,
		CONTROL_STATUS_IN,
		CONTROL_STATUS_OUT
	};

	USBResult standard_request(const USBSetupPacket &packet, Buffer *data);
	USBResult process_request();

	int device_address;
	int pending_address;

	ControlStage control_stage;
	USBSetupPacket control_packet;
	Buffer control_data;
	uint32_t control_offset;
};


// A device that only enumerates (vendor specific class, no interfaces).
// The OHCI root hubs report one on every port.
class USBDummyDevice : public USBDevice {
public:
	Speed speed();

protected:
	Buffer get_descriptor(int type, int index);
};
