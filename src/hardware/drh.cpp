
#include "hardware/drh.h"

#include "hardware/clock.h"

#include "common/logger.h"

#include <algorithm>


// Report descriptor of the HID interfaces [V]: IOS-PAD does not read it
// (ccr_hid only checks the interface class), so it only declares one vendor
// defined 128 byte input report.
static const uint8_t hid_report_descriptor[] = {
	0x06, 0x00, 0xFF, // Usage Page (vendor defined)
	0x09, 0x01, // Usage (1)
	0xA1, 0x01, // Collection (application)
	0x15, 0x00, // Logical Minimum (0)
	0x26, 0xFF, 0x00, // Logical Maximum (255)
	0x75, 0x08, // Report Size (8)
	0x96, 0x80, 0x00, // Report Count (128)
	0x09, 0x01, // Usage (1)
	0x81, 0x02, // Input (data, variable, absolute)
	0xC0 // End Collection
};

// USB ID 057e:0341 [R: linux-wiiu hid-wiiu-drc]; IOS-PAD does not check it.
static const uint8_t device_descriptor[] = {
	18, USBDevice::DEVICE,
	0x00, 0x02, // bcdUSB 2.00
	0, 0, 0, // class defined by the interfaces
	64, // bMaxPacketSize0
	0x7E, 0x05, // idVendor
	0x41, 0x03, // idProduct
	0x00, 0x01, // bcdDevice [V]
	0, 0, 0, // no strings
	1 // bNumConfigurations
};

// One configuration: the CDC data interface and two HID interfaces. The
// interface and endpoint numbers are [V]; IOS-PAD only looks at the classes
// and endpoint types.
static const uint8_t configuration_descriptor[] = {
	9, USBDevice::CONFIGURATION,
	9 + 23 + 2 * 25, 0, // wTotalLength
	3, // bNumInterfaces
	1, // bConfigurationValue
	0, // iConfiguration
	0x80, // bmAttributes: bus powered
	250, // bMaxPower (500 mA) [V]

	// Interface 0: CDC data, bulk IN and bulk OUT
	9, USBDevice::INTERFACE, 0, 0, 2, 0x0A, 0, 0, 0,
	7, USBDevice::ENDPOINT, 0x80 | DRHDevice::EP_CDC_IN, 2, 0x00, 0x02, 0,
	7, USBDevice::ENDPOINT, DRHDevice::EP_CDC_OUT, 2, 0x00, 0x02, 0,

	// Interface 1: HID, DRC 0
	9, USBDevice::INTERFACE, 1, 0, 1, 3, 0, 0, 0,
	9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof(hid_report_descriptor), 0,
	7, USBDevice::ENDPOINT, 0x80 | DRHDevice::EP_HID0_IN, 3, 0x80, 0x00, 4,

	// Interface 2: HID, DRC 1
	9, USBDevice::INTERFACE, 2, 0, 1, 3, 0, 0, 0,
	9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof(hid_report_descriptor), 0,
	7, USBDevice::ENDPOINT, 0x80 | DRHDevice::EP_HID1_IN, 3, 0x80, 0x00, 4
};


// CDC protocol of the DRH firmware
// [RE: IOS-PAD ccr_cdc_serialise_cmd_header 11f55544, FUN_11f555f0,
// __ccr_cdc_async_read_complete 11f55fe4]. Every message starts with a
// 12 byte big endian header, followed by the payload:
//
//   0      magic 0x7E
//   1      version 1
//   2..3   transaction id << 4, bit 3 always set by the console
//   4      fragment id
//   5      bits 0-1: type (0 request, 1 response, 2 indication)
//          bits 2-4: source, bits 5-7: target
//          (0 console, 1 DRH, 2 DRC 0, 3 DRC 1)
//   6      service
//   7      method
//   8..9   error code
//   10..11 payload size
//
// A response repeats the transaction word, the service and the method, comes
// from the target of the request and has the payload size the console
// expects for the method. The DRH sends indications on its own, e.g. method
// 2/3 when a DRC associates.
enum CDCType {
	CDC_REQUEST = 0,
	CDC_RESPONSE = 1,
	CDC_INDICATION = 2
};

enum CDCTarget {
	CDC_CONSOLE = 0,
	CDC_DRH = 1,
	CDC_DRC0 = 2,
	CDC_DRC1 = 3
};

static const int CDC_HEADER_SIZE = 12;

// Error code for a method that the emulated DRH does not implement [V]
static const int CDC_ERROR_UNSUPPORTED = 1;

// Payload sizes of the responses, as the request functions of IOS-PAD expect
// them for a DRH with CDC version 0x00080000 [RE: IOS-PAD 11f4ff9c-11f51f58,
// 11f55a34-11f55dd0, 11f56b60-11f56de0, 11f570cc-11f57c48]. Methods that are
// missing are not supported by the emulated DRH, among them the firmware
// update (service 0, methods 2-4).
struct CDCMethod {
	uint8_t service;
	uint8_t method;
	uint16_t response_size;
};

static const CDCMethod cdc_methods[] = {
	{0, 0x00, 8}, {0, 0x01, 0}, {0, 0x05, 0}, {0, 0x09, 0}, {0, 0x0A, 4},
	{0, 0x0F, 4}, {0, 0x13, 0}, {0, 0x14, 0},

	{1, 0x00, 0}, {1, 0x01, 0}, {1, 0x02, 0}, {1, 0x03, 0xB0}, {1, 0x04, 0xD},
	{1, 0x06, 1}, {1, 0x07, 0}, {1, 0x08, 0x10},

	{2, 0x00, 0}, {2, 0x01, 7}, {2, 0x02, 0x37}, {2, 0x04, 0}, {2, 0x05, 0},
	{2, 0x06, 0}, {2, 0x07, 0}, {2, 0x08, 4}, {2, 0x0A, 0}, {2, 0x0C, 0x110},
	{2, 0x0D, 0}, {2, 0x0E, 1}, {2, 0x0F, 0xC},

	{3, 0x00, 0}, {3, 0x01, 0x2A}, {3, 0x02, 0x10}, {3, 0x03, 0xD}, {3, 0x04, 0x98},
	{3, 0x05, 0x1C0}, {3, 0x06, 2}, {3, 0x07, 0x1B}, {3, 0x08, 0x24}, {3, 0x09, 0x6C},

	{4, 0x00, 0}, {4, 0x02, 0}, {4, 0x03, 0}, {4, 0x04, 0x1C}, {4, 0x05, 1},
	{4, 0x06, 1}, {4, 0x07, 2}, {4, 0x09, 4}, {4, 0x0A, 0}, {4, 0x0B, 1},
	{4, 0x0C, 4}, {4, 0x0F, 0}, {4, 0x10, 2}, {4, 0x12, 0}, {4, 0x13, 0x77},
	{4, 0x14, 0}, {4, 0x15, 0}, {4, 0x16, 0}, {4, 0x18, 2}, {4, 0x19, 0xC},
	{4, 0x1B, 0}, {4, 0x1C, 4}, {4, 0x1E, 0}, {4, 0x1F, 0x100}, {4, 0x20, 0},
	{4, 0x21, 0},

	{5, 0x01, 0}, {5, 0x02, 0}, {5, 0x03, 1}, {5, 0x04, 0}, {5, 0x06, 0x304},
	{5, 0x07, 2}, {5, 0x08, 0}, {5, 0x09, 1}, {5, 0x0A, 0}, {5, 0x0B, 1},
	{5, 0x0C, 0}, {5, 0x0D, 0}, {5, 0x0E, 0}, {5, 0x0F, 5}, {5, 0x12, 0},
	{5, 0x13, 0}, {5, 0x14, 0}, {5, 0x15, 1}, {5, 0x16, 0}, {5, 0x17, 0},
	{5, 0x18, 0}, {5, 0x19, 0}, {5, 0x1A, 0xD}, {5, 0x1B, 0}, {5, 0x1D, 0},
	{5, 0x1E, 0}
};

// Versions of the DRH in a retail console [HW: IOS-PAD syslog of a console
// with system 5.5.x: "DRH chip revision 00000040", "DRH firmware version
// 190c0117", "DRH cdc version 00080000", "DRH wifi module id a8e502d0",
// "DRH SPL id 00001cdc"]. The firmware version of the DRC is [V].
static const uint32_t DRH_CHIP_REVISION = 0x40;
static const uint32_t DRH_FIRMWARE_VERSION = 0x190C0117;
static const uint32_t DRH_CDC_VERSION = 0x00080000;
static const uint32_t DRH_WIFI_MODULE_ID = 0xA8E502D0;
static const uint32_t DRH_SPL_ID = 0x1CDC;
static const uint32_t DRC_FIRMWARE_VERSION = 0x190C0117;

// DRH mode as IOS-PAD sets it for normal operation (0xFF); 3 is shutdown
// and 4 is ECO mode [RE: IOS-PAD FUN_11f51024, FUN_11f50d78]
static const uint8_t DRH_MODE_NORMAL = 0xFF;

// MAC addresses of the radio [V]: locally administered addresses
static const uint8_t drh_mac_address[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
static const uint8_t drc_mac_address[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};

// Input reports. A DRC sends about 180 reports per second
// [R: libdrc, "input reports at ~180Hz"]; the period is in emulated time.
static const uint64_t REPORT_PERIOD = EmulatedClock::FREQUENCY / 180;

// How long press() holds buttons [V]: long enough for VPAD, which samples
// every 1 ms, and for games that read at 60 Hz
static const uint64_t PRESS_DURATION = EmulatedClock::FREQUENCY / 10;

// Raw stick values: vpadbase takes the first value after the attach as the
// center [RE: vpadbase FUN_0200371c] and the cross stick emulation of vpad
// treats 0x397 as the full deflection [RE: vpad FUN_02006858]. The center
// and the direction of the axes (larger values for up and right) are [V].
static const int STICK_CENTER = 0x800;
static const int STICK_RANGE = 0x397;

// Battery level in byte 5 of a report [V]
static const uint8_t DRC_BATTERY = 0x60;

// Touch screen calibration in the UIC EEPROM of the DRC
// [RE: vpadbase FUN_02002b7c, VPADBASEGetCalibrationData 020032bc; vpad
// debug __VPADInitTP 0200853c, VPADCalcTPCalibrationParam 02008324]: eight little
// endian halfwords at 0x244 and their CRC16 at 0x254 (a copy at 0x153 is
// used when the CRC does not match). Two screen points in 854x480 units,
// which vpad scales by 1.4988 and 1.5 to 1280x720, and the raw touch values
// at these points. vpad mirrors the raw y (0xFFF - y) before it uses it.
// The emulated GamePad is calibrated at 10 % and 90 % of the screen [V]:
// the raw values are then about 3.2 per pixel.
static const int EEPROM_TP_CALIBRATION = 0x244;
static const int TP_SCREEN_X1 = 85, TP_SCREEN_Y1 = 48; // 127, 72 in pixels
static const int TP_SCREEN_X2 = 769, TP_SCREEN_Y2 = 432; // 1152, 648 in pixels
static const int TP_RAW_X1 = 409, TP_RAW_Y1 = 0xFFF - 409;
static const int TP_RAW_X2 = 3686, TP_RAW_Y2 = 0xFFF - 3686;

// The UIC EEPROM response (5/6, 0x304 bytes): nsysccr caches it and
// CCRCFGGetCachedEeprom reads the EEPROM from offset 4 of the response
// [RE: nsysccr CCRCDCPerGetUicEepromEx 0200273c (request 0x1FA), FUN_02003a10,
// CCRCFGGetCachedEeprom 0200445c]
static const int UIC_EEPROM_OFFSET = 4;

// Pressure of a touch [V]: vpad ignores a touch below 0x29
// [RE: vpad debug __VPADReadTP 02008d94]
static const int TP_PRESSURE = 0x100;

static void write_be16(std::vector<uint8_t> &bytes, size_t offset, uint16_t value) {
	bytes[offset] = value >> 8;
	bytes[offset + 1] = value;
}

static void write_le16(std::vector<uint8_t> &bytes, size_t offset, uint16_t value) {
	bytes[offset] = value;
	bytes[offset + 1] = value >> 8;
}

// CRC16 of the EEPROM blocks: reflected polynomial 0x8408, start value
// 0xFFFF [RE: nsysccr CCRCDCCalcCRC16 02002eac]
static uint16_t eeprom_crc16(const uint8_t *data, size_t size) {
	uint32_t crc = 0xFFFF;
	for (size_t i = 0; i < size; i++) {
		crc ^= data[i];
		for (int bit = 0; bit < 8; bit++) {
			crc = crc & 1 ? (crc >> 1) ^ 0x8408 : crc >> 1;
		}
	}
	return crc;
}

static void write_be32(std::vector<uint8_t> &bytes, size_t offset, uint32_t value) {
	bytes[offset] = value >> 24;
	bytes[offset + 1] = value >> 16;
	bytes[offset + 2] = value >> 8;
	bytes[offset + 3] = value;
}


DRHDevice::DRHDevice(EmulatedClock *clock) {
	this->clock = clock;
	drc_input = DRCInput();
	pressed_buttons = 0;
	press_end = 0;
	next_report = 0;
	report_sequence = 0;
}

void DRHDevice::reset() {
	USBDevice::reset();
	cdc_messages.clear();
	next_report = 0;
	report_sequence = 0;
}

USBDevice::Speed DRHDevice::speed() {
	return SPEED_HIGH;
}

Buffer DRHDevice::get_descriptor(int type, int index) {
	if (type == DEVICE) {
		return Buffer((void *)device_descriptor, sizeof(device_descriptor), Buffer::CreateCopy);
	}
	if (type == CONFIGURATION && index == 0) {
		return Buffer((void *)configuration_descriptor, sizeof(configuration_descriptor), Buffer::CreateCopy);
	}
	return Buffer();
}

USBResult DRHDevice::control_request(const USBSetupPacket &packet, Buffer *data) {
	// HID class (HID 1.11 spec, 7.1 and 7.2)
	if (packet.type == 0x81 && packet.request == GET_DESCRIPTOR && (packet.value >> 8) == 0x22) {
		*data = Buffer((void *)hid_report_descriptor, sizeof(hid_report_descriptor), Buffer::CreateCopy);
		return USB_ACK;
	}
	if (packet.type == 0x21 && packet.request == 0x0A) { // SET_IDLE
		return USB_ACK;
	}

	Logger::warning("Unknown DRH request: 0x%02X/%i (value 0x%X, index %i)",
		packet.type, packet.request, packet.value, packet.index);
	return USB_STALL;
}

USBResult DRHDevice::endpoint_in(int endpoint, Buffer *data, uint32_t max_length) {
	if (endpoint == EP_CDC_IN) {
		if (cdc_messages.empty()) {
			return USB_NAK;
		}

		// IOS-PAD reads with 0x400 byte transfers, so a message always fits
		Bytes &message = cdc_messages.front();
		if (message.size() > max_length) {
			Logger::warning("DRH CDC message does not fit into the transfer (%i bytes)", (int)message.size());
		}
		*data = Buffer(message.data(), std::min<size_t>(message.size(), max_length), Buffer::CreateCopy);
		cdc_messages.pop_front();
		return USB_ACK;
	}
	if (endpoint == EP_HID0_IN) {
		// A DRC sends its input in a fixed period; in between, the DRH has
		// nothing for the host
		uint64_t now = clock->now();
		if (now < next_report) {
			return USB_NAK;
		}
		next_report = now + REPORT_PERIOD;

		Bytes report = input_report();
		*data = Buffer(report.data(), std::min<size_t>(report.size(), max_length), Buffer::CreateCopy);
		return USB_ACK;
	}
	if (endpoint == EP_HID1_IN) {
		return USB_NAK; // DRC 1 is not connected
	}
	return USBDevice::endpoint_in(endpoint, data, max_length);
}

USBResult DRHDevice::endpoint_out(int endpoint, Buffer data) {
	if (endpoint == EP_CDC_OUT) {
		process_cdc_message(data);
		return USB_ACK;
	}
	return USBDevice::endpoint_out(endpoint, data);
}

void DRHDevice::process_cdc_message(Buffer data) {
	uint8_t *header = data.get();
	if (data.size() < CDC_HEADER_SIZE || header[0] != 0x7E || header[1] != 1) {
		Logger::warning("Invalid DRH CDC message: %s", data.hexstring());
		return;
	}

	int type = header[5] & 3;
	int target = header[5] >> 5;
	int service = header[6];
	int method = header[7];
	size_t size = (header[10] << 8) | header[11];
	if (CDC_HEADER_SIZE + size > data.size()) {
		Logger::warning("DRH CDC message is incomplete: %s", data.hexstring());
		return;
	}

	Bytes payload(header + CDC_HEADER_SIZE, header + CDC_HEADER_SIZE + size);
	if (type != CDC_REQUEST) {
		// Indications from the console need no response
		Logger::info("DRH CDC indication %i/%i", service, method);
		return;
	}

	Bytes response;
	int error = 0;
	if (!process_cdc_request(target, service, method, payload, &response)) {
		Logger::warning("Unsupported DRH CDC request %i/%i for target %i: %s",
			service, method, target, data.hexstring());
		response.clear();
		error = CDC_ERROR_UNSUPPORTED;
	}

	Bytes message(CDC_HEADER_SIZE);
	message[0] = 0x7E;
	message[1] = 1;
	message[2] = header[2];
	message[3] = header[3];
	message[4] = 0;
	message[5] = CDC_RESPONSE | (target << 2) | (CDC_CONSOLE << 5);
	message[6] = service;
	message[7] = method;
	write_be16(message, 8, error);
	write_be16(message, 10, response.size());
	message.insert(message.end(), response.begin(), response.end());
	cdc_messages.push_back(message);
}

// Builds the response payload of a request. Returns false if the method is
// not supported. Responses without known content are zero [V].
bool DRHDevice::process_cdc_request(int target, int service, int method, Bytes &payload, Bytes *response) {
	int size = -1;
	for (const CDCMethod &entry : cdc_methods) {
		if (entry.service == service && entry.method == method) {
			size = entry.response_size;
			break;
		}
	}

	// Read with a length in the request [RE: IOS-PAD FUN_11f5196c]
	if (service == 4 && method == 0xD && payload.size() >= 4) {
		size = (payload[2] << 8) | payload[3];
	}

	if (size < 0) return false;
	if (target != CDC_DRH && target != CDC_DRC0) return false;

	*response = Bytes(size);
	if (service == 0 && method == 0) {
		*response = firmware_version(target);
	}
	else if (service == 4 && method == 4) {
		*response = system_info(target);
	}
	else if (service == 2 && method == 1) {
		// MAC address of the DRH [RE: IOS-PAD FUN_11f50450 names the network
		// after bytes 1-6]. Byte 0 repeats the request [V].
		(*response)[0] = payload.empty() ? 0 : payload[0];
		std::copy(drh_mac_address, drh_mac_address + 6, response->begin() + 1);
	}
	else if (service == 2 && method == 2) {
		*response = station_list();
	}
	else if (service == 4 && method == 6) {
		(*response)[0] = DRH_MODE_NORMAL;
	}
	else if (service == 5 && method == 6 && target == CDC_DRC0) {
		*response = uic_eeprom();
	}
	return true;
}

// Response to 5/6: the UIC EEPROM of the DRC. Only the touch screen
// calibration is filled in, the rest is zero [V].
DRHDevice::Bytes DRHDevice::uic_eeprom() {
	Bytes response(0x304);
	size_t offset = UIC_EEPROM_OFFSET + EEPROM_TP_CALIBRATION;
	const int values[8] = {
		TP_SCREEN_X1, TP_SCREEN_Y1, TP_SCREEN_X2, TP_SCREEN_Y2,
		TP_RAW_X1, TP_RAW_Y1, TP_RAW_X2, TP_RAW_Y2
	};
	for (int i = 0; i < 8; i++) {
		write_le16(response, offset + i * 2, values[i]);
	}
	write_le16(response, offset + 16, eeprom_crc16(&response[offset], 16));
	return response;
}

// Response to 0/0: the running and the activated firmware version. IOS-PAD
// starts a firmware update only if the activated version differs from the
// one in the update image [RE: IOS-PAD FUN_11f53c64, FUN_11f49454].
DRHDevice::Bytes DRHDevice::firmware_version(int target) {
	uint32_t version = target == CDC_DRH ? DRH_FIRMWARE_VERSION : DRC_FIRMWARE_VERSION;
	Bytes response(8);
	write_be32(response, 0, version);
	write_be32(response, 4, version);
	return response;
}

// Response to 4/4 [RE: IOS-PAD FUN_11f52d48, which prints the fields]. The
// meaning of the words at 0 and 0xC is unknown.
DRHDevice::Bytes DRHDevice::system_info(int target) {
	Bytes response(0x1C);
	if (target == CDC_DRH) {
		write_be32(response, 0x04, DRH_CHIP_REVISION);
		write_be32(response, 0x08, DRH_FIRMWARE_VERSION);
		write_be32(response, 0x10, DRH_CDC_VERSION);
		write_be32(response, 0x14, DRH_WIFI_MODULE_ID);
		write_be32(response, 0x18, DRH_SPL_ID);
	}
	else {
		write_be32(response, 0x08, DRC_FIRMWARE_VERSION);
	}
	return response;
}

// Response to 2/2: the associated stations. Byte 0 is the number of
// entries, followed by two entries of 0x1B bytes. Byte 0 of an entry is the
// station id (2 for DRC 0, 3 for DRC 1), bytes 1-6 are its MAC address. The
// console reports a DRC as attached to the PPC (nsysccr, vpadbase
// "port 0 attached" and CCRHIDStart) only while it is in this list
// [RE: IOS-PAD FUN_11f4fdf0 message 0x12, nsysccr FUN_020031d0,
// FUN_020035cc]. The rest of an entry is [V].
DRHDevice::Bytes DRHDevice::station_list() {
	Bytes response(0x37);
	response[0] = 1;
	response[1] = CDC_DRC0;
	std::copy(drc_mac_address, drc_mac_address + 6, response.begin() + 2);
	return response;
}

DRCInput DRHDevice::input() {
	std::lock_guard<std::mutex> lock(input_mutex);
	return drc_input;
}

void DRHDevice::set_input(const DRCInput &input) {
	std::lock_guard<std::mutex> lock(input_mutex);
	drc_input = input;
}

void DRHDevice::press(uint32_t buttons) {
	std::lock_guard<std::mutex> lock(input_mutex);
	pressed_buttons |= buttons;
	press_end = clock->now() + PRESS_DURATION;
}

// Input report of a DRC (128 bytes) as vpadbase parses it
// [RE: vpadbase FUN_0200371c, vpad FUN_02000574]:
//
//   0..1   sequence number [V]
//   2..3   buttons, big endian: VPADStatus.hold bits 0-15
//   4      power status, bit 1: power button
//   5      battery
//   6..13  sticks: left x, left y, right x, right y, little endian
//   15..   accelerometer, gyroscope, magnetometer
//   36..75 touch screen, 10 samples of 4 bytes (see touch_samples)
//   80     bits 5-7: VPADStatus.hold bits 16-18
//
// Everything that is not listed is zero [V].
DRHDevice::Bytes DRHDevice::input_report() {
	DRCInput state;
	{
		std::lock_guard<std::mutex> lock(input_mutex);
		if (pressed_buttons && clock->now() >= press_end) {
			pressed_buttons = 0;
		}
		state = drc_input;
		state.buttons |= pressed_buttons;
	}

	Bytes report(128);
	report[0] = report_sequence;
	report[1] = report_sequence >> 8;
	report_sequence++;

	report[2] = state.buttons >> 8;
	report[3] = state.buttons;
	report[5] = DRC_BATTERY;
	for (int i = 0; i < 4; i++) {
		float value = std::max(-1.0f, std::min(1.0f, state.sticks[i]));
		int raw = STICK_CENTER + (int)(value * STICK_RANGE);
		report[6 + i * 2] = raw;
		report[7 + i * 2] = raw >> 8;
	}
	report[80] = ((state.buttons >> 16) & 7) << 5;
	if (state.touch) {
		touch_samples(state.touch_x, state.touch_y, &report[36]);
	}
	return report;
}

// Touch samples of a report [RE: vpadbase FUN_0200371c, vpad debug __TPFilter
// 020080b0, __VPADReadTP 02008d94]: sample n is x bits 0-7, x bits 8-11 in
// the low nibble of the next byte, then y the same way. Bit 7 of the second
// and the fourth byte mark the sample as touched; vpad reports a touch when
// at least 7 of the 10 samples are. Bits 4-6 of these bytes in samples 0
// and 1 are the 12 bit pressure (bits 0-2, 3-5, 6-8, 9-11). Every sample
// gets the same position.
void DRHDevice::touch_samples(float x, float y, uint8_t *samples) {
	// The inverse of the calibration in uic_eeprom, with the screen points
	// as vpad scales them
	float screen_x1 = (int)(TP_SCREEN_X1 * 1.4988f), screen_x2 = (int)(TP_SCREEN_X2 * 1.4988f);
	float screen_y1 = (int)(TP_SCREEN_Y1 * 1.5f), screen_y2 = (int)(TP_SCREEN_Y2 * 1.5f);
	float mirrored_y1 = 0xFFF - TP_RAW_Y1, mirrored_y2 = 0xFFF - TP_RAW_Y2;

	float pixel_x = std::max(0.0f, std::min(1.0f, x)) * 1280;
	float pixel_y = std::max(0.0f, std::min(1.0f, y)) * 720;
	float raw_x = TP_RAW_X1 + (pixel_x - screen_x1) * (TP_RAW_X2 - TP_RAW_X1) / (screen_x2 - screen_x1);
	float raw_y = 0xFFF - (mirrored_y1 + (pixel_y - screen_y1) * (mirrored_y2 - mirrored_y1) / (screen_y2 - screen_y1));
	int value_x = std::max(0, std::min(0xFFF, (int)(raw_x + 0.5f)));
	int value_y = std::max(0, std::min(0xFFF, (int)(raw_y + 0.5f)));

	for (int i = 0; i < 10; i++) {
		uint8_t *sample = samples + i * 4;
		sample[0] = value_x;
		sample[1] = 0x80 | (value_x >> 8);
		sample[2] = value_y;
		sample[3] = 0x80 | (value_y >> 8);
	}
	samples[1] |= (TP_PRESSURE & 7) << 4;
	samples[3] |= ((TP_PRESSURE >> 3) & 7) << 4;
	samples[5] |= ((TP_PRESSURE >> 6) & 7) << 4;
	samples[7] |= ((TP_PRESSURE >> 9) & 7) << 4;
}
