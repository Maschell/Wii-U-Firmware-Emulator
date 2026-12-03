
#include "hardware/usb.h"

#include "common/logger.h"

#include <algorithm>
#include <cstring>


static Buffer concat(Buffer a, Buffer b) {
	Buffer result(a.size() + b.size());
	if (a.size()) result.write(a.get(), 0, a.size());
	if (b.size()) result.write(b.get(), a.size(), b.size());
	return result;
}


USBSetupPacket USBSetupPacket::parse(const uint8_t *bytes) {
	USBSetupPacket packet;
	packet.type = bytes[0];
	packet.request = bytes[1];
	packet.value = bytes[2] | (bytes[3] << 8);
	packet.index = bytes[4] | (bytes[5] << 8);
	packet.length = bytes[6] | (bytes[7] << 8);
	return packet;
}


void USBDevice::reset() {
	device_address = 0;
	pending_address = -1;
	configuration = 0;

	control_stage = CONTROL_IDLE;
	control_data = Buffer();
	control_offset = 0;
}

int USBDevice::address() {
	return device_address;
}

// USB 2.0 spec, 8.5.3: a SETUP transaction is always accepted and starts a
// new control transfer. A request the device does not support is answered
// with STALL in the data or status stage.
USBResult USBDevice::setup(const USBSetupPacket &packet) {
	control_packet = packet;
	control_data = Buffer();
	control_offset = 0;

	if (packet.type & 0x80) {
		USBResult result = process_request();
		if (result != USB_ACK) {
			control_stage = CONTROL_IDLE;
			return USB_ACK;
		}
		if (control_data.size() > packet.length) {
			control_data = control_data.slice(0, packet.length);
		}
		control_stage = CONTROL_DATA_IN;
	}
	else if (packet.length) {
		control_stage = CONTROL_DATA_OUT;
	}
	else {
		USBResult result = process_request();
		control_stage = result == USB_ACK ? CONTROL_STATUS_IN : CONTROL_IDLE;
	}
	return USB_ACK;
}

USBResult USBDevice::in(int endpoint, Buffer *data, uint32_t max_length) {
	if (endpoint != 0) {
		if (!configuration) return USB_STALL;
		return endpoint_in(endpoint, data, max_length);
	}

	if (control_stage == CONTROL_DATA_IN) {
		uint32_t size = std::min<uint32_t>(max_length, control_data.size() - control_offset);
		*data = control_data.slice(control_offset, control_offset + size);
		control_offset += size;
		return USB_ACK;
	}
	if (control_stage == CONTROL_DATA_OUT) {
		// Status stage of a request with an OUT data stage
		USBResult result = process_request();
		control_stage = CONTROL_IDLE;
		*data = Buffer();
		return result == USB_ACK ? USB_ACK : USB_STALL;
	}
	if (control_stage == CONTROL_STATUS_IN) {
		control_stage = CONTROL_IDLE;
		if (pending_address >= 0) {
			device_address = pending_address;
			pending_address = -1;
		}
		*data = Buffer();
		return USB_ACK;
	}
	return USB_STALL;
}

USBResult USBDevice::out(int endpoint, Buffer data) {
	if (endpoint != 0) {
		if (!configuration) return USB_STALL;
		return endpoint_out(endpoint, data);
	}

	if (control_stage == CONTROL_DATA_OUT) {
		control_data = concat(control_data, data);
		return USB_ACK;
	}
	if (control_stage == CONTROL_DATA_IN) {
		// Status stage of a request with an IN data stage
		control_stage = CONTROL_IDLE;
		return USB_ACK;
	}
	return USB_STALL;
}

USBResult USBDevice::process_request() {
	const USBSetupPacket &packet = control_packet;

	bool standard = (packet.type & 0x60) == 0;
	bool to_device = (packet.type & 0x1F) == 0;
	if (standard && (to_device || packet.request != GET_DESCRIPTOR)) {
		return standard_request(packet, &control_data);
	}
	return control_request(packet, &control_data);
}

USBResult USBDevice::standard_request(const USBSetupPacket &packet, Buffer *data) {
	switch (packet.request) {
		case GET_STATUS:
			*data = Buffer(2);
			memset(data->get(), 0, 2);
			return USB_ACK;

		case CLEAR_FEATURE:
		case SET_FEATURE:
			return USB_ACK;

		case SET_ADDRESS:
			// Takes effect after the status stage (USB 2.0 spec, 9.4.6)
			pending_address = packet.value & 0x7F;
			return USB_ACK;

		case GET_DESCRIPTOR:
			*data = get_descriptor(packet.value >> 8, packet.value & 0xFF);
			return data->size() ? USB_ACK : USB_STALL;

		case GET_CONFIGURATION:
			*data = Buffer(1);
			data->get()[0] = configuration;
			return USB_ACK;

		case SET_CONFIGURATION:
			configuration = packet.value & 0xFF;
			set_configuration(configuration);
			return USB_ACK;

		case GET_INTERFACE:
			*data = Buffer(1);
			data->get()[0] = 0;
			return USB_ACK;

		case SET_INTERFACE:
			set_interface(packet.index, packet.value);
			return USB_ACK;
	}

	Logger::warning("Unknown usb request: 0x%02X/%i", packet.type, packet.request);
	return USB_STALL;
}

USBResult USBDevice::control_request(const USBSetupPacket &packet, Buffer *data) {
	Logger::warning("Unknown usb request: 0x%02X/%i", packet.type, packet.request);
	return USB_STALL;
}

void USBDevice::set_configuration(int value) {}
void USBDevice::set_interface(int interface, int alternate) {}

USBResult USBDevice::endpoint_in(int endpoint, Buffer *data, uint32_t max_length) {
	Logger::warning("USB IN transfer on unknown endpoint %i", endpoint);
	return USB_STALL;
}

USBResult USBDevice::endpoint_out(int endpoint, Buffer data) {
	Logger::warning("USB OUT transfer on unknown endpoint %i", endpoint);
	return USB_STALL;
}


USBDevice::Speed USBDummyDevice::speed() {
	return SPEED_FULL;
}

Buffer USBDummyDevice::get_descriptor(int type, int index) {
	static const uint8_t device_descriptor[] = {
		18, DEVICE,
		0x10, 0x03, // bcdUSB
		0xFF, 0, 0, // class, subclass, protocol
		16, // bMaxPacketSize0
		0, 0, 0, 0, // idVendor, idProduct
		0, 0, // bcdDevice
		0, 0, 0, // strings
		0 // bNumConfigurations
	};
	static const uint8_t configuration_descriptor[] = {
		9, CONFIGURATION,
		9, 0, // wTotalLength
		0, 0, 0, // bNumInterfaces, bConfigurationValue, iConfiguration
		0, // bmAttributes
		50 // bMaxPower
	};

	if (type == DEVICE) {
		return Buffer((void *)device_descriptor, sizeof(device_descriptor), Buffer::CreateCopy);
	}
	else if (type == CONFIGURATION) {
		return Buffer((void *)configuration_descriptor, sizeof(configuration_descriptor), Buffer::CreateCopy);
	}

	Logger::warning("Unknown descriptor type: %i", type);
	return Buffer();
}
