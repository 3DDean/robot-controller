#include "common/tusb_types.h"
#include "common/tusb_verify.h"
#include "device/usbd_pvt.h"
#include "fifo_buffer.h"
#include "motor_bus.h"
#include "primary_system_interface.h"
#include "string.h"
#include "tusb.h"
#include "usb_common.h"

#include <stdbool.h>

#define USB_PACKET_MAX_BUFFER_SIZE 64
#define USB_BUFFER_COUNT		   8

uint8_t usbReferenceCounter[USB_BUFFER_COUNT];
uint8_t usbBuffers[USB_BUFFER_COUNT][USB_PACKET_MAX_BUFFER_SIZE];
const uint8_t *usbBufferEnd = usbBuffers[USB_BUFFER_COUNT - 1] + USB_PACKET_MAX_BUFFER_SIZE;

uint8_t *usbBuffer[USB_BUFFER_COUNT];

struct fifo_buffer availableUsbBuffers = {
	0,
	USB_BUFFER_COUNT,
	USB_BUFFER_COUNT,
	sizeof(uint8_t *),
	(uint8_t *)usbBuffer};

void init_usb_buffer()
{
	memset(usbReferenceCounter, 0, sizeof(usbReferenceCounter));
	for (int i = 0; i < USB_BUFFER_COUNT; i++)
	{
		usbBuffer[i] = usbBuffers[i];
	}
}

void ref_usb_buffer(uint8_t *ptr)
{
	assert(usbBuffers[0] <= ptr && ptr < usbBufferEnd);

	uint32_t size = ptr - usbBuffers[0];
	uint32_t bufferIndex = size / USB_PACKET_MAX_BUFFER_SIZE;
	usbReferenceCounter[bufferIndex]++;
}

void deref_usb_buffer(uint8_t *ptr)
{
	assert(usbBuffers[0] <= ptr && ptr < usbBufferEnd);
	uint32_t size = ptr - usbBuffers[0];
	uint32_t bufferIndex = size / USB_PACKET_MAX_BUFFER_SIZE;

	if (--usbReferenceCounter[bufferIndex] == 0)
	{
		uint8_t *buffPtr = usbBuffers[bufferIndex];
		FIFO_WRITE(availableUsbBuffers, buffPtr);
	}
}

uint8_t *get_available_usb_buffer()
{
	uint8_t *ptr = NULL;
	if (fifo_has_data(&availableUsbBuffers))
	{
		FIFO_READ(availableUsbBuffers, ptr);
		ref_usb_buffer(ptr);
	}

	return ptr;
}

uint8_t* outboundEndpointBuffers[5];
void submit_usb_buffer(uint8_t address, uint8_t* data, uint32_t size)
{
	uint8_t index = tu_edpt_number(address) - 1;
	assert(tu_edpt_dir(address) == TUSB_DIR_IN);
	usbd_edpt_xfer(0, MOTOR_BUS_RESPONSE_ENDPOINT_ADDRESS, data, size);
	outboundEndpointBuffers[index] = data;
}

uint8_t *endpointBuffers[2];

uint8_t *get_endpoint_out_buffer(uint8_t rhport, uint8_t address)
{
	uint8_t index = tu_edpt_number(address) - 1;
	return endpointBuffers[index];
}

// TODO fix possible stall out if all usb buffers are in use
bool set_endpoint_out_buffer(uint8_t rhport, uint8_t address, uint8_t *ptr)
{
	uint8_t index = tu_edpt_number(address) - 1;
	if (usbd_edpt_xfer(rhport, address, ptr, USB_PACKET_MAX_BUFFER_SIZE))
	{
		endpointBuffers[index] = ptr;
		return true;
	}
	return false;
}

typedef bool (*endpoint_open_callback)(uint8_t rhport, uint8_t ep_addr);

bool open_usb_endpoints(uint8_t rhport, tusb_desc_interface_t const *desc_intf, uint16_t max_len, uint16_t *amountParsed, endpoint_open_callback openCallback)
{
	const uint8_t *p_desc = tu_desc_next(desc_intf);
	const uint8_t *desc_end = p_desc + max_len;

	uint8_t foundEndpoints = 0;
	while (foundEndpoints < desc_intf->bNumEndpoints)
	{
		while ((TUSB_DESC_ENDPOINT != tu_desc_type(p_desc)) && (p_desc < desc_end))
			p_desc = tu_desc_next(p_desc);

		if (p_desc >= desc_end)
			break;

		const tusb_desc_endpoint_t *endpointDescription = (const tusb_desc_endpoint_t *)p_desc;

		if (endpointDescription->bmAttributes.xfer == TUSB_XFER_ISOCHRONOUS)
		{
			TU_ASSERT(usbd_edpt_iso_alloc(rhport, endpointDescription->bEndpointAddress, endpointDescription->wMaxPacketSize), 0);
			TU_ASSERT(usbd_edpt_iso_activate(rhport, endpointDescription), 0);
		}
		else
		{
			TU_ASSERT(usbd_edpt_open(rhport, endpointDescription), 0);
			TU_ASSERT(openCallback(rhport, endpointDescription->bEndpointAddress));
		}
		foundEndpoints++;
		p_desc = tu_desc_next(p_desc);
	}

	*amountParsed = (uint16_t)((uintptr_t)p_desc - (uintptr_t)desc_intf);
	return true;
}

void primary_system_interface_usb_driver_init(void)
{
}

bool primary_system_interface_usb_driver_deinit(void)
{
	// todo implement
}

void primary_system_interface_usb_driver_reset(uint8_t rhport)
{
	if (endpointBuffers[SYSTEM_COMMAND_ENDPOINT_ADDRESS - 1])
	{
		deref_usb_buffer(endpointBuffers[SYSTEM_COMMAND_ENDPOINT_ADDRESS - 1]);
		endpointBuffers[SYSTEM_COMMAND_ENDPOINT_ADDRESS - 1] = 0;
	}

	// todo implement
}

bool primary_system_interface_open_endpoint_callback(uint8_t rhport, uint8_t address)
{
	if (tu_edpt_dir(address) == TUSB_DIR_OUT && tu_edpt_number(address) == 0x1)
	{
		// TODO Make sure the priority system interface never runs out of buffers
		uint8_t *ptr = get_available_usb_buffer();

		return set_endpoint_out_buffer(rhport, address, ptr);
	}

	return true;
}

uint16_t primary_system_interface_usb_driver_open(uint8_t rhport, tusb_desc_interface_t const *desc_intf, uint16_t max_len)
{
	TU_VERIFY(TUSB_CLASS_VENDOR_SPECIFIC == desc_intf->bInterfaceClass &&
				  USB_INTERFACE_VENDER_SUB_CLASS_PRIMARY_SYSTEM == desc_intf->bInterfaceSubClass &&
				  USB_INTERFACE_VENDER_PROTOCOL_PRIMARY_SYSTEM == desc_intf->bInterfaceProtocol,
			  0);

	uint16_t amountParsed = 0;
	TU_ASSERT(open_usb_endpoints(rhport, desc_intf, max_len, &amountParsed, primary_system_interface_open_endpoint_callback));

	return amountParsed;
}

bool primary_system_interface_usb_driver_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
}

bool primary_system_interface_report_usb_transfer_error()
{
	// If we have to many errors or haven't gotten a signal in a while, we want to start shutting systems down safely
}

bool primary_system_interface_usb_driver_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)
{
	switch (ep_addr)
	{
	case SYSTEM_COMMAND_ENDPOINT_ADDRESS: {
		uint8_t *endpointBuffer = get_endpoint_out_buffer(rhport, ep_addr);
		if (XFER_RESULT_SUCCESS == result)
		{
			// Parse command an execute it accordingly
			uint8_t *ptr = get_available_usb_buffer();
			if (ptr)
				set_endpoint_out_buffer(rhport, ep_addr, ptr);

			buffer_t cmdBuffer = {
				xferred_bytes, endpointBuffer};

			primary_system_interface_submit_usb_buffer(cmdBuffer);
		}
		else
		{
			// TODO Report transfer error

			set_endpoint_out_buffer(rhport, ep_addr, endpointBuffer);
		}
	}
	break;
	case SYSTEM_RESPONSE_ENDPOINT_ADDRESS:
		break;
	case NOTIFICATION_ENDPOINT_ADDRESS:
		break;
	case ODOMETRY_ENDPOINT_ADDRESS:
		break;
	case DIAGNOSTICS_ENDPOINT_ADDRESS:
		break;
	default:
		return false;
	}
}

void primary_system_interface_usb_driver_sof(uint8_t rhport, uint32_t frame_count)
{
}

void motor_bus_usb_driver_init(void)
{
}

bool motor_bus_usb_driver_deinit(void)
{
}

void motor_bus_usb_driver_reset(uint8_t rhport)
{
	if (endpointBuffers[MOTOR_BUS_COMMAND_ENDPOINT_ADDRESS - 1])
	{
		deref_usb_buffer(endpointBuffers[MOTOR_BUS_COMMAND_ENDPOINT_ADDRESS - 1]);
		endpointBuffers[MOTOR_BUS_COMMAND_ENDPOINT_ADDRESS - 1] = 0;
	}
}

bool motor_bus_open_endpoint_callback(uint8_t rhport, uint8_t address)
{
	if (tu_edpt_dir(address) == TUSB_DIR_OUT && tu_edpt_number(address) == 0x2)
	{
		uint8_t *ptr = get_available_usb_buffer();

		return set_endpoint_out_buffer(rhport, address, ptr);
	}

	return true;
}

uint16_t motor_bus_usb_driver_open(uint8_t rhport, tusb_desc_interface_t const *desc_intf, uint16_t max_len)
{
	TU_VERIFY(TUSB_CLASS_VENDOR_SPECIFIC == desc_intf->bInterfaceClass &&
				  USB_INTERFACE_VENDER_SUB_CLASS_MOTOR_BUS == desc_intf->bInterfaceSubClass &&
				  USB_INTERFACE_VENDER_PROTOCOL_MOTOR_CONTROL == desc_intf->bInterfaceProtocol,
			  0);

	uint16_t amountParsed = 0;
	TU_ASSERT(open_usb_endpoints(rhport, desc_intf, max_len, &amountParsed, motor_bus_open_endpoint_callback));

	return amountParsed;
}

bool motor_bus_usb_driver_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
}

bool motor_bus_usb_driver_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)
{
	switch (ep_addr)
	{
	case MOTOR_BUS_COMMAND_ENDPOINT_ADDRESS: {
		uint8_t *endpointBuffer = get_endpoint_out_buffer(rhport, ep_addr);
		if (XFER_RESULT_SUCCESS == result)
		{
			// Parse command an execute it accordingly
			uint8_t *ptr = get_available_usb_buffer();
			if (ptr)
				set_endpoint_out_buffer(rhport, ep_addr, ptr);

			buffer_t cmdBuffer = {
				xferred_bytes, endpointBuffer};

			motor_bus_submit_usb_buffer(cmdBuffer);
		}
		else
		{
			// TODO Report transfer error

			set_endpoint_out_buffer(rhport, ep_addr, endpointBuffer);
		}
		break;
	}
	case MOTOR_BUS_RESPONSE_ENDPOINT_ADDRESS:
		{
			//TODO figure out how handle transfer fails
			uint8_t index = (tu_edpt_number(MOTOR_BUS_RESPONSE_ENDPOINT_ADDRESS) - 1);

			deref_usb_buffer(outboundEndpointBuffers[index]);
			outboundEndpointBuffers[index] = NULL;
		}
		break;
	default:
		return false;
	}

	return true;
}

void motor_bus_usb_driver_sof(uint8_t rhport, uint32_t frame_count)
{
}

usbd_class_driver_t const usbDrivers[] = {
	{
		.name = "Primary system interface",
		.init = primary_system_interface_usb_driver_init,
		.deinit = primary_system_interface_usb_driver_deinit,
		.reset = primary_system_interface_usb_driver_reset,
		.open = primary_system_interface_usb_driver_open,
		.control_xfer_cb = primary_system_interface_usb_driver_control_xfer_cb,
		.xfer_cb = primary_system_interface_usb_driver_xfer_cb,
		.sof = primary_system_interface_usb_driver_sof,
	},
	{
		.name = "Motor Bus",
		.init = motor_bus_usb_driver_init,
		.deinit = motor_bus_usb_driver_deinit,
		.reset = motor_bus_usb_driver_reset,
		.open = motor_bus_usb_driver_open,
		.control_xfer_cb = motor_bus_usb_driver_control_xfer_cb,
		.xfer_cb = motor_bus_usb_driver_xfer_cb,
		.sof = motor_bus_usb_driver_sof,
	},
};

// Add the custom driver to the tinyUSB stack
usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *driver_count)
{
	*driver_count = sizeof(usbDrivers) / sizeof(usbDrivers[0]);
	return usbDrivers;
}
