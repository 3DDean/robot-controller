#include "common/tusb_verify.h"
#include "device/usbd_pvt.h"
#include "tusb.h"
#include "usb_common.h"
#include <stdbool.h>

#define SYSTEM_INTERFACE_RESPONSE_MAX_PACKET_SIZE 128
#define SYSTEM_INTERFACE_COMMAND_MAX_PACKET_SIZE  64

struct primary_system_interface_driver
{
	uint8_t commandBuffer[SYSTEM_INTERFACE_COMMAND_MAX_PACKET_SIZE];
};

uint8_t activeSystemBuffer = 0;
uint8_t systemCommandBuffer[2][SYSTEM_INTERFACE_COMMAND_MAX_PACKET_SIZE];
uint8_t motorBusCommandBuffer[128];

void primary_system_interface_task()
{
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
	// todo implement
}

bool primary_system_interface_open_endpoint_callback(uint8_t rhport, uint8_t address)
{
	if (tu_edpt_dir(address) == TUSB_DIR_OUT && tu_edpt_number(address) == 0x1)
	{
		return usbd_edpt_xfer(rhport, address, systemCommandBuffer[activeSystemBuffer], SYSTEM_INTERFACE_RESPONSE_MAX_PACKET_SIZE);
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
	//If we have to many errors or haven't gotten a signal in a while, we want to start shutting systems down safely
}

bool primary_system_interface_usb_driver_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)
{
	switch (ep_addr)
	{
	case SYSTEM_COMMAND_ENDPOINT_ADDRESS:
		if (XFER_RESULT_SUCCESS == result)
		{
			// Parse command an execute it accordingly
		}
		else
		{
			//Report transfer error
		}

		TU_ASSERT(usbd_edpt_xfer(rhport, ep_addr, systemCommandBuffer[++activeSystemBuffer & 2], SYSTEM_INTERFACE_RESPONSE_MAX_PACKET_SIZE - xferred_bytes));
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
}

bool motor_bus_open_endpoint_callback(uint8_t rhport, uint8_t address)
{
	if (tu_edpt_dir(address) == TUSB_DIR_OUT && tu_edpt_number(address) == 0x2)
	{
		return usbd_edpt_xfer(rhport, address, motorBusCommandBuffer, SYSTEM_INTERFACE_RESPONSE_MAX_PACKET_SIZE);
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
	case MOTOR_BUS_COMMAND_ENDPOINT_ADDRESS:
		if (XFER_RESULT_SUCCESS == result)
		{
			//Send packet to selected motor 
		}
		else
		{
			//Report error
		}

		break;
	case MOTOR_BUS_RESPONSE_ENDPOINT_ADDRESS:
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
