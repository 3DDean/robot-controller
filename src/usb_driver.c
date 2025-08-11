#include "common/tusb_verify.h"
#include "device/usbd_pvt.h"
#include "tusb.h"
#include "usb_common.h"
int test = 0;
void primary_system_interface_usb_driver_init(void)
{

}

bool primary_system_interface_usb_driver_deinit(void)
{

}

void primary_system_interface_usb_driver_reset(uint8_t rhport)
{
	test++;
	
}

uint16_t primary_system_interface_usb_driver_open(uint8_t rhport, tusb_desc_interface_t const *desc_intf, uint16_t max_len)
{
	TU_VERIFY(TUSB_CLASS_VENDOR_SPECIFIC == desc_intf->bInterfaceClass &&
		USB_INTERFACE_VENDER_SUB_CLASS_PRIMARY_SYSTEM == desc_intf->bInterfaceSubClass &&
		USB_INTERFACE_VENDER_PROTOCOL_PRIMARY_SYSTEM == desc_intf->bInterfaceProtocol, 0);
	
	uint16_t const drv_len = sizeof(tusb_desc_interface_t) + (desc_intf->bNumEndpoints * sizeof(tusb_desc_endpoint_t));
	test++;
	return drv_len;
}

bool primary_system_interface_usb_driver_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{

}

bool primary_system_interface_usb_driver_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)
{

}

void primary_system_interface_usb_driver_sof(uint8_t rhport, uint32_t frame_count)
{
}
 // optional

void motor_bus_usb_driver_init(void)
{

}

bool motor_bus_usb_driver_deinit(void)
{

}

void motor_bus_usb_driver_reset(uint8_t rhport)
{

}

uint16_t motor_bus_usb_driver_open(uint8_t rhport, tusb_desc_interface_t const * desc_intf, uint16_t max_len)
{

	TU_VERIFY(TUSB_CLASS_VENDOR_SPECIFIC == desc_intf->bInterfaceClass &&
		USB_INTERFACE_VENDER_SUB_CLASS_MOTOR_BUS == desc_intf->bInterfaceSubClass &&
		USB_INTERFACE_VENDER_PROTOCOL_MOTOR_CONTROL == desc_intf->bInterfaceProtocol, 0);


	uint16_t const drv_len = sizeof(tusb_desc_interface_t) + (desc_intf->bNumEndpoints * sizeof(tusb_desc_endpoint_t));
	test++;

	return drv_len;
}

bool motor_bus_usb_driver_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const * request)
{

}

bool motor_bus_usb_driver_xfer_cb(uint8_t rhport, uint8_t ep_addr, xfer_result_t result, uint32_t xferred_bytes)
{

}

void motor_bus_usb_driver_sof(uint8_t rhport, uint32_t frame_count)
{

}
 // optional

usbd_class_driver_t const usbDrivers[] ={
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
	
		.name = "Primary system interface",
	.init = motor_bus_usb_driver_init,
	.deinit = motor_bus_usb_driver_deinit,
	.reset = motor_bus_usb_driver_reset,
	.open = motor_bus_usb_driver_open,
	.control_xfer_cb = motor_bus_usb_driver_control_xfer_cb,
	.xfer_cb = motor_bus_usb_driver_xfer_cb,
	.sof = motor_bus_usb_driver_sof, // optional
},
};

// Add the custom driver to the tinyUSB stack
usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *driver_count)
{
	*driver_count = sizeof(usbDrivers) / sizeof(usbDrivers[0]);
	return usbDrivers;
}
