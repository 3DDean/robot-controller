
#include "device/usbd_pvt.h"
#include "tusb.h"

tusb_desc_device_t const desc_device =
	{
		.bLength = sizeof(tusb_desc_device_t),
		.bDescriptorType = TUSB_DESC_DEVICE,
#if (PROBE_DEBUG_PROTOCOL == PROTO_DAP_V2)
		.bcdUSB = 0x0210, // USB Specification version 2.1 for BOS
#else
		.bcdUSB = 0x0110,
#endif
		.bDeviceClass = 0x00,
		.bDeviceSubClass = 0x00,
		.bDeviceProtocol = 0x00,
		.bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,

		.idVendor = 0x3DDE,
		.idProduct = 0x000c, // CMSIS-DAP Debug Probe
		.bcdDevice = 0,		 // Version 02.22
		.iManufacturer = 0x01,
		.iProduct = 0x02,
		.iSerialNumber = 0x03,
		.bNumConfigurations = 0x01};

// Invoked when received GET DEVICE DESCRIPTOR
// Application return pointer to descriptor
uint8_t const *tud_descriptor_device_cb(void)
{
	return (uint8_t const *)&desc_device;
}

enum
{
	USB_INTERFACE_NUMBER_CDC = 0,
	USB_INTERFACE_NUMBER_CDC_DATA,
	USB_INTERFACE_NUMBER_VENDOR,
	USB_INTERFACE_NUMBER_TOTAL
};

#define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN)
// #define CONFIG_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + TUD_VENDOR_DESC_LEN)
// LPC 17xx and 40xx endpoint type (bulk/interrupt/iso) are fixed by its number
// 0 control, 1 In, 2 Bulk, 3 Iso, 4 In etc ...
#define ENDPOINT_NUMBER_CDC_NOTIF 0x81
#define ENDPOINT_NUMBER_CDC_OUT	  0x02
#define ENDPOINT_NUMBER_CDC_IN	  0x82

#define ENDPOINT_NUMBER_VENDOR_OUT 0x05
#define ENDPOINT_NUMBER_VENDOR_IN  0x85

uint8_t const desc_configuration[] =
	{
		// Config number, interface count, string index, total length, attribute, power in mA
		TUD_CONFIG_DESCRIPTOR(1, USB_INTERFACE_NUMBER_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 100),

		// Interface number, string index, EP notification address and size, EP data address (out, in) and size.
		TUD_CDC_DESCRIPTOR(USB_INTERFACE_NUMBER_CDC, 1, ENDPOINT_NUMBER_CDC_NOTIF, 8, ENDPOINT_NUMBER_CDC_OUT, 0x80 | ENDPOINT_NUMBER_CDC_IN, TUD_OPT_HIGH_SPEED ? 512 : 64),
};

// Invoked when received GET CONFIGURATION DESCRIPTOR
// Application return pointer to descriptor
// Descriptor contents must exist long enough for transfer to complete
uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
	(void)index; // for multiple configurations
	return desc_configuration;
}

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
	return nullptr;
}
