
#include "usb_descriptors.h"
#include "common/tusb_types.h"
#include "tusb.h"
#include "usb_common.h"
#include <string.h>

/**
 * @brief Helper for defining an usb device description header
 *
 */
#define USB_DEVICE_DESCRIPTION_HEADER      \
	.bLength = sizeof(tusb_desc_device_t), \
	.bDescriptorType = TUSB_DESC_DEVICE

/**
 * @brief Helper for defining an usb configuration description header
 *
 */
#define USB_CONFIGURATION_DESCRIPTION_HEADER      \
	.bLength = sizeof(tusb_desc_configuration_t), \
	.bDescriptorType = TUSB_DESC_CONFIGURATION

/**
 * @brief Helper for defining an usb interface description header
 *
 */
#define USB_INTERFACE_DESCRIPTION_HEADER      \
	.bLength = sizeof(tusb_desc_interface_t), \
	.bDescriptorType = TUSB_DESC_INTERFACE

/**
 * @brief Helper for defining an usb endpoint description header
 *
 */
#define USB_ENDPOINT_DESCRIPTION_HEADER      \
	.bLength = sizeof(tusb_desc_endpoint_t), \
	.bDescriptorType = TUSB_DESC_ENDPOINT

// clang-format off

/**
 * @brief Helper for defining a control endpoint description
 *
 * @param ADDRESS Endpoint Address
 * @param MAX_PACKET_SIZE Max packet size, 64 for low speed usb
 */
#define USB_CONTROL_ENDPOINT_DESCRIPTION(ADDRESS, MAX_PACKET_SIZE) \
	{											\
		USB_ENDPOINT_DESCRIPTION_HEADER,		\
			.bEndpointAddress = ADDRESS,		\
			.bmAttributes = TUSB_XFER_CONTROL,	\
			.wMaxPacketSize = MAX_PACKET_SIZE,	\
			.bInterval = 0,						\
	}

/**
 * @brief Helper for defining an isochronous endpoint description
 *
 * @param ADDRESS Endpoint Address
 * @param SYNC Timing Syncronization, None = 0, Asynchronous = 1, Adaptive = 2, Synchronous = 3
 * @param USAGE Endpoint usage, Data = 0, Feedback  = 1, Implicit Feedback = 2
 * @param MAX_PACKET_SIZE Max packet size, 64 for low speed usb
 * @param INTERVAL Intervol for polling the endpoint
 */
#define USB_ISOCHRONOUS_ENDPOINT_DESCRIPTION(ADDRESS, SYNC, USAGE, MAX_PACKET_SIZE, INTERVAL) \
	{											\
		USB_ENDPOINT_DESCRIPTION_HEADER,		\
			.bEndpointAddress = ADDRESS,		\
			.bmAttributes = {					\
				.xfer = TUSB_XFER_ISOCHRONOUS,	\
				.sync = SYNC,					\
				.usage = USAGE,					\
			},									\
			.wMaxPacketSize = MAX_PACKET_SIZE,	\
			.bInterval = INTERVAL,				\
	}

/**
 * @brief Helper for defining a bulk endpoint description
 *
 * @param ADDRESS Endpoint Address
 * @param MAX_PACKET_SIZE Max packet size, 64 for low speed usb
 */
#define USB_BULK_ENDPOINT_DESCRIPTION(ADDRESS, MAX_PACKET_SIZE) \
	{											\
		USB_ENDPOINT_DESCRIPTION_HEADER,		\
			.bEndpointAddress = ADDRESS,		\
			.bmAttributes = TUSB_XFER_BULK,		\
			.wMaxPacketSize = MAX_PACKET_SIZE,	\
			.bInterval = 0,						\
	}

/**
 * @brief Helper for defining an isochronous endpoint description
 *
 * @param ADDRESS Endpoint Address
 * @param MAX_PACKET_SIZE Max packet size, 64 for low speed usb
 * @param INTERVAL Intervol for polling the endpoint
 */
#define USB_INTERRUPT_ENDPOINT_DESCRIPTION(ADDRESS, MAX_PACKET_SIZE, INTERVAL) \
	{												\
		USB_ENDPOINT_DESCRIPTION_HEADER,			\
			.bEndpointAddress = ADDRESS,			\
			.bmAttributes = TUSB_XFER_INTERRUPT,	\
			.wMaxPacketSize = MAX_PACKET_SIZE,		\
			.bInterval = INTERVAL,					\
	}

//TODO figure out BOS descritpros
tusb_desc_device_t const desc_device =
{
	USB_DEVICE_DESCRIPTION_HEADER,
	.bcdUSB = 0x0110,

	.bDeviceClass = 0x00,
	.bDeviceSubClass = 0x00,
	.bDeviceProtocol = 0x00,
	.bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,

	.idVendor = 0x3DDE,
	.idProduct = 0x000c,
	.bcdDevice = 0,		 // Version 02.22
	.iManufacturer = 0x01,
	.iProduct = 0x02,
	.iSerialNumber = 0x03,
	.bNumConfigurations = 0x01
};

extern void comms_signal();

// Invoked when received GET DEVICE DESCRIPTOR
// Application return pointer to descriptor
uint8_t const *tud_descriptor_device_cb(void)
{
	comms_signal();

	return (uint8_t const *)&desc_device;
}

// clang-format off
const struct usb_device_description device_description =
{
	.configDescription =
	{
		USB_CONFIGURATION_DESCRIPTION_HEADER,
		.wTotalLength = sizeof(struct usb_device_description),
		.bNumInterfaces = USB_INTERFACE_NUMBER_TOTAL,
		.bConfigurationValue = 1,
		.iConfiguration = 4,
		.bmAttributes = 0 | TU_BIT(7),
		.bMaxPower = 100 / 2
	},
	.systemInterfaceDescription =
	{
		.interfaceDescription =
		{
			USB_INTERFACE_DESCRIPTION_HEADER,
			.bInterfaceNumber = USB_INTERFACE_PRIMARY_SYSTEM,
			.bAlternateSetting = 0,
			.bNumEndpoints = SYSTEM_INTERFACE_ENDPOINT_COUNT,
			.bInterfaceClass = TUSB_CLASS_VENDOR_SPECIFIC,
			.bInterfaceSubClass = USB_INTERFACE_VENDER_SUB_CLASS_PRIMARY_SYSTEM,
			.bInterfaceProtocol = USB_INTERFACE_VENDER_PROTOCOL_PRIMARY_SYSTEM,
			.iInterface = 5,
		},
		.endpoints =
		{
			USB_BULK_ENDPOINT_DESCRIPTION(SYSTEM_COMMAND_ENDPOINT_ADDRESS, 64),
			USB_BULK_ENDPOINT_DESCRIPTION(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, 64),
			USB_INTERRUPT_ENDPOINT_DESCRIPTION(NOTIFICATION_ENDPOINT_ADDRESS, 64, 5),
			USB_ISOCHRONOUS_ENDPOINT_DESCRIPTION(ODOMETRY_ENDPOINT_ADDRESS, 0, 0, 64, 5),
			USB_BULK_ENDPOINT_DESCRIPTION(DIAGNOSTICS_ENDPOINT_ADDRESS, 64),
		}
	},
	.motorBusDescription =
	{
		.interfaceDescription =
		{
			USB_INTERFACE_DESCRIPTION_HEADER,
			.bInterfaceNumber = USB_INTERFACE_MOTOR_BUS,
			.bAlternateSetting = 0,
			.bNumEndpoints = MOTOR_BUS_ENDPOINT_COUNT,
			.bInterfaceClass = TUSB_CLASS_VENDOR_SPECIFIC,
			.bInterfaceSubClass = USB_INTERFACE_VENDER_SUB_CLASS_MOTOR_BUS,
			.bInterfaceProtocol = USB_INTERFACE_VENDER_PROTOCOL_MOTOR_CONTROL,
			.iInterface = 6,
		},
		.endpoints =
		{
			USB_INTERRUPT_ENDPOINT_DESCRIPTION(MOTOR_BUS_COMMAND_ENDPOINT_ADDRESS, 64, 5),
			USB_BULK_ENDPOINT_DESCRIPTION(MOTOR_BUS_RESPONSE_ENDPOINT_ADDRESS, 64)
		}
	},
};
// clang-format on

// Invoked when received GET CONFIGURATION DESCRIPTOR
// Application return pointer to descriptor
// Descriptor contents must exist long enough for transfer to complete
uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
	comms_signal();
	(void)index; // for multiple configurations

	return (uint8_t const *)&device_description;
}

char const *usbDescriptionStringArray[] =
	{
		(const char[]){0x09, 0x04}, // 0: is supported language is English (0x0409)
		"3DDean",
		"Pico Based Robot Controller",
		"-1",
		"Development board",
		"System Interface",
		"Motor Bus"};

static uint16_t usbDescriptionString[32];

const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
	uint8_t count;
	if (index == 0)
	{
		memcpy(&usbDescriptionString[1], &usbDescriptionStringArray[0], 2);
		count = 1;
	}
	else
	{
		if (index > sizeof(usbDescriptionStringArray) / sizeof(usbDescriptionStringArray[0]))
			return NULL;

		const char *str = usbDescriptionStringArray[index];

		count = strlen(str) & 31;

		for (uint8_t i = 0; i < count; i++)
		{
			usbDescriptionString[i + 1] = str[i];
		}
	}

	usbDescriptionString[0] = (TUSB_DESC_STRING << 8) | (2 * count + 2);

	return usbDescriptionString;
}
