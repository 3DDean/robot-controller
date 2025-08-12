
#include "usb_descriptors.h"
#include "common/tusb_types.h"
#include "device/usbd_pvt.h"
#include "tusb.h"
#include "usb_common.h"
#include <string.h>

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

const struct usb_device_description device_description =
	{
		.configDescription =
			{
				.bLength = sizeof(tusb_desc_configuration_t),
				.bDescriptorType = TUSB_DESC_CONFIGURATION,
				.wTotalLength = sizeof(struct usb_device_description),
				.bNumInterfaces = USB_INTERFACE_NUMBER_TOTAL,
				.bConfigurationValue = 1,
				.iConfiguration = 4,
				.bmAttributes = 0 | TU_BIT(7),
				.bMaxPower = 100 / 2},
		.systemInterfaceDescriptor =
			{
				.interfaceDescription = {
					.bLength = sizeof(tusb_desc_interface_t), ///< Size of this descriptor in bytes
					.bDescriptorType = TUSB_DESC_INTERFACE,	  ///< INTERFACE Descriptor Type

					.bInterfaceNumber = USB_INTERFACE_PRIMARY_SYSTEM,					 ///< Number of this interface. Zero-based value identifying the index in the array of concurrent interfaces supported by this configuration.
					.bAlternateSetting = 0,												 ///< Value used to select this alternate setting for the interface identified in the prior field
					.bNumEndpoints = SYSTEM_INTERFACE_ENDPOINT_COUNT,					 ///< Number of endpoints used by this interface (excluding endpoint zero). If this value is zero, this interface only uses the Default Control Pipe.
					.bInterfaceClass = TUSB_CLASS_VENDOR_SPECIFIC,						 ///< Class code (assigned by the USB-IF). \li A value of zero is reserved for future standardization. \li If this field is set to FFH, the interface class is vendor-specific. \li All other values are reserved for assignment by the USB-IF.
					.bInterfaceSubClass = USB_INTERFACE_VENDER_SUB_CLASS_PRIMARY_SYSTEM, ///< Subclass code (assigned by the USB-IF). \n These codes are qualified by the value of the bInterfaceClass field. \li If the bInterfaceClass field is reset to zero, this field must also be reset to zero. \li If the bInterfaceClass field is not set to FFH, all values are reserved for assignment by the USB-IF.
					.bInterfaceProtocol = USB_INTERFACE_VENDER_PROTOCOL_PRIMARY_SYSTEM,	 ///< Protocol code (assigned by the USB). \n These codes are qualified by the value of the bInterfaceClass and the bInterfaceSubClass fields. If an interface supports class-specific requests, this code identifies the protocols that the device uses as defined by the specification of the device class. \li If this field is reset to zero, the device does not use a class-specific protocol on this interface. \li If this field is set to FFH, the device uses a vendor-specific protocol for this interface.
					.iInterface = 5,													 ///< Index of string descriptor describing this interface
				},
				.command = {
					.bLength = sizeof(tusb_desc_endpoint_t),		 // Size of this descriptor in bytes
					.bDescriptorType = TUSB_DESC_ENDPOINT,			 // ENDPOINT Descriptor Type
					.bEndpointAddress = SYSTEM_COMMAND_ENDPOINT_NUM, // The address of the endpoint
					.bmAttributes = {
						.xfer = TUSB_XFER_INTERRUPT, // Control, ISO, Bulk, Interrupt
						.sync = 0,					 // None, Asynchronous, Adaptive, Synchronous
						.usage = 0,					 // Data, Feedback, Implicit feedback
					},
					.wMaxPacketSize = 64, // Bit 10..0 : max packet size, bit 12..11 additional transaction per highspeed micro-frame
					.bInterval = 5,		  // Polling interval, in frames or microframes depending on the operating speed
				},
				.response = {
					.bLength = sizeof(tusb_desc_endpoint_t),		  // Size of this descriptor in bytes
					.bDescriptorType = TUSB_DESC_ENDPOINT,			  // ENDPOINT Descriptor Type
					.bEndpointAddress = SYSTEM_RESPONSE_ENDPOINT_NUM, // The address of the endpoint
					.bmAttributes = {
						.xfer = TUSB_XFER_BULK, // Control, ISO, Bulk, Interrupt
						.sync = 0,				// None, Asynchronous, Adaptive, Synchronous
						.usage = 0,				// Data, Feedback, Implicit feedback
					},

					.wMaxPacketSize = 64, // Bit 10..0 : max packet size, bit 12..11 additional transaction per highspeed micro-frame
					.bInterval = 0,		  // Polling interval, in frames or microframes depending on the operating speed
				},
				.notification = {
					.bLength = sizeof(tusb_desc_endpoint_t),	   // Size of this descriptor in bytes
					.bDescriptorType = TUSB_DESC_ENDPOINT,		   // ENDPOINT Descriptor Type
					.bEndpointAddress = NOTIFICATION_ENDPOINT_NUM, // The address of the endpoint
					.bmAttributes = {
						.xfer = TUSB_XFER_INTERRUPT, // Control, ISO, Bulk, Interrupt
						.sync = 0,					 // None, Asynchronous, Adaptive, Synchronous
						.usage = 0,					 // Data, Feedback, Implicit feedback
					},
					.wMaxPacketSize = 64, // Bit 10..0 : max packet size, bit 12..11 additional transaction per highspeed micro-frame
					.bInterval = 5,		  // Polling interval, in frames or microframes depending on the operating speed
				},
				.odometry = {
					.bLength = sizeof(tusb_desc_endpoint_t),   // Size of this descriptor in bytes
					.bDescriptorType = TUSB_DESC_ENDPOINT,	   // ENDPOINT Descriptor Type
					.bEndpointAddress = ODOMETRY_ENDPOINT_NUM, // The address of the endpoint
					.bmAttributes = {
						.xfer = TUSB_XFER_ISOCHRONOUS, // Control, ISO, Bulk, Interrupt
						.sync = 0,					   // None, Asynchronous, Adaptive, Synchronous
						.usage = 0,					   // Data, Feedback, Implicit feedback
					},
					.wMaxPacketSize = 64, // Bit 10..0 : max packet size, bit 12..11 additional transaction per highspeed micro-frame
					.bInterval = 5,		  // Polling interval, in frames or microframes depending on the operating speed
				},
				.diagnostic = {
					.bLength = sizeof(tusb_desc_endpoint_t),	  // Size of this descriptor in bytes
					.bDescriptorType = TUSB_DESC_ENDPOINT,		  // ENDPOINT Descriptor Type
					.bEndpointAddress = DIAGNOSTICS_ENDPOINT_NUM, // The address of the endpoint
					.bmAttributes = {
						.xfer = TUSB_XFER_BULK, // Control, ISO, Bulk, Interrupt
						.sync = 0,				// None, Asynchronous, Adaptive, Synchronous
						.usage = 0,				// Data, Feedback, Implicit feedback
					},
					.wMaxPacketSize = 64, // Bit 10..0 : max packet size, bit 12..11 additional transaction per highspeed micro-frame
					.bInterval = 0,		  // Polling interval, in frames or microframes depending on the operating speed
				}},
		.motorBusDescriptor = {
			.interfaceDescription = {
				.bLength = sizeof(tusb_desc_interface_t), ///< Size of this descriptor in bytes
				.bDescriptorType = TUSB_DESC_INTERFACE,	  ///< INTERFACE Descriptor Type

				.bInterfaceNumber = USB_INTERFACE_MOTOR_BUS,					   ///< Number of this interface. Zero-based value identifying the index in the array of concurrent interfaces supported by this configuration.
				.bAlternateSetting = 0,											   ///< Value used to select this alternate setting for the interface identified in the prior field
				.bNumEndpoints = 2,												   ///< Number of endpoints used by this interface (excluding endpoint zero). If this value is zero, this interface only uses the Default Control Pipe.
				.bInterfaceClass = TUSB_CLASS_VENDOR_SPECIFIC,					   ///< Class code (assigned by the USB-IF). \li A value of zero is reserved for future standardization. \li If this field is set to FFH, the interface class is vendor-specific. \li All other values are reserved for assignment by the USB-IF.
				.bInterfaceSubClass = USB_INTERFACE_VENDER_SUB_CLASS_MOTOR_BUS,	   ///< Subclass code (assigned by the USB-IF). \n These codes are qualified by the value of the bInterfaceClass field. \li If the bInterfaceClass field is reset to zero, this field must also be reset to zero. \li If the bInterfaceClass field is not set to FFH, all values are reserved for assignment by the USB-IF.
				.bInterfaceProtocol = USB_INTERFACE_VENDER_PROTOCOL_MOTOR_CONTROL, ///< Protocol code (assigned by the USB). \n These codes are qualified by the value of the bInterfaceClass and the bInterfaceSubClass fields. If an interface supports class-specific requests, this code identifies the protocols that the device uses as defined by the specification of the device class. \li If this field is reset to zero, the device does not use a class-specific protocol on this interface. \li If this field is set to FFH, the device uses a vendor-specific protocol for this interface.
				.iInterface = 6,												   ///< Index of string descriptor describing this interface
			},
			.command = {
				.bLength = sizeof(tusb_desc_endpoint_t),			// Size of this descriptor in bytes
				.bDescriptorType = TUSB_DESC_ENDPOINT,				// ENDPOINT Descriptor Type
				.bEndpointAddress = MOTOR_BUS_COMMAND_ENDPOINT_NUM, // The address of the endpoint
				.bmAttributes = {
					.xfer = TUSB_XFER_INTERRUPT, // Control, ISO, Bulk, Interrupt
					.sync = 0,					 // None, Asynchronous, Adaptive, Synchronous
					.usage = 0,					 // Data, Feedback, Implicit feedback
				},
				.wMaxPacketSize = 64, // Bit 10..0 : max packet size, bit 12..11 additional transaction per highspeed micro-frame
				.bInterval = 5,		  // Polling interval, in frames or microframes depending on the operating speed
			},
			.response = {
				.bLength = sizeof(tusb_desc_endpoint_t),			 // Size of this descriptor in bytes
				.bDescriptorType = TUSB_DESC_ENDPOINT,				 // ENDPOINT Descriptor Type
				.bEndpointAddress = MOTOR_BUS_RESPONSE_ENDPOINT_NUM, // The address of the endpoint
				.bmAttributes = {
					.xfer = TUSB_XFER_BULK, // Control, ISO, Bulk, Interrupt
					.sync = 0,				// None, Asynchronous, Adaptive, Synchronous
					.usage = 0,				// Data, Feedback, Implicit feedback
				},
				.wMaxPacketSize = 64, // Bit 10..0 : max packet size, bit 12..11 additional transaction per highspeed micro-frame
				.bInterval = 0,		  // Polling interval, in frames or microframes depending on the operating speed
			},
		},
};

#define USB_INTERFACE_DESCRIPTION(interfaceId, altSetting, endpointCount, strIndex) \
	9, TUSB_DESC_INTERFACE, interfaceId, altSetting, endpointCount, TUSB_CLASS_VENDOR_SPECIFIC, 0x00, 0x00, strIndex

#define USB_ENDPOINT_DESCRIPTION(address, attributes, maxSize, pollingInterval) \
	7, TUSB_DESC_ENDPOINT, address, attributes, U16_TO_U8S_LE(maxSize), pollingInterval

// Control
#define USB_CONTROL_ENDPOINT(address, maxSize) \
	7, TUSB_DESC_ENDPOINT, address, TUSB_XFER_CONTROL, U16_TO_U8S_LE(maxSize), 0

// Bulk
#define USB_BULK_ENDPOINT(address, maxSize) \
	7, TUSB_DESC_ENDPOINT, address, TUSB_XFER_BULK, U16_TO_U8S_LE(maxSize), 0

// Interrupt
#define USB_INTERRUPT_ENDPOINT(address, maxSize, pollingInterval) \
	7, TUSB_DESC_ENDPOINT, address, TUSB_XFER_INTERRUPT, U16_TO_U8S_LE(maxSize), pollingInterval

// Isochronous
#define USB_ISOCHRONOUS_ENDPOINT(address, attribues, maxSize, pollingInterval) \
	7, TUSB_DESC_ENDPOINT, address, TUSB_XFER_ISOCHRONOUS | attribues, U16_TO_U8S_LE(maxSize), pollingInterval

//   9 * 2 + 7 * 7
#define CONFIG_LENGTH 9 * 3 + 7 * 7

uint8_t const desc_configuration[] =
	{
		// Config number, interface count, string index, total length, attribute, power in mA
		TUD_CONFIG_DESCRIPTOR(1, USB_INTERFACE_NUMBER_TOTAL, 4, CONFIG_LENGTH, 0x00, 100),
		// Offset 9
		USB_INTERFACE_DESCRIPTION(USB_INTERFACE_PRIMARY_SYSTEM, 0, 5, 5),
		// offset 18
		USB_INTERRUPT_ENDPOINT(SYSTEM_COMMAND_ENDPOINT_NUM, 64, 5),
		// offset 25
		USB_BULK_ENDPOINT(SYSTEM_RESPONSE_ENDPOINT_NUM, 64),
		// offset 32
		USB_INTERRUPT_ENDPOINT(NOTIFICATION_ENDPOINT_NUM, 64, 5),
		// offset 39
		USB_ISOCHRONOUS_ENDPOINT(ODOMETRY_ENDPOINT_NUM, 0, 64, 5),
		// offset 46
		USB_BULK_ENDPOINT(DIAGNOSTICS_ENDPOINT_NUM, 64),
		// offset 53
		USB_INTERFACE_DESCRIPTION(USB_INTERFACE_MOTOR_BUS, 0, 2, 6),
		// offset 62
		USB_INTERRUPT_ENDPOINT(MOTOR_BUS_COMMAND_ENDPOINT_NUM, 64, 5),
		// offset 69
		USB_BULK_ENDPOINT(MOTOR_BUS_RESPONSE_ENDPOINT_NUM, 64),
		// offset 76
};

/**
 * @brief Compair the 2 device configurations and break if theres a difference
 *
 */
void compair_config_layouts()
{
	uint8_t const *deviceConfiguration = (uint8_t const *)&device_description;

	for (size_t i = 0; i < sizeof(desc_configuration); i++)
	{
		if (deviceConfiguration[i] != desc_configuration[i])
		{
			TU_BREAKPOINT();
		}
	}
}

// Invoked when received GET CONFIGURATION DESCRIPTOR
// Application return pointer to descriptor
// Descriptor contents must exist long enough for transfer to complete
uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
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
