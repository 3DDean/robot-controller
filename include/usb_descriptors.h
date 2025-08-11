
#include "common/tusb_types.h"

#define VENDOR_ENDPOINTS_NUM

#define USB_ENDPOINT_OUT 0x80
#define USB_ENDPOINT_IN	 0x00

// #define MOTOR_COMMAND_ENDPOINT_NUM		0x1 & USB_ENDPOINT_IN
// #define MOTOR_RESPONSE_ENDPOINT_NUM		0x1 & USB_ENDPOINT_OUT
// #define MOTOR_NOTIFICATION_ENDPOINT_NUM 0x2 & USB_ENDPOINT_OUT
// #define MOTOR_ODOMETRY_ENDPOINT_NUM		0x3 & USB_ENDPOINT_OUT
// #define MOTOR_DIAGNOSTIC_ENDPOINT_NUM	0x4 & USB_ENDPOINT_OUT

#define SYSTEM_COMMAND_ENDPOINT_NUM	  0x1 | USB_ENDPOINT_IN
#define SYSTEM_RESPONSE_ENDPOINT_NUM	  0x1 | USB_ENDPOINT_OUT
#define NOTIFICATION_ENDPOINT_NUM 0x2 | USB_ENDPOINT_OUT
#define ODOMETRY_ENDPOINT_NUM	  0x3 | USB_ENDPOINT_OUT
#define DIAGNOSTICS_ENDPOINT_NUM  0x4 | USB_ENDPOINT_OUT

#define MOTOR_BUS_COMMAND_ENDPOINT_NUM	  0x2 | USB_ENDPOINT_IN
#define MOTOR_BUS_RESPONSE_ENDPOINT_NUM	  0x5 | USB_ENDPOINT_OUT

#define MOTOR_BUS_ENDPOINT_COUNT 2
#define SYSTEM_INTERFACE_ENDPOINT_COUNT 5
// motor_bus_interface
// 		Command, Interrupt Input,
//		Response, Bulk Output,
//		Notification, Interrupt Output

//		Diagnostic, Data Isochronous Output
//		Odometry, Data Isochronous Output

// Device
//  "3DDean's Robot Controller", Device
//		"Primary System Interface", Vendor Interface
//			Command, Interrupt Input Endpoint
//			Response, Bulk Output Endpoint
//			Notification, Interrupt Output Endpoint
//			Odometry, Isochronous Output Endpoint
//			Diagnostics, Bulk Output Endpoint
//  	"Motor Bus", Vendor Interface
//			Command, Interrupt Input Endpoint
//			Response, Bulk Output Endpoint

struct TU_ATTR_PACKED usb_device_description
{
	tusb_desc_configuration_t configDescription;
	struct TU_ATTR_PACKED
	{
		tusb_desc_interface_t interfaceDescription;

		tusb_desc_endpoint_t command;

		tusb_desc_endpoint_t response;
		tusb_desc_endpoint_t notification;

		tusb_desc_endpoint_t odometry;
		tusb_desc_endpoint_t diagnostic;
	} systemInterfaceDescriptor;

	struct TU_ATTR_PACKED
	{
		tusb_desc_interface_t interfaceDescription;

		// Motor Input, Interrupt Input endpoint
		tusb_desc_endpoint_t command;
		// Motor Output, Bulk Output endpoint
		tusb_desc_endpoint_t response;
	} motorBusDescriptor;
};

// Serial Bus Control Requests

// Possible data streams
//	Motor Position
//	IMU
