
#include "common/tusb_types.h"
#include "usb_common.h"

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
		tusb_desc_endpoint_t endpoints[SYSTEM_INTERFACE_ENDPOINT_COUNT];
	} systemInterfaceDescription;

	struct TU_ATTR_PACKED
	{
		tusb_desc_interface_t interfaceDescription;
		tusb_desc_endpoint_t endpoints[MOTOR_BUS_ENDPOINT_COUNT];
	} motorBusDescription;
};

// Serial Bus Control Requests

// Possible data streams
//	Motor Position
//	IMU
