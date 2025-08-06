#include "libusb.hpp"

#include <stdio.h>
#include <sys/types.h>

#include "libusb.hpp"
#include <libusb-1.0/libusb.h>
#include <utility>

void report_error(int error, const char *details)
{
	const char *errorName = libusb_error_name(error);
	const char *errorStr = libusb_strerror(error);

	printf("%s. with error %s, %s\n", details, errorName, errorStr);
}

usb_library::usb_library()
{
	int result = libusb_init(&context);
	bool hasError = result != LIBUSB_SUCCESS;
	if(hasError)
		report_error(result, "Failed to initialize library");
}
usb_library::~usb_library()
{
	libusb_exit(context);
}

void usb_device_handle_transfer_callback(struct libusb_transfer * transfer)
{
	// //TODO process output
	// switch (	transfer->status)
	// {
	// case constant expression:
	// 	/* code */
	// 	break;
	
	// default:
	// 	break;
	// }


	libusb_free_transfer(transfer);
	

}