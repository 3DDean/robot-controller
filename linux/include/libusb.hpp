#pragma once
#include <libusb-1.0/libusb.h>
#include <set>
#include <stack>
#include <stdint.h>
#include <utility>
// struct usb_library;
void report_error(int error, const char *details);
// TODO

/*
	TODO create system for packet handling


*/

struct usb_transfer
{
	usb_transfer()
		: ptr(nullptr)
	{
	}

	usb_transfer(const usb_transfer &) = delete;

	usb_transfer(usb_transfer &&other)
		: usb_transfer()
	{
		std::swap(ptr, other.ptr);
	}

	usb_transfer &&operator=(usb_transfer &&other)
	{
		std::swap(ptr, other.ptr);

		return std::move(*this);
	}

	usb_transfer(int isoPackets)
		: ptr(libusb_alloc_transfer(isoPackets))
	{
	}

	~usb_transfer()
	{
		if (ptr)
		{
			// TODO add check to make sure it isn't in flight
			libusb_free_transfer(ptr);
		}
	}

  private:
	friend struct usb_device_handle;
	libusb_transfer *ptr;
};

void usb_device_handle_transfer_callback(struct libusb_transfer *);

struct usb_device_handle
{
	usb_device_handle()
		: handle(nullptr) {}

	usb_device_handle(usb_device_handle &&other)
		: usb_device_handle()
	{
		std::swap(handle, other.handle);
	}

	usb_device_handle(const usb_device_handle &) = delete;

	usb_device_handle &&operator=(usb_device_handle &&other)
	{
		std::swap(handle, other.handle);
		std::swap(claimedInterfaces, other.claimedInterfaces);

		return std::move(*this);
	}

	~usb_device_handle()
	{
		if (handle)
		{
			libusb_close(handle);
		}
	}
	void set_auto_detach_kernel_driver(int enable)
	{
		int result = libusb_set_auto_detach_kernel_driver(handle, 1);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to set device configuration");

		// return hasError;
	}

	bool set_configuration(int configuration)
	{
		int result = libusb_set_configuration(handle, configuration);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to set device configuration");

		return hasError;
	}

	bool claim_interface(int interfaceNum)
	{
		int result = libusb_claim_interface(handle, interfaceNum);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to claim device interface");
		else
		{
			claimedInterfaces.insert(interfaceNum);
		}

		return hasError;
	}

	bool release_interface(int interfaceNum)
	{
		int result = libusb_release_interface(handle, interfaceNum);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to release device interface");
		else
		{
			claimedInterfaces.erase(interfaceNum);
		}

		return hasError;
	}

	bool set_interface_alt_setting(int interfaceNum, int altSetting)
	{
		int result = libusb_set_interface_alt_setting(handle, interfaceNum, altSetting);

		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to set device alternative interface setting");

		return hasError;
	}

	bool reset()
	{
		int result = libusb_reset_device(handle);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to reset device");
		return hasError;
	}

	//Synchronous api
	/**
	 * @brief Preform's a synchronous bulk transfer 
	 * 
	 * @param endpoint Transfers endpoint buffer
	 * @param data Pointer to be transferred
	 * @param length amount of data to be transferred
	 * @param actual_length Bytes transferred
	 * @param timeout How long to wait before returning with no response 
	 */
	void bulk_transfer(unsigned char endpoint, unsigned char *data, int length, int *actual_length, unsigned int timeout)
	{

		int result = libusb_bulk_transfer(handle, endpoint, data, length, actual_length, timeout);

		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to send bulk transfer");
	}

	//Synchronous
	void control_transfer(uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex, unsigned char *data, uint16_t wLength, unsigned int timeout)
	{
		int result = libusb_control_transfer(handle, bmRequestType, bRequest, wValue, wIndex, data, wLength, timeout);

		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to send control transfer");
	}

	//Synchronous
	void interrupt_transfer(unsigned char endpoint, unsigned char *data, int length, int *actual_length, unsigned int timeout)
	{
		int result = libusb_interrupt_transfer(handle, endpoint, data, length, actual_length, timeout);
				bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to send interrupt transfer");
	}

	void fill_control_transfer(unsigned char *buffer)
	{
		struct libusb_transfer *transfer = libusb_alloc_transfer(0);

		// THe way you would make this
		libusb_fill_control_transfer(transfer, handle, buffer, usb_device_handle_transfer_callback, this, 10);

		int result = libusb_submit_transfer(transfer);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to send transfer");
	}

	void bulk_transfer(unsigned char endpoint, unsigned char *buffer, int length)
	{
		struct libusb_transfer *transfer = libusb_alloc_transfer(0);

		// THe way you would make this
		libusb_fill_control_transfer(transfer, handle, buffer, usb_device_handle_transfer_callback, this, 10);
		libusb_fill_bulk_transfer(transfer, handle, endpoint, buffer, length, usb_device_handle_transfer_callback, this, 10);
		int result = libusb_submit_transfer(transfer);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to send transfer");
	}

	void schedule_iso_packets(unsigned char endpoint, uint8_t *buffer, int frameSize, int numFrames, libusb_transfer_cb_fn callback, void *userPtr)
	{
		struct libusb_transfer *transfer = libusb_alloc_transfer(numFrames);

		libusb_fill_iso_transfer(transfer, handle, endpoint, buffer, frameSize * numFrames, numFrames, callback, userPtr, 0);
		libusb_set_iso_packet_lengths(transfer, frameSize);
		libusb_submit_transfer(transfer);
	}

	bool is_good() const
	{
		return handle;
	}

  private:
	friend struct usb_device;
	usb_device_handle(libusb_device_handle *dev)
		: handle(dev)
	{
	}

	libusb_device_handle *handle;
	std::set<int> claimedInterfaces;
};

struct usb_device
{
	usb_device()
		: handle(nullptr)
	{
	}
	usb_device(libusb_device *dev)
		: handle(dev)
	{
	}

	// usb_device(const usb_device& )
	// {
	// }

	~usb_device()
	{
	}

	usb_device_handle open()
	{
		if (!handle)
			return usb_device_handle();

		libusb_device_handle *deviceHandle = nullptr;
		int result = libusb_open(handle, &deviceHandle);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to open device");

		return std::move(usb_device_handle(deviceHandle));
	}

	struct libusb_device_descriptor get_device_descriptor()
	{
		struct libusb_device_descriptor desc;
		int result = libusb_get_device_descriptor(handle, &desc);
		bool hasError = result < LIBUSB_SUCCESS;
		if (hasError)
			report_error(result, "Failed to get device descriptor");

		return desc;
	}

	bool is_good()
	{
		return handle;
	}
	bool has_device();

  private:
	libusb_device *handle;
};

/**
 * @brief Device list for enumerating current usb devices
 *
 */
struct usb_device_list
{

	struct iterator
	{
		iterator(libusb_device **list)
			: list(list)
		{
		}

		usb_device operator*()
		{
			return usb_device(*list);
		}

		iterator &operator++()
		{
			++list;
			return *this;
		}

		iterator operator++(int)
		{
			iterator prev(list);
			++list;

			return prev;
		}

		bool operator!=(const iterator other) const
		{
			return list != other.list;
		}

	  private:
		libusb_device **list;
	};

	// TODO create iterator

	usb_device_list()
		: size(0), list(nullptr) {}

	usb_device_list(const usb_device_list &) = delete;

	usb_device_list(usb_device_list &&other)
		: list(nullptr)
	{
		std::swap(list, other.list);
		std::swap(size, other.size);
	}

	~usb_device_list()
	{
		if (list)
			libusb_free_device_list(list, 1);
	}

	bool is_good()
	{
		return list;
	}

	iterator begin()
	{
		return iterator(list);
	}

	iterator end()
	{
		return iterator(list + size);
	}

  private:
	friend struct usb_context;
	usb_device_list(int size, libusb_device **listPtr)
		: size(size), list(listPtr)
	{
	}

	int size;
	libusb_device **list;
};

/**
 * @brief object for directly interacting with a libusb context
 *
 */
struct usb_context
{
	usb_context()
		: context(nullptr) {}

	// TODO implement device list
	usb_device_list get_device_list()
	{
		libusb_device **listPtr;

		auto size = libusb_get_device_list(context, &listPtr);
		bool hasError = size < LIBUSB_SUCCESS;
		if (hasError)
			report_error(size, "Failed to get device list");

		return std::move(usb_device_list(size, listPtr));
	}

	int handle_events()
	{
		return libusb_handle_events(context);
	}

  private:
	friend struct usb_library;
	usb_context(::libusb_context *context)
		: context(context) {}

	::libusb_context *context;
};

/**
 * @brief Resource handler for libusb_context
 *
 */
struct usb_library
{
	usb_library(const usb_library &) = delete;
	usb_library(usb_library &&) {}

	usb_library();

	~usb_library();

	usb_context get_context()
	{
		return usb_context(context);
	}

	void set_debug(int level)
	{
		libusb_set_debug(context, level);
	}

	void set_log_callback(libusb_log_cb cb, int mode)
	{
	}

	bool is_good()
	{
		return context;
	}

  private:
	::libusb_context *context;
};
