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

struct control_transfer_buffer
{
	libusb_control_setup setup;
	unsigned char data[];
};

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

	/**
	 * @brief Detaches the kernal driver for an interface allowing it to be claimed by libusb
	 *
	 * @param interfaceNum Interface to claim
	 * @return libusb_error
	 */
	libusb_error detach_kernal_driver(int interfaceNum)
	{
		return (libusb_error)libusb_detach_kernel_driver(handle, interfaceNum);
	}

	/**
	 * @brief Attaches the linux kernal to the interface
	 * 
	 * @param interfaceNumber 
	 * @return libusb_error 
	 */
	libusb_error attach_kernel_driver(int interfaceNumber)
	{
		return (libusb_error)libusb_attach_kernel_driver(handle, interfaceNumber);
	}

	/**
	 * @brief Set's whether libusb should automatically detect the kernal driver for an interface
	 *
	 * @param enable
	 * @return libusb_error
	 */
	libusb_error set_auto_detach_kernel_driver(int enable)
	{
		return (libusb_error)libusb_set_auto_detach_kernel_driver(handle, enable);
	}

	/**
	 * @brief Get's the bConfigurationValue of the currently active configuration.
	 *
	 * @param configuration Configuration identifier
	 * @return libusb_error result
	 */
	libusb_error get_configuration(int configuration)
	{
		return (libusb_error)libusb_set_configuration(handle, configuration);
	}

	/**
	 * @brief Set the active configuration for device
	 *
	 * @param configuration Configuration identifier
	 * @return libusb_error result
	 */
	libusb_error set_configuration(int configuration)
	{
		return (libusb_error)libusb_set_configuration(handle, configuration);
	}

	/**
	 * @brief Claim a usb interface for this device
	 *
	 * @param interfaceNum Interface identifier for the desired interface
	 * @return libusb_error result
	 */
	libusb_error claim_interface(int interfaceNum)
	{
		int result = libusb_claim_interface(handle, interfaceNum);

		if (result == LIBUSB_SUCCESS)
		{
			claimedInterfaces.insert(interfaceNum);
		}

		return (libusb_error)result;
	}

	/**
	 * @brief Release a previously claimed usb interface
	 *
	 * @param interfaceNum
	 * @return libusb_error result
	 */
	libusb_error release_interface(int interfaceNum)
	{
		int result = libusb_release_interface(handle, interfaceNum);

		if (result == LIBUSB_SUCCESS)
		{
			claimedInterfaces.erase(interfaceNum);
		}

		return (libusb_error)result;
	}

	/**
	 * @brief Set the alternative interface to use for a usb device. This allows the device to
	 *
	 * @param interfaceNum Interface identifier for previously claimed device
	 * @param altSetting Alternative Interface identifier to set as active
	 * @return libusb_error
	 */
	libusb_error set_interface_alt_setting(int interfaceNum, int altSetting)
	{
		return (libusb_error)libusb_set_interface_alt_setting(handle, interfaceNum, altSetting);
	}

	/**
	 * @brief Sends a reset request to usb device
	 *
	 * @return libusb_error function result
	 */
	libusb_error reset()
	{
		return (libusb_error)libusb_reset_device(handle);
	}

	/**
	 * @brief Clear a halt condition on a usb endpoint
	 *
	 * @return libusb_error
	 */
	libusb_error clear_halt(unsigned char endpoint)
	{
		return (libusb_error)libusb_clear_halt(handle, endpoint);
	}

	/**
	 * @brief Send a bulk transfer to the usb device using libusb's synchronous api
	 *
	 * @param endpoint Transfers endpoint
	 * @param data Pointer to be transferred
	 * @param length amount of data to be transferred
	 * @param actual_length Bytes transferred
	 * @param timeout How long to wait before returning with no response
	 * @return libusb_error Function result
	 */
	libusb_error bulk_transfer(unsigned char endpoint, unsigned char *data, int length, int *actual_length, unsigned int timeout)
	{
		return (libusb_error)libusb_bulk_transfer(handle, endpoint, data, length, actual_length, timeout);
	}

	/**
	 * @brief Sends a control transfer to the usb device  using the lib usb synchronous api
	 *
	 * @param bmRequestType Packet request field
	 * @param bRequest Request feild for this packet
	 * @param wValue Value feild for the packet
	 * @param wIndex Index feild for the packet
	 * @param data Data buffer for the packet
	 * @param wLength Length of the setup packet, should be at least
	 * @param timeout How long to wait(milliseconds) before giving up
	 * @return libusb_error Function result
	 */
	libusb_error control_transfer(uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue, uint16_t wIndex, unsigned char *data, uint16_t wLength, unsigned int timeout)
	{
		return (libusb_error)libusb_control_transfer(handle, bmRequestType, bRequest, wValue, wIndex, data, wLength, timeout);
	}

	/**
	 * @brief Sends a interrupt transfer to the usb device using libusb synchronous api
	 *
	 * @param endpoint Transfers endpoint
	 * @param data Data to be transferred
	 * @param length Amount to transfer
	 * @param actual_length Amount transferred/received
	 * @param timeout How long to wait before giving up on the transfer
	 * @return libusb_error Function result
	 */
	libusb_error interrupt_transfer(unsigned char endpoint, unsigned char *data, int length, int *actual_length, unsigned int timeout)
	{
		return (libusb_error)libusb_interrupt_transfer(handle, endpoint, data, length, actual_length, timeout);
	}

	/**
	 * @brief  Sends a control transfer to the device using the libusb async protocol
	 *
	 * @param buffer Transfer buffer
	 * @param timeout How long to wait before giving up
	 * @return libusb_error result
	 */
	libusb_error fill_control_transfer(control_transfer_buffer *buffer, unsigned int timeout)
	{
		struct libusb_transfer *transfer = libusb_alloc_transfer(0);
		libusb_fill_control_transfer(transfer, handle, (unsigned char *)buffer, usb_device_handle_transfer_callback, this, timeout);

		return (libusb_error)libusb_submit_transfer(transfer);
	}

	/**
	 * @brief Send a bulk transfer to the usb device using libusb's synchronous api
	 *
	 * @param endpoint Usb endpoint
	 * @param buffer Data buffer
	 * @param length Length of data buffer
	 * @return libusb_error result
	 */
	libusb_error bulk_transfer(unsigned char endpoint, unsigned char *buffer, int length)
	{
		struct libusb_transfer *transfer = libusb_alloc_transfer(0);

		// THe way you would make this
		libusb_fill_bulk_transfer(transfer, handle, endpoint, buffer, length, usb_device_handle_transfer_callback, this, 10);
		return (libusb_error)libusb_submit_transfer(transfer);
	}

	/**
	 * @brief Schedule iso packet transfers
	 *
	 * @param endpoint Usb endpoint
	 * @param buffer Data buffer
	 * @param frameSize Size of frames in bytes?
	 * @param numFrames Number of frames
	 * @param callback Function callback
	 * @param userPtr Pointer to user data
	 * @return libusb_error result
	 */
	libusb_error schedule_iso_packets(unsigned char endpoint, uint8_t *buffer, int frameSize, int numFrames, libusb_transfer_cb_fn callback, void *userPtr)
	{
		struct libusb_transfer *transfer = libusb_alloc_transfer(numFrames);

		libusb_fill_iso_transfer(transfer, handle, endpoint, buffer, frameSize * numFrames, numFrames, callback, userPtr, 0);
		libusb_set_iso_packet_lengths(transfer, frameSize);
		return (libusb_error)libusb_submit_transfer(transfer);
	}

	bool is_good() const
	{
		return handle;
	}

  private:
  	friend struct usb_context;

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
		: mSize(0), list(nullptr) {}

	usb_device_list(const usb_device_list &) = delete;

	usb_device_list(usb_device_list &&other)
		: list(nullptr)
	{
		std::swap(list, other.list);
		std::swap(mSize, other.mSize);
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
		return iterator(list + mSize);
	}

	int size() const
	{
		return mSize;
	}

  private:
	friend struct usb_context;
	usb_device_list(int mSize, libusb_device **listPtr)
		: mSize(mSize), list(listPtr)
	{
	}

	int mSize;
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

	usb_device_handle open_device(int fd)
	{
		usb_device_handle deviceHandle;
		if(int result = libusb_wrap_sys_device(context, fd, &deviceHandle.handle))
		{
			report_error(result, "Failed to get device list");

		}
		return std::move(deviceHandle);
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
