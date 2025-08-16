
#include "primary_system_interface.h"
#include "usb_driver.h"
#include "fifo_buffer.h"

struct buffer_t primarySystemInterfaceCommandBacklog[4];

struct fifo_buffer psiCommandBuffer = {
	.head = 0,
	.tail = 0,
	.size = 4,
	.stride = sizeof(struct buffer_t),
	.data = (uint8_t *)primarySystemInterfaceCommandBacklog};

void primary_system_interface_submit_usb_buffer(struct buffer_t buff)
{
	FIFO_WRITE(psiCommandBuffer, buff);
	deref_usb_buffer(buff.data);
}

void primary_system_interface_task()
{
	while (fifo_has_data(&psiCommandBuffer))
	{
		struct buffer_t currentBuffer;
		FIFO_READ(psiCommandBuffer, currentBuffer);

		deref_usb_buffer(currentBuffer.data);
	}
}
