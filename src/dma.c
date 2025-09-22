
#include "dma.h"
#include "common.h"
#include <assert.h>
#include <hardware/dma.h>
#include <hardware/irq.h>

typedef struct dma_irq_callback
{
	void *userData;
	dma_interrupt_callback_func func;
} dma_irq_callback_t;

#define DMA_CHANNEL_COUNT 16

dma_irq_callback_t dmaSharedIrqCallbacks[DMA_CHANNEL_COUNT];

// void dma_shared_irq0_handler()
// {
// 	// dma_hw->ints0

// // dma_channel_get_irq0_status();
// }

// void dma_shared_irq1_handler()
// {

// }

// void dma_shared_irq2_handler()
// {

// }

void dma_shared_irq3_handler()
{
	uint32_t requestsToClear = 0;
	for (int i = 0; i < DMA_CHANNEL_COUNT; i++)
	{
		if (dma_hw->ints3 & (1u << i))
		{
			dmaSharedIrqCallbacks[i].func(dmaSharedIrqCallbacks[i].userData);
			requestsToClear |= (1u << i);
		}
	}
	dma_hw->ints3 = requestsToClear;
}

void init_dma_shared_irq_handlers()
{
	set_irq_handler(DMA_IRQ_3, dma_shared_irq3_handler);
}

void enable_dma_interrupt_request(int channel, dma_interrupt_callback_func func, void *userData)
{
	assert(0 <= channel && channel < DMA_CHANNEL_COUNT);
	dmaSharedIrqCallbacks[channel].func = func;
	dmaSharedIrqCallbacks[channel].userData = userData;
	hw_set_bits(&dma_hw->inte3, 1u << channel);
}

void disable_dma_interrupt_request(int channel)
{
	assert(0 <= channel && channel < DMA_CHANNEL_COUNT);
	dmaSharedIrqCallbacks[channel].func = 0;
	dmaSharedIrqCallbacks[channel].userData = 0;
	hw_clear_bits(&dma_hw->inte3, 1u << channel);
}