#ifndef DMA_INCLUDE
#define DMA_INCLUDE
#include "hardware/dma.h"

enum dma_address_transformation
{
	dma_address_fixed = 0b00,
	dma_address_increment = 0b01,
	dma_address_decrement = 0b11,
	dma_address_skip_alternative = 0b10
};

#define DMA_ADDRESS_INCREMENT_MASK 0x1
#define DMA_ADDRESS_REVERSE_INCREMENT_MASK 0x2

#define DMA_RING_READ false
#define DMA_RING_WRITE true

#define DMA_TREQ_DEFAULT DREQ_FORCE

#define DMA_ENDLESS_TRANSFER_MODE (0x1 << 28)
#define UART_DREQ_TRANSFER true
#define UART_DREQ_RECEPTION false

typedef void (*dma_interrupt_callback_func)(void*);


// Helper structure to make it code more readable
typedef struct 
{

	enum dma_channel_transfer_size transferSize;
	enum dma_address_transformation readAddressTransformation;
	enum dma_address_transformation writeAddressTransformation;

	// Set to zero to disable, 4 bits
	uint ringSize;
	//0 = wraps the read address, 1 wraps the write address
	bool ringTarget;

	// Defaults to zero, to disable set to channel value,
	int chainToTarget;

	//6 bits, and used to set pacing, see dreq_num_rp2350 
	enum dreq_num_rp2350 treqSelect;

	//Only raise interrupt request on a null block
	bool irqQuiet;

	//Does nothing for a byte (8 bit) transfer, swap bytes for each halfword(16bit) transfers, swap bytes in reverse order for word(32bit) transfers
	bool byteSwap;

	//If channel is visible to control block hardware
	bool sniffEnable;

	bool enabled;

} dma_channel_config_helper_t;




static inline void channel_config_set_read_reverse_increment(dma_channel_config *c, bool incr)
{
	c->ctrl = incr ? (c->ctrl | DMA_CH0_CTRL_TRIG_INCR_READ_REV_BITS) : (c->ctrl & ~DMA_CH0_CTRL_TRIG_INCR_READ_BITS);
}

static inline void channel_config_set_write_reverse_increment(dma_channel_config *c, bool incr)
{
	c->ctrl = incr ? (c->ctrl | DMA_CH0_CTRL_TRIG_INCR_WRITE_REV_BITS) : (c->ctrl & ~DMA_CH0_CTRL_TRIG_INCR_WRITE_REV_BITS);
}

static inline dma_channel_config dma_get_register_config(const dma_channel_config_helper_t config)
{
	dma_channel_config channel = {0};
	channel_config_set_transfer_data_size(&channel,	config.transferSize);
	
	channel_config_set_read_increment(&channel, config.readAddressTransformation & DMA_ADDRESS_INCREMENT_MASK);
	channel_config_set_read_reverse_increment(&channel, config.readAddressTransformation & DMA_ADDRESS_REVERSE_INCREMENT_MASK);

	channel_config_set_write_increment(&channel, config.writeAddressTransformation & DMA_ADDRESS_INCREMENT_MASK);
	channel_config_set_write_reverse_increment(&channel, config.writeAddressTransformation & DMA_ADDRESS_REVERSE_INCREMENT_MASK);

	channel_config_set_chain_to(&channel, config.chainToTarget);
	channel_config_set_ring(&channel, config.ringTarget, config.ringSize);

	channel_config_set_dreq(&channel, config.treqSelect);

	channel_config_set_irq_quiet(&channel, config.irqQuiet);

	channel_config_set_bswap(&channel, config.byteSwap);
	channel_config_set_sniff_enable(&channel, config.sniffEnable);
	channel_config_set_enable(&channel, config.enabled);
	return channel;
}

void init_dma_shared_irq_handlers();


void enable_dma_interrupt_request(int channel, dma_interrupt_callback_func func, void* userData);


void disable_dma_interrupt_request(int channel);


#endif