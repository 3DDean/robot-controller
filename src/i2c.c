#include "hardware/i2c.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "i2c.h"
#include "icm200948_regs.h"
#include "stdint.h"
#include <pico/time.h>
#include <stdbool.h>

typedef struct dma_transfer_request
{
	dma_channel_config config;
	uint32_t transferCount;
	uint8_t *readAddress;
	uint8_t *writeAddress;
} dma_transfer_request;

typedef struct i2c_instance
{
	i2c_inst_t *instance;

	uint32_t dmaTransferCtl;
	uint32_t dmaTransferReception;

	uint transceiverChannel;
	uint controlChannel;
	// TODO make a ring buffer
	dma_transfer_request requests[3];

	dma_transfer_request emptyRequest;
} i2c_instance;

i2c_instance i2cInstances[2];

void schedule_transfer(i2c_instance *instance, void *ptr, uint32_t size)
{
}

void schedule_reception(i2c_instance *instance, void *ptr, uint32_t size)
{
}

dma_channel_config init_transfer_ctl_register(i2c_instance *instance)
{
	dma_channel_config transferConfigConfig = dma_channel_get_default_config(instance->transceiverChannel);
	channel_config_set_transfer_data_size(&transferConfigConfig, DMA_SIZE_8);

	channel_config_set_read_increment(&transferConfigConfig, true);
	channel_config_set_write_increment(&transferConfigConfig, false);
	channel_config_set_dreq(&transferConfigConfig, i2c_get_dreq(instance->instance, true));
	// channel_config_set_chain_to(&transferConfigConfig, instance->controlChannel);
	return transferConfigConfig;
}

dma_channel_config init_reception_ctl_register(i2c_instance *instance)
{
	dma_channel_config transceiverConfig = dma_channel_get_default_config(instance->transceiverChannel);
	channel_config_set_transfer_data_size(&transceiverConfig, DMA_SIZE_8);

	channel_config_set_read_increment(&transceiverConfig, false);
	channel_config_set_write_increment(&transceiverConfig, true);
	channel_config_set_dreq(&transceiverConfig, i2c_get_dreq(instance->instance, false));
	// channel_config_set_chain_to(&transceiverConfig, instance->controlChannel);

	return transceiverConfig;
}

// uint result = 0;
// Could use dma incr write rev to set stop bit then send data

i2c_inst_t *get_i2c_inst(i2c_instance *ptr)
{
	return ptr->instance;
}

i2c_instance *init_i2c(uint index, uint baudrate)
{
	gpio_set_function(0, GPIO_FUNC_I2C);
	gpio_set_function(1, GPIO_FUNC_I2C);

	// i2c_inst_t *instance = i2c_get_instance(index);
	i2cInstances[index].instance = i2c_get_instance(index);
	i2c_init(i2cInstances[index].instance, baudrate);
	i2c_set_slave_mode(i2cInstances[index].instance, false, 0x0);
	i2cInstances[index].controlChannel = dma_claim_unused_channel(true);
	i2cInstances[index].transceiverChannel = dma_claim_unused_channel(true);

	// i2cInstances[index].requests[0].config
	// TODO setup transfer address
	// TODO

	// const uint8_t *src, size_t len, bool nostop, absolute_time_t until)
	// i2cInstances[index].requests[0].config = init_transfer_ctl_register(&i2cInstances[index]);
	// i2cInstances[index].requests[0].writeAddress = (void*)&i2cInstances[index].instance->hw->data_cmd;
	// i2cInstances[index].requests[0].readAddress = &imuCommand;
	// i2cInstances[index].requests[0].transferCount = sizeof(imuCommand);

	// data_cmd

	i2cInstances[index].requests[1].config = init_reception_ctl_register(&i2cInstances[index]);
	i2cInstances[index].requests[1].readAddress = (void *)&i2cInstances[index].instance->hw->data_cmd;
	// i2cInstances[index].requests[1].writeAddress = (void *)imuData;
	// i2cInstances[index].requests[1].transferCount = sizeof(imuData);

	dma_channel_config controlBlockConfig = dma_channel_get_default_config(i2cInstances[index].controlChannel);

	channel_config_set_read_increment(&controlBlockConfig, true);
	channel_config_set_write_increment(&controlBlockConfig, true);
	channel_config_set_ring(&controlBlockConfig, true, 4);
	channel_config_set_chain_to(&controlBlockConfig, i2cInstances[index].transceiverChannel);
	uint8_t test = 0xEA;
	// TODO figure out ring size
	//   uart_get_dreq_num(uartInstance, true)
	//  Set
	//  ,
	// TODO look at why I am not getting the correct data
	// channel_config_set_ring(&controlBlockConfig, true, 3);

	// ( | DMA_CH0_CTRL_TRIG_INCR_READ_BITS) & ~DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS;
	// c->ctrl
	dma_channel_configure(
		i2cInstances[index].controlChannel,
		&controlBlockConfig,
		&dma_hw->ch[i2cInstances[index].transceiverChannel].al2_ctrl,
		i2cInstances[index].requests,
		sizeof(dma_transfer_request), false);

	i2cInstances[index].instance->hw->tar = 0x69;

	i2cInstances[index].instance->hw->data_cmd = 0 | 1 << 10;
	// uint8_t enableDevice[2] = {7, 63};

	return &i2cInstances[index];
}