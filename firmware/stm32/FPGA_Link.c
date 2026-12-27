#include "FPGA_Link.h"

// DMA buffers stay in normal SRAM, not CCMRAM.
__attribute__((aligned(4))) volatile uint8_t fpga_rx_dma_buf[FPGA_LINK_RX_BUFFER_SIZE];
volatile uint16_t fpga_rx_head = 0;
volatile uint16_t fpga_rx_tail = 0;
volatile bool fpga_rx_received = false;
volatile bool fpga_link_error = false;

FPGA_PARSE_DATA_TypeDef fpga_parse_data;
FPGA_PACKET_DATA_TypeDef fpga_packet_data;

static uint8_t fpga_tx_dummy = 0x00;

void FPGA_Link_Init(void) {
	//RCC=================================================================//
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_DMA1EN;
	RCC->APB1ENR |= RCC_APB1ENR_SPI3EN;
	RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
	(void)RCC->AHB1ENR;
	(void)RCC->APB1ENR;
	(void)RCC->APB2ENR;

	RCC->APB1RSTR |= RCC_APB1RSTR_SPI3RST;
	RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI3RST;

	//GPIO=================================================================//
	//PB3 / PB4 / PB5 - SPI3 SCK / MISO / MOSI, AF6.
	//Release PB3 from SWO. SWD on PA13/PA14 is retained.
	DBGMCU->CR &= ~DBGMCU_CR_TRACE_IOEN;
	GPIOB->OTYPER &= ~(GPIO_OTYPER_OT3_Msk | GPIO_OTYPER_OT4_Msk | GPIO_OTYPER_OT5_Msk);
	GPIOB->OSPEEDR &= ~(GPIO_OSPEEDR_OSPEED3_Msk | GPIO_OSPEEDR_OSPEED4_Msk | GPIO_OSPEEDR_OSPEED5_Msk);
	GPIOB->OSPEEDR |= GPIO_OSPEEDR_OSPEED4_Msk;	//MISO output: very high speed.
	GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPD3_Msk | GPIO_PUPDR_PUPD4_Msk | GPIO_PUPDR_PUPD5_Msk);
	GPIOB->PUPDR |= (1U << GPIO_PUPDR_PUPD3_Pos);	//SCK idle high, Mode 3.
	GPIOB->AFR[0] &= ~(GPIO_AFRL_AFSEL3_Msk | GPIO_AFRL_AFSEL4_Msk | GPIO_AFRL_AFSEL5_Msk);
	GPIOB->AFR[0] |= (6U << GPIO_AFRL_AFSEL3_Pos) | (6U << GPIO_AFRL_AFSEL4_Pos) | (6U << GPIO_AFRL_AFSEL5_Pos);
	GPIOB->MODER &= ~(GPIO_MODER_MODER3_Msk | GPIO_MODER_MODER4_Msk | GPIO_MODER_MODER5_Msk);
	GPIOB->MODER |= (2U << GPIO_MODER_MODER3_Pos) | (2U << GPIO_MODER_MODER4_Pos) | (2U << GPIO_MODER_MODER5_Pos);

	//PA4 - SPI3 hardware NSS input, AF6. The STM does not drive CS.
	GPIOA->OTYPER &= ~GPIO_OTYPER_OT4_Msk;
	GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED4_Msk;
	GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD4_Msk;
	GPIOA->PUPDR |= (1U << GPIO_PUPDR_PUPD4_Pos);	//Deselected when undriven.
	GPIOA->AFR[0] &= ~GPIO_AFRL_AFSEL4_Msk;
	GPIOA->AFR[0] |= (6U << GPIO_AFRL_AFSEL4_Pos);
	GPIOA->MODER &= ~GPIO_MODER_MODER4_Msk;
	GPIOA->MODER |= (2U << GPIO_MODER_MODER4_Pos);

	//SPI3=================================================================//
	SPI3->CR1 = 0;
	SPI3->CR2 = 0;
	SPI3->I2SCFGR = 0;					//SPI, not I2S.
	//MSTR=0: slave. SSM=0: hardware NSS. DFF=0: 8 bit.
	//RXONLY=0: full duplex. LSBFIRST=0. Hardware CRC disabled.
	SPI3->CR1 |= SPI_CR1_CPOL | SPI_CR1_CPHA;	//Mode 3.
	//SCLK is supplied by the FPGA; no master baud-rate divider is set.

	//DMA1=================================================================//
	//RX: Stream 0 / Channel 0. TX: Stream 7 / Channel 0.
	//Stream 5 is left free for the old USART2 RX driver.
	DMA1_Stream0->CR &= ~DMA_SxCR_EN;
	while(DMA1_Stream0->CR & DMA_SxCR_EN);
	DMA1_Stream7->CR &= ~DMA_SxCR_EN;
	while(DMA1_Stream7->CR & DMA_SxCR_EN);

	DMA1_Stream0->CR = DMA_SxCR_PL | DMA_SxCR_MINC | DMA_SxCR_CIRC |
		DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE;
	DMA1_Stream0->FCR = 0;				//Direct mode, byte transfers.
	DMA1_Stream0->PAR = (uint32_t)&SPI3->DR;
	DMA1_Stream0->M0AR = (uint32_t)fpga_rx_dma_buf;

	//MISO sends dummy bytes continuously. Protocol ACK generation is separate.
	DMA1_Stream7->CR = DMA_SxCR_PL | DMA_SxCR_CIRC | DMA_SxCR_DIR_0 |
		DMA_SxCR_TEIE | DMA_SxCR_DMEIE;
	DMA1_Stream7->FCR = 0;
	DMA1_Stream7->PAR = (uint32_t)&SPI3->DR;
	DMA1_Stream7->M0AR = (uint32_t)&fpga_tx_dummy;	//MINC=0.

	//EXTI=================================================================//
	//NSS rising edge is a receive event; it does not stop circular DMA.
	//This is not a partial-bit counter or a guaranteed 100 ns pulse detector.
	SYSCFG->EXTICR[1] &= ~SYSCFG_EXTICR2_EXTI4_Msk;
	EXTI->IMR &= ~EXTI_IMR_MR4;
	EXTI->RTSR |= EXTI_RTSR_TR4;
	EXTI->FTSR &= ~EXTI_FTSR_TR4;
	EXTI->PR = EXTI_PR_PR4;
	EXTI->IMR |= EXTI_IMR_MR4;

	//NVIC=================================================================//
	NVIC_SetPriority(DMA1_Stream0_IRQn, 7);
	NVIC_SetPriority(DMA1_Stream7_IRQn, 7);
	NVIC_SetPriority(EXTI4_IRQn, 7);
	NVIC_SetPriority(SPI3_IRQn, 7);
	NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
	NVIC_ClearPendingIRQ(DMA1_Stream7_IRQn);
	NVIC_ClearPendingIRQ(EXTI4_IRQn);
	NVIC_ClearPendingIRQ(SPI3_IRQn);
	NVIC_EnableIRQ(DMA1_Stream0_IRQn);
	NVIC_EnableIRQ(DMA1_Stream7_IRQn);
	NVIC_EnableIRQ(EXTI4_IRQn);
	NVIC_EnableIRQ(SPI3_IRQn);

	FPGA_Link_DMA_Receive_Start();
}

void FPGA_Link_DMA_Receive_Start(void) {
	//Restart discards buffered bytes. Prefer a deselected NSS boundary.
	SPI3->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN | SPI_CR2_ERRIE);
	SPI3->CR1 &= ~SPI_CR1_SPE;
	DMA1_Stream0->CR &= ~DMA_SxCR_EN;
	while(DMA1_Stream0->CR & DMA_SxCR_EN);
	DMA1_Stream7->CR &= ~DMA_SxCR_EN;
	while(DMA1_Stream7->CR & DMA_SxCR_EN);

	DMA1->LIFCR = DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 |
		DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0;
	DMA1->HIFCR = DMA_HIFCR_CFEIF7 | DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CTEIF7 |
		DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTCIF7;
	volatile uint32_t dummy = SPI3->DR;
	dummy = SPI3->SR;						//Clear RXNE/OVR.
	(void)dummy;

	fpga_rx_head = 0;
	fpga_rx_tail = 0;
	fpga_rx_received = false;
	fpga_link_error = false;
	FPGA_Parse_Reset();
	DMA1_Stream0->NDTR = FPGA_LINK_RX_BUFFER_SIZE;
	DMA1_Stream7->NDTR = FPGA_LINK_RX_BUFFER_SIZE;
	DMA1_Stream0->M0AR = (uint32_t)fpga_rx_dma_buf;
	DMA1_Stream7->M0AR = (uint32_t)&fpga_tx_dummy;

	DMA1_Stream0->CR |= DMA_SxCR_EN;
	DMA1_Stream7->CR |= DMA_SxCR_EN;
	SPI3->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN | SPI_CR2_ERRIE;
	SPI3->CR1 |= SPI_CR1_SPE;
}

bool FPGA_Link_Is_Selected(void) {
	return (GPIOA->IDR & GPIO_IDR_ID4) == 0;
}

void DMA1_Stream7_IRQHandler(void) {
	uint32_t status = DMA1->HISR;
	if (status & (DMA_HISR_TEIF7 | DMA_HISR_DMEIF7 | DMA_HISR_FEIF7)) {
		fpga_link_error = true;
	}
	DMA1->HIFCR = status & (DMA_HISR_FEIF7 | DMA_HISR_DMEIF7 | DMA_HISR_TEIF7 |
		DMA_HISR_HTIF7 | DMA_HISR_TCIF7);
}

void SPI3_IRQHandler(void) {
	uint32_t status = SPI3->SR;
	if (status & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_CRCERR | SPI_SR_FRE)) {
		fpga_link_error = true;
	}
	if (status & SPI_SR_OVR) {
		volatile uint32_t dummy = SPI3->DR;
		dummy = SPI3->SR;
		(void)dummy;
	}
	if (status & SPI_SR_MODF) {
		SPI3->CR1 &= ~SPI_CR1_MSTR;			//SR read followed by CR1 write; stay slave.
	}
	if (status & SPI_SR_CRCERR) {
		SPI3->SR &= ~SPI_SR_CRCERR;
	}
}

//FPGA packet protocol==================================================//
//PKT2 v3 / C1. Received values retain FPGA units and bit patterns.
static uint32_t FPGA_CRC32_Update(uint32_t crc, uint8_t byte) {
	crc ^= byte;
	for (uint8_t i = 0; i < 8; i++) {
		if (crc & 1U) {
			crc = (crc >> 1) ^ 0xEDB88320U;
		}
		else {
			crc >>= 1;
		}
	}
	return crc;
}

uint32_t FPGA_CRC32_Calculate(const uint8_t *buf, uint16_t data_length) {
	uint32_t crc = 0xFFFFFFFFU;
	for (uint16_t i = 0; i < data_length; i++) {
		crc = FPGA_CRC32_Update(crc, buf[i]);
	}
	return crc ^ 0xFFFFFFFFU;
}

void FPGA_Parse_Reset(void) {
	memset(&fpga_parse_data, 0, sizeof(fpga_parse_data));
	fpga_parse_data.state = FPGA_SYNC1;
}

//Read at most 64 little-endian bits, including non-byte-aligned INIT fields.
static uint64_t FPGA_Read_Bits(const uint8_t *buf, uint16_t offset, uint8_t width) {
	uint16_t index = offset / 8;
	uint8_t shift = offset % 8;
	uint64_t value = (uint64_t)(buf[index] >> shift);
	for (uint8_t bit = 8 - shift; bit < width; bit += 8) {
		value |= (uint64_t)buf[++index] << bit;
	}
	if (width < 64) {
		value &= (1ULL << width) - 1;
	}
	return value;
}

static void FPGA_Read_Floats(const uint8_t *buf, uint16_t offset, float *values, uint8_t count) {
	for (uint8_t i = 0; i < count; i++) {
		uint32_t bits = (uint32_t)FPGA_Read_Bits(buf, offset + 32 * i, 32);
		memcpy(&values[i], &bits, sizeof(bits));	//Keep signed zero and NaN payload bits.
	}
}

static int32_t FPGA_Read_Int32(const uint8_t *buf, uint16_t offset) {
	uint32_t bits = (uint32_t)FPGA_Read_Bits(buf, offset, 32);
	int32_t value;
	memcpy(&value, &bits, sizeof(value));
	return value;
}

static void FPGA_Read_Tag(const uint8_t *buf, uint16_t offset, FPGA_SAMPLE_TAG_TypeDef *tag) {
	tag->ticks = FPGA_Read_Bits(buf, offset, 64);
	tag->sequence = (uint32_t)FPGA_Read_Bits(buf, offset + 64, 32);
	tag->epoch = (uint32_t)FPGA_Read_Bits(buf, offset + 96, 32);
	tag->valid = FPGA_Read_Bits(buf, offset + 128, 1) != 0;
}

static void FPGA_Read_Stamp(const uint8_t *buf, uint16_t offset, FPGA_STATE_STAMP_TypeDef *stamp) {
	stamp->ticks = FPGA_Read_Bits(buf, offset, 64);
	stamp->epoch = (uint32_t)FPGA_Read_Bits(buf, offset + 64, 32);
}

static void FPGA_Read_State(const uint8_t *buf, uint16_t offset, FPGA_STATE_DATA_TypeDef *state) {
	FPGA_Read_Floats(buf, offset, state->p, 3);
	FPGA_Read_Floats(buf, offset + 96, state->v, 3);
	FPGA_Read_Floats(buf, offset + 192, state->q, 4);
	FPGA_Read_Floats(buf, offset + 320, state->a_b, 3);
	FPGA_Read_Floats(buf, offset + 416, state->w_b, 3);
	FPGA_Read_Floats(buf, offset + 512, state->m_b, 3);
	FPGA_Read_Floats(buf, offset + 608, state->m_world, 3);
}

static void FPGA_Read_IMU(const uint8_t *buf, uint16_t offset, FPGA_IMU_DATA_TypeDef *imu) {
	FPGA_Read_Floats(buf, offset, imu->accel, 3);
	FPGA_Read_Floats(buf, offset + 96, imu->gyro, 3);
}

static void FPGA_Read_GNSS(const uint8_t *buf, uint16_t offset, FPGA_GNSS_DATA_TypeDef *gnss) {
	gnss->fixType = (uint8_t)FPGA_Read_Bits(buf, offset, 8);
	gnss->flags = (uint8_t)FPGA_Read_Bits(buf, offset + 8, 8);
	gnss->numSV = (uint8_t)FPGA_Read_Bits(buf, offset + 16, 8);
	gnss->iTOW = (uint32_t)FPGA_Read_Bits(buf, offset + 24, 32);
	gnss->lon = FPGA_Read_Int32(buf, offset + 56);
	gnss->lat = FPGA_Read_Int32(buf, offset + 88);
	gnss->hMSL = FPGA_Read_Int32(buf, offset + 120);
	gnss->hAcc = (uint32_t)FPGA_Read_Bits(buf, offset + 152, 32);
	gnss->vAcc = (uint32_t)FPGA_Read_Bits(buf, offset + 184, 32);
	gnss->velN = FPGA_Read_Int32(buf, offset + 216);
	gnss->velE = FPGA_Read_Int32(buf, offset + 248);
	gnss->velD = FPGA_Read_Int32(buf, offset + 280);
	gnss->sAcc = (uint32_t)FPGA_Read_Bits(buf, offset + 312, 32);
}

static void FPGA_Read_Baro(const uint8_t *buf, uint16_t offset, FPGA_BARO_DATA_TypeDef *baro) {
	FPGA_Read_Floats(buf, offset, &baro->press, 1);
	FPGA_Read_Floats(buf, offset + 32, &baro->temp, 1);
}

static void FPGA_Read_Result(const uint8_t *buf, uint16_t offset, FPGA_RESULT_DATA_TypeDef *result) {
	result->status = (uint32_t)FPGA_Read_Bits(buf, offset, 32);
	result->flags = (uint32_t)FPGA_Read_Bits(buf, offset + 32, 32);
	result->state_sequence = (uint32_t)FPGA_Read_Bits(buf, offset + 64, 32);
	result->source = (uint32_t)FPGA_Read_Bits(buf, offset + 96, 32);
	result->state_ticks = FPGA_Read_Bits(buf, offset + 128, 64);
	result->covariance_ticks = FPGA_Read_Bits(buf, offset + 192, 64);
	FPGA_Read_Tag(buf, offset + 256, &result->trigger);
	FPGA_Read_Tag(buf, offset + 385, &result->used_imu);
	FPGA_Read_Floats(buf, offset + 514, &result->dt_seconds, 1);
}

static void FPGA_Read_Info(const uint8_t *buf, uint16_t offset, FPGA_INIT_INFO_TypeDef *info) {
	info->status = (uint32_t)FPGA_Read_Bits(buf, offset, 32);
	info->source = (uint32_t)FPGA_Read_Bits(buf, offset + 32, 32);
	FPGA_Read_Tag(buf, offset + 64, &info->trigger);
	info->stage = (uint32_t)FPGA_Read_Bits(buf, offset + 193, 32);
	info->valid_samples = (uint32_t)FPGA_Read_Bits(buf, offset + 225, 32);
	info->initial_valid = FPGA_Read_Bits(buf, offset + 257, 1) != 0;
}

static void FPGA_Read_GNSS_Reference(const uint8_t *buf, uint16_t offset, FPGA_GNSS_REFERENCE_TypeDef *ref) {
	ref->valid = FPGA_Read_Bits(buf, offset, 1) != 0;
	FPGA_Read_Tag(buf, offset + 1, &ref->origin_tag);
	FPGA_Read_GNSS(buf, offset + 130, &ref->origin);
	FPGA_Read_Floats(buf, offset + 474, &ref->lat_to_m_scale, 1);
	FPGA_Read_Floats(buf, offset + 506, &ref->lon_to_m_scale, 1);
}

static void FPGA_Read_Baro_Reference(const uint8_t *buf, uint16_t offset, FPGA_BARO_REFERENCE_TypeDef *ref) {
	ref->valid = FPGA_Read_Bits(buf, offset, 1) != 0;
	FPGA_Read_Tag(buf, offset + 1, &ref->origin_tag);
	FPGA_Read_Baro(buf, offset + 130, &ref->origin);
}

//Only format/layout checks here. Navigation status and validity are kept as received.
static bool FPGA_Check_Layout(void) {
	const uint8_t *header = fpga_parse_data.header;
	uint8_t native_schema = header[36];
	uint8_t native_length = header[37];
	uint8_t aux_schema = header[38];
	uint8_t aux_length = header[39];
	bool init_mode = (fpga_parse_data.flags & 0x01) != 0;

	if (init_mode) {
		if (header[88] & 0xFC) {
			return false;
		}
		for (uint16_t i = 89; i < 125; i++) {
			if (header[i] != 0) {
				return false;
			}
		}
	}
	else if (header[124] & 0xFC) {
		return false;
	}

	if ((fpga_parse_data.kind == FPGA_KIND_INIT) || (fpga_parse_data.kind == FPGA_KIND_ERROR)) {
		if ((native_schema != 0) || (native_length != 0) || (aux_schema != 0) || (aux_length != 0)) {
			return false;
		}
		if (fpga_parse_data.kind == FPGA_KIND_INIT) {
			return (fpga_parse_data.payload[307] & 0x80) == 0;
		}
		return (fpga_parse_data.payload[620] & 0xE0) == 0;
	}

	switch (fpga_parse_data.source) {
		case (FPGA_SOURCE_CONTROL):
			if ((fpga_parse_data.kind == FPGA_KIND_RUN) || (native_schema != 0) || (native_length != 0)) {
				return false;
			}
			break;
		case (FPGA_SOURCE_IMU):
			if ((native_schema != 0x11) || (native_length != 24)) {
				return false;
			}
			break;
		case (FPGA_SOURCE_GNSS):
			if ((native_schema != 0x12) || (native_length != 43)) {
				return false;
			}
			break;
		case (FPGA_SOURCE_MAG):
			if ((native_schema != 0x13) || (native_length != 12)) {
				return false;
			}
			break;
		case (FPGA_SOURCE_BARO):
			if ((native_schema != 0x14) || (native_length != 8)) {
				return false;
			}
			break;
		default:
			return false;
	}
	if (aux_length == 0) {
		if ((fpga_parse_data.kind == FPGA_KIND_RUN) &&
			((fpga_parse_data.source == FPGA_SOURCE_IMU) || (fpga_parse_data.source == FPGA_SOURCE_BARO))) {
			return false;
		}
		return aux_schema == 0;
	}
	if (init_mode) {
		return false;
	}
	if (fpga_parse_data.source == FPGA_SOURCE_IMU) {
		return (aux_schema == 0x21) && (aux_length == 24);
	}
	if (fpga_parse_data.source == FPGA_SOURCE_BARO) {
		return (aux_schema == 0x24) && (aux_length == 4);
	}
	return false;
}

static void FPGA_Read_Observation(const uint8_t *buf, uint16_t offset, FPGA_OBSERVATION_DATA_TypeDef *data) {
	switch (fpga_parse_data.source) {
		case (FPGA_SOURCE_IMU):
			FPGA_Read_IMU(buf, offset, &data->imu);
			break;
		case (FPGA_SOURCE_GNSS):
			FPGA_Read_GNSS(buf, offset, &data->gnss);
			break;
		case (FPGA_SOURCE_MAG):
			FPGA_Read_Floats(buf, offset, data->mag.mag, 3);
			break;
		case (FPGA_SOURCE_BARO):
			FPGA_Read_Baro(buf, offset, &data->baro);
			break;
		default:	//CONTROL source has no native observation.
			break;
	}
}

static void FPGA_Read_Run_Data(FPGA_RUN_DATA_TypeDef *data) {
	const uint8_t *buf = fpga_parse_data.payload;
	FPGA_Read_State(buf, 0, &data->state);
	FPGA_Read_Floats(buf, 704, data->pdiag, 21);
	FPGA_Read_Observation(buf, 172 * 8, &data->observation);
	uint16_t aux_offset = (172 + fpga_parse_data.header[37]) * 8;
	if (fpga_parse_data.header[38] == 0x21) {
		FPGA_Read_IMU(buf, aux_offset, &data->auxiliary.imu);
	}
	else if (fpga_parse_data.header[38] == 0x24) {
		FPGA_Read_Floats(buf, aux_offset, &data->auxiliary.relative_altitude, 1);
	}
}

static void FPGA_Parse_Run(void) {
	FPGA_Read_Run_Data(&fpga_packet_data.data.run);
}

static void FPGA_Parse_Init(void) {
	const uint8_t *buf = fpga_parse_data.payload;
	FPGA_INITIAL_STATE_TypeDef *data = &fpga_packet_data.data.init;
	data->valid = FPGA_Read_Bits(buf, 0, 1) != 0;
	FPGA_Read_Stamp(buf, 1, &data->state_stamp);
	FPGA_Read_State(buf, 97, &data->state);
	FPGA_Read_Floats(buf, 801, data->pdiag, 21);
	FPGA_Read_Tag(buf, 1473, &data->imu_tag);
	FPGA_Read_Tag(buf, 1602, &data->mag_tag);
	FPGA_Read_GNSS_Reference(buf, 1731, &data->gps_reference);
	FPGA_Read_Baro_Reference(buf, 2269, &data->baro_reference);
}

static void FPGA_Parse_Control(void) {
	if (fpga_parse_data.flags & 0x01) {
		FPGA_Read_Observation(fpga_parse_data.payload, 0, &fpga_packet_data.data.control.observation);
	}
	else {
		FPGA_Read_Run_Data(&fpga_packet_data.data.control);
	}
}

static void FPGA_Parse_Error(void) {
	const uint8_t *buf = fpga_parse_data.payload;
	FPGA_ERROR_DATA_TypeDef *data = &fpga_packet_data.data.error;
	FPGA_Read_Info(buf, 0, &data->info);
	FPGA_Read_Baro_Reference(buf, 258, &data->baro_reference);
	FPGA_Read_GNSS_Reference(buf, 452, &data->gps_reference);
	FPGA_Read_Tag(buf, 990, &data->mag_tag);
	FPGA_Read_Tag(buf, 1119, &data->imu_tag);
	FPGA_Read_Tag(buf, 1248, &data->baro_tag);
	FPGA_Read_Baro(buf, 1377, &data->baro);
	FPGA_Read_Floats(buf, 1441, &data->relative_altitude, 1);
	FPGA_Read_Tag(buf, 1473, &data->gps_tag);
	FPGA_Read_GNSS(buf, 1602, &data->gps);
	FPGA_Read_Tag(buf, 1946, &data->imu_scaled_tag);
	FPGA_Read_IMU(buf, 2075, &data->imu_scaled);
	FPGA_Read_Result(buf, 2267, &data->result);
	FPGA_Read_Stamp(buf, 2813, &data->state_stamp);
	FPGA_Read_Floats(buf, 2909, data->pdiag, 21);
	FPGA_Read_State(buf, 3581, &data->state);
	data->capture_faults = (uint32_t)FPGA_Read_Bits(buf, 4285, 32);
	data->valid_groups = (uint16_t)FPGA_Read_Bits(buf, 4317, 12);
	data->check_echo = FPGA_Read_Bits(buf, 4329, 1) != 0;
	data->command = (uint32_t)FPGA_Read_Bits(buf, 4330, 32);
	data->init_record = FPGA_Read_Bits(buf, 4362, 1) != 0;
	for (uint8_t i = 0; i < 43; i++) {
		data->descriptor.observation[i] = (uint8_t)FPGA_Read_Bits(buf, 4363 + 8 * i, 8);
	}
	data->descriptor.test_mode = FPGA_Read_Bits(buf, 4707, 1) != 0;
	data->descriptor.observation_valid = FPGA_Read_Bits(buf, 4708, 1) != 0;
	data->descriptor.observation_len = (uint8_t)FPGA_Read_Bits(buf, 4709, 8);
	data->descriptor.observation_schema = (uint8_t)FPGA_Read_Bits(buf, 4717, 8);
	data->descriptor.operation = (uint8_t)FPGA_Read_Bits(buf, 4725, 8);
	data->descriptor.source = (uint8_t)FPGA_Read_Bits(buf, 4733, 8);
	data->descriptor.accepted_ticks = FPGA_Read_Bits(buf, 4741, 64);
	data->descriptor.sample_ticks = FPGA_Read_Bits(buf, 4805, 64);
	data->descriptor.sample_sequence = (uint32_t)FPGA_Read_Bits(buf, 4869, 32);
	data->descriptor.epoch = (uint32_t)FPGA_Read_Bits(buf, 4901, 32);
	data->descriptor.work = (uint32_t)FPGA_Read_Bits(buf, 4933, 32);
}

static void FPGA_Parse_Packet(void) {
	const uint8_t *buf = fpga_parse_data.header;
	FPGA_PACKET_HEADER_TypeDef *header = &fpga_packet_data.header;
	memset(&fpga_packet_data, 0, sizeof(fpga_packet_data));
	header->kind = fpga_parse_data.kind;
	header->flags = fpga_parse_data.flags;
	header->frame_len = fpga_parse_data.frame_len;
	header->session = FPGA_Read_Bits(buf, 12 * 8, 64);
	header->frame = (uint32_t)FPGA_Read_Bits(buf, 20 * 8, 32);
	header->work = (uint32_t)FPGA_Read_Bits(buf, 24 * 8, 32);
	header->work_epoch = (uint32_t)FPGA_Read_Bits(buf, 28 * 8, 32);
	header->command = (uint32_t)FPGA_Read_Bits(buf, 32 * 8, 32);
	header->observation_schema = buf[36];
	header->observation_len = buf[37];
	header->auxiliary_schema = buf[38];
	header->auxiliary_len = buf[39];
	header->faults = (uint32_t)FPGA_Read_Bits(buf, 40 * 8, 32);
	FPGA_Read_Stamp(buf, 44 * 8, &header->state_stamp);
	if (header->flags & 0x01) {
		FPGA_Read_Info(buf, 56 * 8, &header->detail.info);
	}
	else {
		FPGA_Read_Result(buf, 56 * 8, &header->detail.result);
	}
	header->source = fpga_parse_data.source;
	header->operation = fpga_parse_data.operation;

	switch (header->kind) {
		case (FPGA_KIND_RUN):
			FPGA_Parse_Run();
			break;
		case (FPGA_KIND_INIT):
			FPGA_Parse_Init();
			break;
		case (FPGA_KIND_CONTROL):
			FPGA_Parse_Control();
			break;
		case (FPGA_KIND_ERROR):
			FPGA_Parse_Error();
			break;
		default:
			break;
	}
	fpga_packet_data.job_admit_ticks = FPGA_Read_Bits(fpga_parse_data.trailer, 0, 64);
	fpga_packet_data.record_seal_ticks = FPGA_Read_Bits(fpga_parse_data.trailer, 64, 64);
	fpga_packet_data.crc = fpga_parse_data.crc;
}

bool FPGA_Parse_Data(const uint8_t *buf, uint16_t data_length) {
	fpga_parse_data.read_length = 0;
	if (buf == NULL) {
		return true;
	}

	for (uint16_t i = 0; i < data_length; i++) {
		uint8_t byte = buf[i];
		fpga_parse_data.read_length++;

		switch (fpga_parse_data.state) {
			case (FPGA_SYNC1):
				if (byte == FPGA_SYNC_CHAR1) {
					fpga_parse_data.header[0] = byte;
					fpga_parse_data.crc_cal = FPGA_CRC32_Update(0xFFFFFFFFU, byte);
					fpga_parse_data.state = FPGA_SYNC2;
				}
				break;

			case (FPGA_SYNC2):
				if (byte == FPGA_SYNC_CHAR2) {
					fpga_parse_data.header[1] = byte;
					fpga_parse_data.crc_cal = FPGA_CRC32_Update(fpga_parse_data.crc_cal, byte);
					fpga_parse_data.state = FPGA_SYNC3;
				}
				else if (byte == FPGA_SYNC_CHAR1) {
					fpga_parse_data.crc_cal = FPGA_CRC32_Update(0xFFFFFFFFU, byte);
				}
				else {
					fpga_parse_data.state = FPGA_SYNC1;
				}
				break;

			case (FPGA_SYNC3):
				if (byte == FPGA_SYNC_CHAR3) {
					fpga_parse_data.header[2] = byte;
					fpga_parse_data.crc_cal = FPGA_CRC32_Update(fpga_parse_data.crc_cal, byte);
					fpga_parse_data.state = FPGA_SYNC4;
				}
				else if (byte == FPGA_SYNC_CHAR1) {
					fpga_parse_data.crc_cal = FPGA_CRC32_Update(0xFFFFFFFFU, byte);
					fpga_parse_data.state = FPGA_SYNC2;
				}
				else {
					fpga_parse_data.state = FPGA_SYNC1;
				}
				break;

			case (FPGA_SYNC4):
				if (byte == FPGA_SYNC_CHAR4) {
					fpga_parse_data.header[3] = byte;
					fpga_parse_data.header_idx = 4;
					fpga_parse_data.crc_cal = FPGA_CRC32_Update(fpga_parse_data.crc_cal, byte);
					fpga_parse_data.state = FPGA_HEADER;
				}
				else if (byte == FPGA_SYNC_CHAR1) {
					fpga_parse_data.crc_cal = FPGA_CRC32_Update(0xFFFFFFFFU, byte);
					fpga_parse_data.state = FPGA_SYNC2;
				}
				else {
					fpga_parse_data.state = FPGA_SYNC1;
				}
				break;

			case (FPGA_HEADER):
				fpga_parse_data.header[fpga_parse_data.header_idx++] = byte;
				fpga_parse_data.crc_cal = FPGA_CRC32_Update(fpga_parse_data.crc_cal, byte);

				if (fpga_parse_data.header_idx == FPGA_PACKET_HEADER_SIZE) {
					fpga_parse_data.kind = fpga_parse_data.header[5];
					fpga_parse_data.frame_len = (uint16_t)fpga_parse_data.header[8] |
						((uint16_t)fpga_parse_data.header[9] << 8);
					fpga_parse_data.flags = fpga_parse_data.header[11];
					fpga_parse_data.source = fpga_parse_data.header[125];
					fpga_parse_data.operation = fpga_parse_data.header[126];

					//Check the fixed header and lengths before writing the payload buffer.
					if ((fpga_parse_data.header[4] != 3) ||
						(fpga_parse_data.header[6] != FPGA_PACKET_HEADER_SIZE) ||
						(fpga_parse_data.header[7] != 0) ||
						(fpga_parse_data.header[10] != 0xC1) ||
						(fpga_parse_data.flags & 0xF8) ||
						(fpga_parse_data.header[127] != 0) ||
						(fpga_parse_data.frame_len < FPGA_MIN_PACKET_SIZE) ||
						(fpga_parse_data.frame_len > FPGA_MAX_PACKET_SIZE)) {
						fpga_parse_data.state = FPGA_SYNC1;
						break;
					}

					fpga_parse_data.payload_len = fpga_parse_data.frame_len -
						FPGA_PACKET_HEADER_SIZE - FPGA_PACKET_TRAILER_SIZE - 4;
					uint16_t expected_length = fpga_parse_data.header[37] + fpga_parse_data.header[39];
					switch (fpga_parse_data.kind) {
						case (FPGA_KIND_RUN):	//RUN: state22 + Pdiag21 + native + auxiliary.
							expected_length += 172;
							if (fpga_parse_data.flags & 0x01) {
								expected_length = 0xFFFF;
							}
							break;
						case (FPGA_KIND_INIT):	//INIT: packed initial_state2463bit.
							expected_length = (fpga_parse_data.flags & 0x01) ? 308 : 0xFFFF;
							break;
						case (FPGA_KIND_CONTROL):	//CONTROL: RUN mode includes state/P; INIT mode does not.
							if (!(fpga_parse_data.flags & 0x01)) {
								expected_length += 172;
							}
							else if (fpga_parse_data.header[39] != 0) {
								expected_length = 0xFFFF;
							}
							break;
						case (FPGA_KIND_ERROR):	//ERROR: packed snapshot4965bit.
							expected_length = 621;
							break;
						default:
							expected_length = 0xFFFF;
							break;
					}
					if (fpga_parse_data.payload_len != expected_length) {
						fpga_parse_data.state = FPGA_SYNC1;
						break;
					}

					fpga_parse_data.payload_idx = 0;
					fpga_parse_data.trailer_idx = 0;
					fpga_parse_data.state = (fpga_parse_data.payload_len == 0) ? FPGA_TRAILER : FPGA_PAYLOAD;
				}
				break;

			case (FPGA_PAYLOAD):
				fpga_parse_data.payload[fpga_parse_data.payload_idx++] = byte;
				fpga_parse_data.crc_cal = FPGA_CRC32_Update(fpga_parse_data.crc_cal, byte);
				if (fpga_parse_data.payload_idx == fpga_parse_data.payload_len) {
					fpga_parse_data.state = FPGA_TRAILER;
				}
				break;

			case (FPGA_TRAILER):
				fpga_parse_data.trailer[fpga_parse_data.trailer_idx++] = byte;
				fpga_parse_data.crc_cal = FPGA_CRC32_Update(fpga_parse_data.crc_cal, byte);
				if (fpga_parse_data.trailer_idx == FPGA_PACKET_TRAILER_SIZE) {
					fpga_parse_data.crc = 0;
					fpga_parse_data.crc_idx = 0;
					fpga_parse_data.state = FPGA_CRC;
				}
				break;

			case (FPGA_CRC):
				fpga_parse_data.crc |= (uint32_t)byte << (8 * fpga_parse_data.crc_idx++);
				if (fpga_parse_data.crc_idx == 4) {
					fpga_parse_data.state = FPGA_SYNC1;
					if ((fpga_parse_data.crc == (fpga_parse_data.crc_cal ^ 0xFFFFFFFFU)) && FPGA_Check_Layout()) {
						FPGA_Parse_Packet();
						return false;	//The caller handles kind/header/payload before the next call.
					}
				}
				break;

			default:
				fpga_parse_data.state = FPGA_SYNC1;
				break;
		}
	}
	return true;
}

