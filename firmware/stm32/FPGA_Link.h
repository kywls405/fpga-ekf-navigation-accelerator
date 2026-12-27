#ifndef FPGA_LINK_FPGA_LINK_H_
#define FPGA_LINK_FPGA_LINK_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "system_def.h"

#define FPGA_LINK_RX_BUFFER_SIZE	2048U

#define FPGA_SYNC_CHAR1			0x50	//P
#define FPGA_SYNC_CHAR2			0x4B	//K
#define FPGA_SYNC_CHAR3			0x54	//T
#define FPGA_SYNC_CHAR4			0x32	//2
#define FPGA_PACKET_HEADER_SIZE	128U
#define FPGA_MAX_PAYLOAD_SIZE	621U
#define FPGA_PACKET_TRAILER_SIZE	16U
#define FPGA_MIN_PACKET_SIZE		148U
#define FPGA_MAX_PACKET_SIZE		769U

typedef enum {
	FPGA_KIND_RUN = 1,
	FPGA_KIND_INIT,
	FPGA_KIND_CONTROL,
	FPGA_KIND_ERROR
} FPGA_PACKET_KIND_TypeDef;

typedef enum {
	FPGA_SOURCE_CONTROL = 0,
	FPGA_SOURCE_IMU,
	FPGA_SOURCE_GNSS,
	FPGA_SOURCE_MAG,
	FPGA_SOURCE_BARO
} FPGA_PACKET_SOURCE_TypeDef;

typedef enum {
	FPGA_SYNC1 = 0,
	FPGA_SYNC2,
	FPGA_SYNC3,
	FPGA_SYNC4,
	FPGA_HEADER,
	FPGA_PAYLOAD,
	FPGA_TRAILER,
	FPGA_CRC
} FPGA_DATA_CHECK_TypeDef;

typedef struct {
	FPGA_DATA_CHECK_TypeDef state;	//Parse state; retained between calls.
	uint16_t header_idx;
	uint16_t payload_idx;
	uint16_t trailer_idx;
	uint8_t crc_idx;
	uint16_t read_length;			//Bytes consumed from the current input buffer.
	uint8_t kind;					//1 RUN / 2 INIT / 3 CONTROL / 4 ERROR.
	uint8_t flags;
	uint8_t source;
	uint8_t operation;
	uint16_t frame_len;
	uint16_t payload_len;			//Body only; excludes header, trailer and CRC.
	uint32_t crc;					//CRC received from FPGA.
	uint32_t crc_cal;
	uint8_t header[FPGA_PACKET_HEADER_SIZE];
	uint8_t payload[FPGA_MAX_PAYLOAD_SIZE];
	uint8_t trailer[FPGA_PACKET_TRAILER_SIZE];	//Admit ticks64, then seal ticks64.
} FPGA_PARSE_DATA_TypeDef;
extern FPGA_PARSE_DATA_TypeDef fpga_parse_data;

//Decoded values use normal C alignment. Wire fields are read explicitly.
typedef struct {
	uint64_t ticks;					//FPGA 100 MHz ticks.
	uint32_t sequence;
	uint32_t epoch;
	bool valid;
} FPGA_SAMPLE_TAG_TypeDef;

typedef struct {
	uint64_t ticks;
	uint32_t epoch;
} FPGA_STATE_STAMP_TypeDef;

typedef struct {
	float p[3];						//NED m.
	float v[3];						//NED m/s.
	float q[4];						//w, x, y, z.
	float a_b[3];					//Body m/s^2.
	float w_b[3];					//Body rad/s.
	float m_b[3];					//Body T.
	float m_world[3];				//NED T.
} FPGA_STATE_DATA_TypeDef;

typedef struct {
	float accel[3];					//Body m/s^2, bias not removed.
	float gyro[3];					//Body rad/s, bias not removed.
} FPGA_IMU_DATA_TypeDef;

typedef struct {
	uint8_t fixType;
	uint8_t flags;
	uint8_t numSV;
	uint32_t iTOW;					//ms.
	int32_t lon;						//deg * 1e-7.
	int32_t lat;
	int32_t hMSL;					//mm.
	uint32_t hAcc;
	uint32_t vAcc;
	int32_t velN;					//mm/s.
	int32_t velE;
	int32_t velD;
	uint32_t sAcc;
} FPGA_GNSS_DATA_TypeDef;

typedef struct {
	float mag[3];					//Body T.
} FPGA_MAG_DATA_TypeDef;

typedef struct {
	float press;					//mbar.
	float temp;						//Celsius.
} FPGA_BARO_DATA_TypeDef;

typedef union {
	FPGA_IMU_DATA_TypeDef imu;
	FPGA_GNSS_DATA_TypeDef gnss;
	FPGA_MAG_DATA_TypeDef mag;
	FPGA_BARO_DATA_TypeDef baro;
} FPGA_OBSERVATION_DATA_TypeDef;

typedef union {
	FPGA_IMU_DATA_TypeDef imu;		//Six-point accel scale already applied.
	float relative_altitude;			//BARO, Up m.
} FPGA_AUXILIARY_DATA_TypeDef;

typedef struct {
	uint32_t status;
	uint32_t flags;
	uint32_t state_sequence;
	uint32_t source;
	uint64_t state_ticks;
	uint64_t covariance_ticks;
	FPGA_SAMPLE_TAG_TypeDef trigger;
	FPGA_SAMPLE_TAG_TypeDef used_imu;
	float dt_seconds;
} FPGA_RESULT_DATA_TypeDef;

typedef struct {
	uint32_t status;
	uint32_t source;
	FPGA_SAMPLE_TAG_TypeDef trigger;
	uint32_t stage;
	uint32_t valid_samples;
	bool initial_valid;
} FPGA_INIT_INFO_TypeDef;

typedef struct {
	uint8_t kind;
	uint8_t flags;					//bit0 INIT mode / bit1 echo / bit2 test.
	uint16_t frame_len;
	uint64_t session;
	uint32_t frame;
	uint32_t work;
	uint32_t work_epoch;
	uint32_t command;				//C11 command; not the source enum.
	uint8_t observation_schema;
	uint8_t observation_len;
	uint8_t auxiliary_schema;
	uint8_t auxiliary_len;
	uint32_t faults;
	FPGA_STATE_STAMP_TypeDef state_stamp;
	union {
		FPGA_RESULT_DATA_TypeDef result;	//RUN mode, flags bit0 = 0.
		FPGA_INIT_INFO_TypeDef info;		//INIT mode, flags bit0 = 1.
	} detail;
	uint8_t source;
	uint8_t operation;
} FPGA_PACKET_HEADER_TypeDef;

typedef struct {
	bool valid;
	FPGA_SAMPLE_TAG_TypeDef origin_tag;
	FPGA_GNSS_DATA_TypeDef origin;
	float lat_to_m_scale;			//m per native coordinate LSB.
	float lon_to_m_scale;
} FPGA_GNSS_REFERENCE_TypeDef;

typedef struct {
	bool valid;
	FPGA_SAMPLE_TAG_TypeDef origin_tag;
	FPGA_BARO_DATA_TypeDef origin;
} FPGA_BARO_REFERENCE_TypeDef;

typedef struct {
	FPGA_STATE_DATA_TypeDef state;
	float pdiag[21];					//p/v/theta/a_b/w_b/m_b/m_world, 3 each.
	FPGA_OBSERVATION_DATA_TypeDef observation;
	FPGA_AUXILIARY_DATA_TypeDef auxiliary;
} FPGA_RUN_DATA_TypeDef;

typedef struct {
	bool valid;
	FPGA_STATE_STAMP_TypeDef state_stamp;
	FPGA_STATE_DATA_TypeDef state;
	float pdiag[21];
	FPGA_SAMPLE_TAG_TypeDef imu_tag;
	FPGA_SAMPLE_TAG_TypeDef mag_tag;
	FPGA_GNSS_REFERENCE_TypeDef gps_reference;
	FPGA_BARO_REFERENCE_TypeDef baro_reference;
} FPGA_INITIAL_STATE_TypeDef;

typedef struct {
	uint8_t observation[43];			//Raw descriptor bytes; length is separate.
	bool test_mode;
	bool observation_valid;
	uint8_t observation_len;
	uint8_t observation_schema;
	uint8_t operation;
	uint8_t source;
	uint64_t accepted_ticks;
	uint64_t sample_ticks;
	uint32_t sample_sequence;
	uint32_t epoch;
	uint32_t work;
} FPGA_REQUEST_DESCRIPTOR_TypeDef;

typedef struct {
	FPGA_INIT_INFO_TypeDef info;
	FPGA_BARO_REFERENCE_TypeDef baro_reference;
	FPGA_GNSS_REFERENCE_TypeDef gps_reference;
	FPGA_SAMPLE_TAG_TypeDef mag_tag;
	FPGA_SAMPLE_TAG_TypeDef imu_tag;
	FPGA_SAMPLE_TAG_TypeDef baro_tag;
	FPGA_BARO_DATA_TypeDef baro;
	float relative_altitude;
	FPGA_SAMPLE_TAG_TypeDef gps_tag;
	FPGA_GNSS_DATA_TypeDef gps;
	FPGA_SAMPLE_TAG_TypeDef imu_scaled_tag;
	FPGA_IMU_DATA_TypeDef imu_scaled;
	FPGA_RESULT_DATA_TypeDef result;
	FPGA_STATE_STAMP_TypeDef state_stamp;
	float pdiag[21];
	FPGA_STATE_DATA_TypeDef state;
	uint32_t capture_faults;			//Separate from header.faults.
	uint16_t valid_groups;			//Only marked snapshot groups are valid.
	bool check_echo;
	uint32_t command;
	bool init_record;
	FPGA_REQUEST_DESCRIPTOR_TypeDef descriptor;
} FPGA_ERROR_DATA_TypeDef;

typedef struct {
	FPGA_PACKET_HEADER_TypeDef header;
	union {
		FPGA_RUN_DATA_TypeDef run;
		FPGA_INITIAL_STATE_TypeDef init;
		FPGA_RUN_DATA_TypeDef control;	//INIT mode: observation only; state/P unused.
		FPGA_ERROR_DATA_TypeDef error;
	} data;
	uint64_t job_admit_ticks;
	uint64_t record_seal_ticks;
	uint32_t crc;
} FPGA_PACKET_DATA_TypeDef;
//One global decoded packet. Read it before the next successful parse.
extern FPGA_PACKET_DATA_TypeDef fpga_packet_data;

extern volatile uint8_t fpga_rx_dma_buf[FPGA_LINK_RX_BUFFER_SIZE];
extern volatile uint16_t fpga_rx_head;
extern volatile uint16_t fpga_rx_tail;
extern volatile bool fpga_rx_received;
extern volatile bool fpga_link_error;

// SPI3 slave, Mode 3, 8 bit, MSB first. No READY GPIO.
// PB3 SCK / PB4 MISO / PB5 MOSI / PA4 hardware NSS, all AF6.
void FPGA_Link_Init(void);
void FPGA_Link_DMA_Receive_Start(void);

// Main reads rx_tail..rx_head, handles wrap, then advances rx_tail.
// Drain before DMA laps the unread data.
bool FPGA_Link_Is_Selected(void);

void FPGA_Parse_Reset(void);
uint32_t FPGA_CRC32_Calculate(const uint8_t *buf, uint16_t data_length);
// Like UBX_Parse_Data: false = one decoded packet, true = no complete valid packet.
// On false, read fpga_packet_data, then resume at buf + fpga_parse_data.read_length.
// Partial/invalid input preserves the last decoded packet. Single task caller.
// This decodes received values only; applying them and logging are done by Main.
bool FPGA_Parse_Data(const uint8_t *buf, uint16_t data_length);

void DMA1_Stream7_IRQHandler(void);
void SPI3_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* FPGA_LINK_FPGA_LINK_H_ */
