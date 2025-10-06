#include <phApp_Init.h>
#include "nrf_comm_protocol.h"
#include "nrf_comm.h"
#include "nfc_comm.h"
#include "ota.h"
#include "picc_manager.h"
#include "device_manager.h"
#include <FreeRTOS.h>
#include <semphr.h>
#include <message_buffer.h>
#include <string.h>
#include <cr_section_macros.h>
#include "SmartLock.h"

#define NRF_HEART_BEAT_REQUEST_PERIOD_MS			1000

#define NRF_COMM_PROTOCOL_BUF_LENGTH				164


static void NRF_COMM_ERROR_handle(void);
static void NRF_COMM_RX_CMPLT_handle(void);
static void NRF_COMM_TX_CMPLT_handle(void);

static NRF_COMM_Results_t NRF_COMM_PROTOCOL_IN_DATA_process(void);

static void nrfCommDataExchangeTask(void *pvParameters);
static TaskHandle_t nrfCommDataExchangeTaskHandler = NULL;

static void nrfCommHeartbeatTask(void *pvParameters);

volatile SemaphoreHandle_t nrfCommPeriphReadySemHandle;

volatile SemaphoreHandle_t nrfReadySemHandle;

volatile SemaphoreHandle_t nrfCommOutDataSendMutex;

volatile StreamBufferHandle_t nrfCommOutDataMsgBuffer;

volatile SemaphoreHandle_t nrfSendNotInProgressMutex;

uint8_t NRF_COMM_PROTOCOL_TX_Buf[NRF_COMM_PROTOCOL_BUF_LENGTH] = {0};

uint8_t NRF_COMM_PROTOCOL_OUT_Buf[NRF_COMM_PROTOCOL_BUF_LENGTH] = {0};

uint8_t NRF_COMM_PROTOCOL_RX_Buf[NRF_COMM_PROTOCOL_BUF_LENGTH] = {0};


//-------------------------------------------------------------
void NRF_COMM_PROTOCOL_init(void)
{
	// Create semaphore to switch on when SPI peripheral is ready
	nrfCommPeriphReadySemHandle = xSemaphoreCreateBinary();

	// Create semaphore to switch in case NRF ready to respond
	nrfReadySemHandle = xSemaphoreCreateBinary();

	// Create mutex to protect protocol data buffer
	nrfCommOutDataSendMutex = xSemaphoreCreateMutex();

	nrfSendNotInProgressMutex = xSemaphoreCreateMutex();

	// Create message buffer to hold data to be sent
	nrfCommOutDataMsgBuffer = xMessageBufferCreate(128);

	// Initialize peripheral
	NRF_COMM_init(NRF_COMM_ERROR_handle, NRF_COMM_RX_CMPLT_handle, NRF_COMM_TX_CMPLT_handle);

	// Create input data processing task
	xTaskCreate(nrfCommDataExchangeTask, "NrfDataExchange", 100, NULL, 3, &nrfCommDataExchangeTaskHandler);

	// Create heartbeat data exchange task
	xTaskCreate(nrfCommHeartbeatTask, "NrfHeartbeat", 100, NULL, 2, NULL);

	// Give semaphore to be able to send data
	xSemaphoreGive(nrfCommPeriphReadySemHandle);

	// Give semaphore to be able to send data
	xSemaphoreGive(nrfCommOutDataSendMutex);
}

//-------------------------------------------------------------
void nrfCommHeartbeatTask(void *pvParameters)
{
	for(;;)
	{
		// Wait for delay between requests
		vTaskDelay(pdMS_TO_TICKS(NRF_HEART_BEAT_REQUEST_PERIOD_MS));

		// Send heart beat data request
		NRF_COMM_PROTOCOL_DATA_send(PN_HEART_BEAT_STATUS, (uint8_t *)DEVICE_STATUS_get(), sizeof(NFC_COMM_Status_t));
	}
}

//-------------------------------------------------------------
// Sends data and waits for it to be fully transmitted
void NRF_COMM_PROTOCOL_DATA_send_sync(PN_COM_CMD_t cmd, uint8_t *data, uint16_t size) {
    // Wait until all queued data sent and last transmission completes
	xSemaphoreTake(nrfCommPeriphReadySemHandle, portMAX_DELAY);
	xSemaphoreGive(nrfCommPeriphReadySemHandle); // Restore for next send

	// Queue the data using the async send function
    NRF_COMM_PROTOCOL_DATA_send(cmd, data, size);

    // Wait until the buffer is empty (all queued data sent) and last transmission completes
//    while (xMessageBufferIsEmpty(nrfCommOutDataMsgBuffer) == pdFALSE) {
        xSemaphoreTake(nrfCommPeriphReadySemHandle, portMAX_DELAY);
        xSemaphoreGive(nrfCommPeriphReadySemHandle); // Restore for next send
//    }

        // Ensure the task isn’t mid-transmission
        xSemaphoreTake(nrfSendNotInProgressMutex, portMAX_DELAY);
        xSemaphoreGive(nrfSendNotInProgressMutex);
}

//-------------------------------------------------------------
void NRF_COMM_PROTOCOL_DATA_send(PN_COM_CMD_t cmd, uint8_t *data, uint16_t size)
{
	uint16_t idx = 0;
    const size_t timeout_max = 50;

	// Take mutex
	xSemaphoreTake(nrfCommOutDataSendMutex, portMAX_DELAY);

	// Add header
	*((uint16_t *)&NRF_COMM_PROTOCOL_TX_Buf[idx]) = PN_COMM_PROTOCOL_HEADER;
	idx += 2;

	// Add size
	*((uint16_t *)&NRF_COMM_PROTOCOL_TX_Buf[idx]) = size + 3;
	idx += 2;

	// Add cmd
	NRF_COMM_PROTOCOL_TX_Buf[idx] = cmd;
	idx += 1;

	// Add payload
	for(uint16_t i = 0; i < size; i++)
	{
		NRF_COMM_PROTOCOL_TX_Buf[idx] = data[i];
		idx += 1;
	}

	// Add crc16
	*((uint16_t *)&NRF_COMM_PROTOCOL_TX_Buf[idx]) = NRF_COMM_PROTOCOL_CRC16_calculate(NRF_COMM_PROTOCOL_TX_Buf, idx);
	idx += 2;

	// Check if there is enough place in message buffer
    for (int c = 0; c < timeout_max; c++) {
        if (xMessageBufferSpacesAvailable(nrfCommOutDataMsgBuffer) >= idx) {
            xMessageBufferSend(nrfCommOutDataMsgBuffer, NRF_COMM_PROTOCOL_TX_Buf, idx, 0);
            break;
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
//	if(xMessageBufferSpacesAvailable(nrfCommOutDataMsgBuffer) >= (idx))
//	{
//		// Add packet data to message buffer
//		xMessageBufferSend(nrfCommOutDataMsgBuffer, NRF_COMM_PROTOCOL_TX_Buf, idx, portMAX_DELAY);
//	}

	// Give mutes to enable new portion of data to be written
	xSemaphoreGive(nrfCommOutDataSendMutex);
}

//-------------------------------------------------------------
void nrfCommDataExchangeTask(void *pvParameters)
{
	phOsal_ThreadSecureStack(256);
	PN_COM_CMD_t cmd;
	uint16_t bytes_to_receive;
	uint16_t data_size;


	for(;;)
	{
		xSemaphoreTake(nrfSendNotInProgressMutex, portMAX_DELAY);

		// Wait for notification that data to send buffer is updated with new data
		xSemaphoreTake(nrfCommPeriphReadySemHandle, portMAX_DELAY);

		// Wait until message buffer is not empty
		data_size = xMessageBufferReceive(nrfCommOutDataMsgBuffer, NRF_COMM_PROTOCOL_OUT_Buf, sizeof(NRF_COMM_PROTOCOL_OUT_Buf), portMAX_DELAY);

		// Save cmd
		cmd = NRF_COMM_PROTOCOL_OUT_Buf[4];

		// Start data sending
		NRF_COMM_DATA_exchange(NRF_COMM_PROTOCOL_OUT_Buf, NRF_COMM_PROTOCOL_RX_Buf, data_size);

		// Wait until data exchange complete
		xSemaphoreTake(nrfCommPeriphReadySemHandle, portMAX_DELAY);
		xSemaphoreGive(nrfSendNotInProgressMutex);

		// Wait until nrf process data and ready to send response (by pin interrupt or by delay)
		//vTaskDelay(pdMS_TO_TICKS(2));
		xSemaphoreTake(nrfReadySemHandle, pdMS_TO_TICKS(2));

		// Start response reception
		switch (cmd)
		{
		    case PN_NFC_READ_DATA:
		    case PN_CARD_WRITE_FEEDBACK:
		    case PN_CARD_READ_ERROR:
		    case PN_HEART_BEAT_STATUS:
		    case PN_GW_READ_DATA_CHUNK:
		    case PN_GW_READ_DATA_END:
		        bytes_to_receive = 8; 						  // header + size + cmd + success byte + crc16
		        break;

		    case PN_WRITE_CARD:
		        bytes_to_receive = NFC_WRITE_DATA_SIZE + 7;   // header + size + cmd + bytes to write + crc16
		        break;

		    case PN_SETTINGS:
		        bytes_to_receive = sizeof(PN_Settings_t) + 7; // header + size + cmd + bytes to write + crc16
		        break;

		    case PN_OTA_UPDATE:
		        bytes_to_receive = sizeof(PN_OTA_Data_t) + 7; // header + size + cmd + bytes to write + crc16
		        break;

		    default:
		        continue; 									  // Skip to next iteration if cmd doesn’t match
		}
		// Set TX buffer to all 0s as dummy bytes
		for(uint16_t i = 0; i < bytes_to_receive; i++) {
			NRF_COMM_PROTOCOL_OUT_Buf[i] = 0;
		}

		// Start data sending
		NRF_COMM_DATA_exchange(NRF_COMM_PROTOCOL_OUT_Buf, NRF_COMM_PROTOCOL_RX_Buf, bytes_to_receive);

		// Wait until data exchange complete
		xSemaphoreTake(nrfCommPeriphReadySemHandle, portMAX_DELAY);

		// Process received data
		if(NRF_COMM_PROTOCOL_IN_DATA_process() != 0) {
			// Do something if wrong data received
		}

		// Give semaphore for new transmit
		xSemaphoreGive(nrfCommPeriphReadySemHandle);

	}
}

void nrfWaitDataTxReady() {
	// Wait until data exchange complete
	xSemaphoreTake(nrfCommPeriphReadySemHandle, portMAX_DELAY);

	// Give semaphore for new transmit
	xSemaphoreGive(nrfCommPeriphReadySemHandle);

	xSemaphoreTake(nrfSendNotInProgressMutex, portMAX_DELAY);
	xSemaphoreGive(nrfSendNotInProgressMutex);
}

//-------------------------------------------------------------
NRF_COMM_Results_t NRF_COMM_PROTOCOL_IN_DATA_process(void)
{
	uint16_t header;
	uint16_t size;
	PN_COM_CMD_t cmd;
	NRF_COMM_CMD_EXEC_Results_t cmd_exec_res;
	uint8_t *payload;
	uint16_t crc16;


	header = *((uint16_t *)&NRF_COMM_PROTOCOL_RX_Buf[0]);
	size = *((uint16_t *)&NRF_COMM_PROTOCOL_RX_Buf[2]);

	if(header != PN_COMM_PROTOCOL_HEADER)
	{
		return NRF_COMM_FAILURE;
	}

	crc16 = *((uint16_t *)&NRF_COMM_PROTOCOL_RX_Buf[sizeof(header) + sizeof(size) + size - sizeof(crc16)]);

	if(crc16 != NRF_COMM_PROTOCOL_CRC16_calculate(NRF_COMM_PROTOCOL_RX_Buf, sizeof(header) + sizeof(size) + size - sizeof(crc16)))
	{
		return NRF_COMM_FAILURE;
	}

	cmd_exec_res = NRF_COMM_PROTOCOL_RX_Buf[5];

	if(cmd_exec_res == NRF_COMM_CMD_EXEC_FAILED)
		return NRF_COMM_CMD_FAILED;


	cmd = NRF_COMM_PROTOCOL_RX_Buf[4];

	switch(cmd)
	{
		case PN_NFC_READ_DATA:

			break;

		case PN_HEART_BEAT_STATUS:

			// Check status bits
			if((*(NRF_Status_t *)&NRF_COMM_PROTOCOL_RX_Buf[5]).card_write_status)
			{
				// Send Card Write command to retrieve data
				NRF_COMM_PROTOCOL_DATA_send(PN_WRITE_CARD, NULL, 0);
			}
			else
			if((*(NRF_Status_t *)&NRF_COMM_PROTOCOL_RX_Buf[5]).settings_status)
			{
				// Send Settings command to retrieve data
				NRF_COMM_PROTOCOL_DATA_send(PN_SETTINGS, NULL, 0);
			}
			else
			if((*(NRF_Status_t *)&NRF_COMM_PROTOCOL_RX_Buf[5]).ota_status)
			{
				// Stop SysTick
				SysTick->CTRL &= 0xFFFFFFFE;

				vTaskSuspendAll();

				// Send OTA Update command to retrieve data
//				NRF_COMM_PROTOCOL_DATA_send(PN_OTA_UPDATE, NULL, 0);
				OTA_start();
			}

			break;

		case PN_OTA_UPDATE:

			// Start FW update
			OTA_start();

			break;

		case PN_SETTINGS:

			break;

		case PN_WRITE_CARD:

			// Store data to be written
			PICC_DATA_TO_WRITE_set(&NRF_COMM_PROTOCOL_RX_Buf[5]);

			// Change reader activity
			DEVICE_MODE_set(NFC_READER_WRITE_MODE);

			break;

		default:

			break;
	}

	return NRF_COMM_SUCCESS;
}

//-------------------------------------------------------------
__TEXT(Flash2) uint16_t NRF_COMM_PROTOCOL_CRC16_calculate(uint8_t *pcBlock, uint16_t len)
{
	uint16_t crc = 0xFFFF;
	uint8_t i;

	while (len--)
	{
		crc ^= *pcBlock++ << 8;

		for (i = 0; i < 8; i++)
			crc = crc & 0x8000 ? (crc << 1) ^ 0x1021 : crc << 1;
	}

	return crc;
}

//-------------------------------------------------------------
void NRF_COMM_ERROR_handle(void)
{
//	NRF_COMM_PROTOCOL_DATA_receive(NRF_COMM_PROTOCOL_TX_Buf, NRF_COMM_PROTOCOL_RX_Buf, nrf_comm_protocol_tx_data_size);
}

//-------------------------------------------------------------
void NRF_COMM_RX_CMPLT_handle(void)
{
	xSemaphoreGiveFromISR(nrfReadySemHandle, pdFALSE);
}

//-------------------------------------------------------------
void NRF_COMM_TX_CMPLT_handle(void)
{
	xSemaphoreGiveFromISR(nrfCommPeriphReadySemHandle, pdFALSE);
}




