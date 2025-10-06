

#include <phApp_Init.h>

#include "SmartLock.h"
#include "nfc_comm.h"
#include "nrf_comm_protocol.h"

#include "pin_mux.h"
#include "clock_config.h"
#include "board.h"

#include "PN76_Eeprom.h"
#include "NdefEx.h"


void ANTENNA_POWER_config(void);


//-------------------------------------------------------------
int main (void)
{
	BOARD_InitBootPins();
	BOARD_InitBootClocks();
	BOARD_InitDebugConsole();

    APP_InitMbedCrypto();
	APP_DeInitMbedCrypto();

	ANTENNA_POWER_config();

	NRF_COMM_PROTOCOL_init();//

	NFC_COMM_init();

	phOsal_StartScheduler();

	while(1);

	DEBUG_PRINTF("RTOS Error : Scheduler exited. \n");

	return 0;
}



uint8_t pwr_mgm_regs[10];
uint32_t EEPROM_result1 = 0, EEPROM_result2 = 0;

//-------------------------------------------------------------
void ANTENNA_POWER_config(void)
{
#ifdef PN7642EV_C101

	uint8_t tmp;

    PN76_ReadEeprom(pwr_mgm_regs, 0, 10, E_PN76_EEPROM_SECURE_LIB_CONFIG);

    if(pwr_mgm_regs[0] != 0x21)
    {
    	tmp = 0x21;

    	EEPROM_result1 = PN76_WriteEeprom(&tmp, 0, 1, E_PN76_EEPROM_SECURE_LIB_CONFIG);
    }

    if(pwr_mgm_regs[7] != 0x25)
	{
    	tmp = 0x25;

    	EEPROM_result2 = PN76_WriteEeprom(&tmp, 0x0007, 1, E_PN76_EEPROM_SECURE_LIB_CONFIG);
	}

    PN76_ReadEeprom(pwr_mgm_regs, 0, 10, E_PN76_EEPROM_SECURE_LIB_CONFIG);
#endif // PN7642EV_C101
}
