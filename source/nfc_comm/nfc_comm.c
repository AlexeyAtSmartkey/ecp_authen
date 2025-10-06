/*----------------------------------------------------------------------------*/
/* Copyright 2021-2023 NXP                                                    */
/*                                                                            */
/* NXP Confidential. This software is owned or controlled by NXP and may only */
/* be used strictly in accordance with the applicable license terms.          */
/* By expressly accepting such terms or by downloading, installing,           */
/* activating and/or otherwise using the software, you are agreeing that you  */
/* have read, and that you agree to comply with and are bound by, such        */
/* license terms. If you do not agree to be bound by the applicable license   */
/* terms, then you may not retain, install, activate or otherwise use the     */
/* software.                                                                  */
/*----------------------------------------------------------------------------*/

/** \file
* Example Source for NfcrdlibEx2_ECP, that uses Discovery loop implementation to
* demonstrate Enhanced Contactless polling as per Specification v2.0.
* By default Discovery Loop will start polling as per Compatibility mode (similar to
* PN7150) using NFC Forum v1.0 Mode i.e. setting as per NFC Forum Activity Specification v1.0
* will be followed for Collision resolution and activation and both POLL and LISTEN (only
* for Universal device) modes of discovery loop will be enabled.
*
* Displays detected tag information(like UID, SAK, Product
* Type) and prints information when it gets activated as a target by an external Initiator/reader.
*
* By default "ENABLE_ECP_COMPATIBILITY_MODE" macro is enabled to start polling as per
* ECP specification v2.0 and NFC Forum Activity Specification v2.2 to start the polling
* sequence in-line with PN7150 behavior.
*
* NFC Forum Mode: Whenever multiple technologies are detected, example will select first
* detected technology to resolve. Example will activate device at index zero whenever multiple
* device is detected.
*
* For EMVCo profile, this example provide VAS polling in EMVCo polling loop.
*
* Please refer Readme.txt file for Hardware Pin Configuration, Software Configuration and steps to build and
* execute the project which is present in the same project directory.
*
* $Author$
* $Revision$ (v07.10.00)
* $Date$
*/

/**
* Reader Library Headers
*/
#include <nfc_comm.h>
#include <phApp_Init.h>

#define NXPBUILD__PHHAL_HW_PCD
#define NXPBUILD__PHHAL_HW_PN7642     // or whichever PN7xxx you’re targeting
#include <phhalHw.h>

#include "SmartLock.h"
#include "key_manager.h"
#include "picc_manager.h"
#include "apple_pass_manager.h"
#include "nrf_comm_protocol.h"
/* Local headers */
#include "phpalI14443p4_Sw.h"

#include "ApduEx.h"

/*******************************************************************************
**   Definitions
*******************************************************************************/
/* Enabled the required Transport Keys. */
#ifdef NXPBUILD__PH_KEYSTORE_PN76XX
	#ifdef NXPBUILD__PHHAL_HW_PN7640
		/* #define PN7640EV_C100 */
		/* #define PN7640EV_C101 */
		/* #define PN7640EV_C102 */
	#endif /* NXPBUILD__PHHAL_HW_PN7640 */

	#ifdef NXPBUILD__PHHAL_HW_PN7642
		/* #define PN7642EV_C100 */	#define PN7642EV_C100
		/* #define PN7642EV_C101 */
		/* #define PN7642EV_INT */
	#endif /* NXPBUILD__PHHAL_HW_PN7642 */
#endif /* NXPBUILD__PH_KEYSTORE_PN76XX */

phacDiscLoop_Sw_DataParams_t       * pDiscLoop;       /* Pointer to Discovery loop component data-parameter */

/* The below variables needs to be initialized according to example requirements by a customer during Listen mode operation */
uint8_t  sens_res[2]     = {0x04, 0x00};              /* ATQ bytes - needed for anti-collision */
uint8_t  nfc_id1[3]      = {0xA1, 0xA2, 0xA3};        /* user defined bytes of the UID (one is hardcoded) - needed for anti-collision */
uint8_t  sel_res         = 0x40;
uint8_t  nfc_id3         = 0xFA;                      /* NFC3 byte - required for anti-collision */
uint8_t  poll_res[18]    = {0x01, 0xFE, 0xB2, 0xB3, 0xB4, 0xB5,
                            0xB6, 0xB7, 0xC0, 0xC1, 0xC2, 0xC3,
                            0xC4, 0xC5, 0xC6, 0xC7, 0x23, 0x45 };

/* The below array shall define the Technology polling sequence used by Discovery Loop in NFC Forum Mode.
 * Array size should be equals to PHAC_DISCLOOP_PASS_POLL_MAX_TECHS_SUPPORTED.
 * Note: User need to use ph_NxpBuild_App.h file to disable any technology or shall use Discovery Loop
 * phacDiscLoop_SetConfig "PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG" to enable/disable polling technologies mentioned in the below array.
 * As this array is only used to determine the Polling sequence that shall be used by Discovery Loop.
 */
uint8_t baPasTechPollSeq[] = {
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_A,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_B,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_F212,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_F424,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_V,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_VAS,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_18000P3M3
};

/* The below array shall define the Technology polling sequence used by Discovery Loop in NFC Forum Mode as per
 * ECP Compatibility mode.
 * The below structure shall define the Technology polling sequence used by Discovery Loop in NFC Forum Mode.
 * Array size should be equals to PHAC_DISCLOOP_PASS_POLL_MAX_TECHS_SUPPORTED.
 * Note: User need to use ph_NxpBuild_App.h file to disable any technology or shall use Discovery Loop
 * phacDiscLoop_SetConfig "PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG" to enable/disable polling technologies mentioned in the below array.
 * As this array is only used to determine the Polling sequence that shall be used by Discovery Loop.
 */
uint8_t baPasTechPollSeq_Comp_Mode[] = {
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_VAS,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_A,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_B,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_F212,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_F424,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_V,
    (uint8_t)PHAC_DISCLOOP_TECH_TYPE_18000P3M3
};

#ifdef PHOSAL_FREERTOS_STATIC_MEM_ALLOCATION
uint32_t aECPTaskBuffer[ECP_DEMO_TASK_STACK];
#else /* PHOSAL_FREERTOS_STATIC_MEM_ALLOCATION */
#define aECPTaskBuffer    NULL
#endif /* PHOSAL_FREERTOS_STATIC_MEM_ALLOCATION */

#ifdef PH_OSAL_FREERTOS
const uint8_t bTaskName[configMAX_TASK_NAME_LEN] = {"ECP"};
#else
const uint8_t bTaskName[] = {"ECP"};
#endif /* PH_OSAL_FREERTOS */

/*******************************************************************************
**   Static Defines
*******************************************************************************/

/* This is used to save restore Poll Config.
 * If in case application has update/change PollCfg to resolve Tech
 * when Multiple Tech was detected in previous poll cycle
 */
static uint16_t bSavePollTechCfg;

static volatile uint8_t bInfLoop = 1U;

/* Enable ECP Compatibility mode with NFC Forum Activity v2.2 configuration.
 * Disabling this macro shall enable Polling as per ECP Specification v2.0
 * using NFC Forum Activity Specification v2.2. */
#define ENABLE_ECP_COMPATIBILITY_MODE

/* ECP VASUP-A Format 1 as per ECP v1.0 */
#define VASUP_A_FORMAT_VERSION_1  1U
/* ECP VASUP-A Format 2 as per ECP v2.0 */
#define VASUP_A_FORMAT_VERSION_2  2U

/* Configure the ECP VASUP-A command format version (either 1 or 2). */
#define VASUP_A_FORMAT_SELECTION  VASUP_A_FORMAT_VERSION_2

/* VAS Command used in Polling sequence. */
#if VASUP_A_FORMAT_SELECTION == VASUP_A_FORMAT_VERSION_1
static uint8_t  aVASCmd[3]  = {0xC3, 0x00, 0x00};
#else
//static uint8_t  aVASCmd[18] = {0xCF, 0x05, 0x01, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
// static uint8_t  aVASCmd[6] = {0xC3, 0x02, 0x00, 0x03, 0xFF, 0xFF};
static uint8_t  aVASCmd[] = {0xC3, 0x02, 0x02, 0x02, 0x4D, 0x22};
//static uint8_t  aVASCmd[11] = {0xC8, 0x02, 0x00, 0x03, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00};
#endif

/* By default Discovery Loop shall be configured in NFC Forum Mode.
 * To enable EMVCO profile, assign EX2_DISCLOOP_PROFILE macro with 'PHAC_DISCLOOP_PROFILE_EMVCO'.
*/
#define EX2_DISCLOOP_PROFILE    PHAC_DISCLOOP_PROFILE_NFC    /* PHAC_DISCLOOP_PROFILE_NFC - NFC Profile and PHAC_DISCLOOP_PROFILE_EMVCO - EMVCo Profile */


phalMfdfEVx_Sw_DataParams_t    *palMfdfEVx;
phpalI14443p3a_Sw_DataParams_t *ppalI14443p3a;
phpalI14443p4_Sw_DataParams_t  *ppalI14443p4;


/*******************************************************************************
**   Prototypes
*******************************************************************************/

void ECP_Demo(void  *pDataParams);
static uint16_t ProcessDiscLoopStatus(uint16_t wEntryPoint, phStatus_t DiscLoopStatus);
static phStatus_t LoadProfile(phacDiscLoop_Profile_t bProfile);

// Array which are used for AuthenticateEV2 routine (actually reserved for new possible functionality of NXP PICCs)
uint8_t PCDcap2[]   = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
uint8_t PCDcap2In[] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
uint8_t PDcap2In[]  = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

/*******************************************************************************
**   Code
*******************************************************************************/
phStatus_t NFC_COMM_init (void) {
    phStatus_t          status = PH_ERR_INTERNAL_ERROR;
    phNfcLib_Status_t   dwStatus;
#ifdef PH_PLATFORM_HAS_ICFRONTEND
        phNfcLib_AppContext_t AppContext = {0};
#endif /* PH_PLATFORM_HAS_ICFRONTEND */

#ifndef PH_OSAL_NULLOS
    phOsal_ThreadObj_t  Ex2_ECP;
#endif /* PH_OSAL_NULLOS */

	/* Perform OSAL Initialization. */
	(void)phOsal_Init();
	DEBUG_PRINTF("\n Enhanced Contactless Polling(ECP) Example: \n");

#ifdef PH_PLATFORM_HAS_ICFRONTEND
	status = phbalReg_Init(&sBalParams, sizeof(phbalReg_Type_t));
	CHECK_STATUS(status);

	AppContext.pBalDataparams = &sBalParams;
	dwStatus = phNfcLib_SetContext(&AppContext);
	CHECK_NFCLIB_STATUS(dwStatus);
#endif

	/* Initialize library */
	dwStatus   = phNfcLib_Init();
	CHECK_NFCLIB_STATUS(dwStatus);
	if(dwStatus != PH_NFCLIB_STATUS_SUCCESS) return status;

	/* Set the generic pointer */
	pHal       = phNfcLib_GetDataParams(PH_COMP_HAL);
	pDiscLoop  = phNfcLib_GetDataParams(PH_COMP_AC_DISCLOOP);
	status     = KEY_MANAGER_init();
	CHECK_STATUS(status);

	palMfdfEVx = (phalMfdfEVx_Sw_DataParams_t *)phNfcLib_GetDataParams(PH_COMP_AL_MFDFEVX);

	/* Initialize other components that are not initialized by NFCLIB and configure Discovery Loop. */
	status     = phApp_Comp_Init(pDiscLoop);
	CHECK_STATUS(status);
	if(status != PH_ERR_SUCCESS) return status;

	/* Perform Platform Init */
	status     = phApp_Configure_IRQ();
	CHECK_STATUS(status);
	if(status != PH_ERR_SUCCESS) return status;

    /* Initialize the Discovery Loop component */
#ifndef PH_OSAL_NULLOS
	Ex2_ECP.pTaskName      = (uint8_t *)bTaskName;
	Ex2_ECP.pStackBuffer   = aECPTaskBuffer;
	Ex2_ECP.priority       = ECP_DEMO_TASK_PRIO;
	Ex2_ECP.stackSizeInNum = ECP_DEMO_TASK_STACK;
	phOsal_ThreadCreate(&Ex2_ECP.ThreadHandle, &Ex2_ECP, &ECP_Demo, pDiscLoop);
#else
        (void)ECP_Demo(pDiscLoop);
#endif

    return status;
}

/**
* This function shall perform ECP Polling and shall detect and reports the NFC technology type detected.
*
* \param   pDataParams  The discovery loop data parameters
* \note                 This function will never return
*/
void ECP_Demo(void  *pDataParams)
{
    phStatus_t    status, statustmp;
    uint16_t      wEntryPoint;

    /* This call shall allocate secure context before calling any secure function,
     * when FreeRtos trust zone is enabled.
     * */
    phOsal_ThreadSecureStack( 1280 );	// Increased for Google Wallet

    /* Load selected profile for Discovery loop. */
    LoadProfile((phacDiscLoop_Profile_t)EX2_DISCLOOP_PROFILE);

#ifdef NXPBUILD__PHHAL_HW_TARGET
    /* Initialize the setting for Listen Mode */
    status = phApp_HALConfigAutoColl();
    CHECK_STATUS(status);
#endif /* NXPBUILD__PHHAL_HW_TARGET */

    /* Save the Poll Configuration */
    status = phacDiscLoop_GetConfig(pDataParams, PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG, &bSavePollTechCfg);
    CHECK_STATUS(status);

    /* Start in poll mode */
    wEntryPoint = PHAC_DISCLOOP_ENTRY_POINT_POLL;

    APP_InitMbedCrypto();
    APP_DeInitMbedCrypto();

    while(1)
    {
        /* Switch off RF field */
        statustmp = phhalHw_FieldOff(pHal);
        CHECK_STATUS(statustmp);

        /* Wait for field-off time-out */
        statustmp = phhalHw_Wait(pHal, PHHAL_HW_TIME_MICROSECONDS, 5100);
        CHECK_STATUS(statustmp);

        /* Before polling set Discovery Poll State to Detection, as later in the code it can be changed to e.g. PHAC_DISCLOOP_POLL_STATE_REMOVAL*/
        statustmp   = phacDiscLoop_SetConfig(pDataParams, PHAC_DISCLOOP_CONFIG_NEXT_POLL_STATE, PHAC_DISCLOOP_POLL_STATE_DETECTION);
        CHECK_STATUS(statustmp);

        if (((phacDiscLoop_Profile_t)EX2_DISCLOOP_PROFILE == PHAC_DISCLOOP_PROFILE_EMVCO) &&
                (wEntryPoint == PHAC_DISCLOOP_ENTRY_POINT_LISTEN)) {
            /* Note: Skip Listen Mode in EMVCo profile */
            /* Start in poll mode only. */
            wEntryPoint = PHAC_DISCLOOP_ENTRY_POINT_POLL;
        }

        /* Start discovery loop operation. */
        status      = phacDiscLoop_Run(pDataParams, wEntryPoint);
        wEntryPoint = ProcessDiscLoopStatus(wEntryPoint, status);

        /* Restore Poll Configuration */
        statustmp   = phacDiscLoop_SetConfig(pDataParams, PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG, bSavePollTechCfg);
        CHECK_STATUS(statustmp);
    }
}

phStatus_t ProcessGoogleWallet(phacDiscLoop_Sw_DataParams_t *pDiscLoop)
{
    phStatus_t status;
    SmartTapSessionData *g_smartTapData = GetSessionSmartTapData();
    uint8_t   *pRxBuffer;
    uint16_t   wRxBufferLen;

	// Step 1: Select PPSE
    status = SelectSmartTapOse(pDiscLoop);
    CHECK_STATUS_AND_RETURN(status, PH_ERR_MASK, "Select Smart Tap failed. Status: 0x%X\n")

	// Step 2: Select Smart Tap Application - Optional step (could be skipped)
    if (!g_smartTapData->skip_second_select) {
    	for (int retry = 3; retry > 0; retry--) {
    		status = SelectSmartTap(pDiscLoop);
    		if (status != PH_ERR_USE_CONDITION) {
    			CHECK_STATUS_AND_RETURN(status, PH_ERR_MASK, "Failed to select Smart Tap application. Status: 0x%04X\n")
    			break;
    		}
    	}
    }

	InitSmartTapSession(g_smartTapData, 4);
    // Step 3: Negotiate Secure Sessions
	// uint8_t retry = 3;
	for (int retry = 3; retry > 0; retry--) {
		status = NegotiateSmartTapSecureSession(pDiscLoop);
		if (status != PH_ERR_USE_CONDITION) {
			CHECK_STATUS_AND_RETURN(status, PH_ERR_MASK, "Secure session negotiation failed. Status: 0x%X\n")
			break;
		}
		g_smartTapData->sequence_number++;
	}

    // Step 4: Get data
	for (int retry = 3; retry > 0; retry--) {
		status = GetSmartTapData(pDiscLoop, &pRxBuffer, &wRxBufferLen);
		if (status == PH_ERR_PARAMETER_OVERFLOW) return PH_ERR_PARAMETER_OVERFLOW;
		if (status != PH_ERR_USE_CONDITION) {
			CHECK_STATUS_AND_RETURN(status, PH_ERR_MASK, "Getting data failed. Status: 0x%X\n")
	        bool addData = false;
			while (pRxBuffer[wRxBufferLen-2] == 0x91 && pRxBuffer[wRxBufferLen-1] == 0x00) {
				addData = true;
				status = GetSmartTapAddData(pDiscLoop, &pRxBuffer, &wRxBufferLen);
				if (status != PH_ERR_USE_CONDITION) {
					CHECK_STATUS_AND_RETURN(status, PH_ERR_MASK, "Getting addition data failed. Status: 0x%X\n")
					if (pRxBuffer[wRxBufferLen-2] != 0x91 || pRxBuffer[wRxBufferLen-1] != 0x00) {
						return PH_ERR_USE_CONDITION;                        // Now we do not handle large amount of data - only for tests
					}
				}
			}
			if (!addData) break;
		}
	}

	phStatus_t wStatus = phpalI14443p4_Sw_Deselect(pDiscLoop->pPal14443p4DataParams);

    const size_t wDataChunkLen = 30;                                        //PROTOCOL_MSG_LENGTH_MAX - 7;
    NRF_COMM_PROTOCOL_DATA_send(
    		PN_GW_READ_DATA_CHUNK,
			g_smartTapData->terminal_private_key,
			sizeof(g_smartTapData->terminal_private_key)
			);
    NRF_COMM_PROTOCOL_DATA_send(
    		PN_GW_READ_DATA_CHUNK,
			g_smartTapData->mobile_compressed_public_key,
			sizeof(g_smartTapData->mobile_compressed_public_key)
			);
    size_t wDataChunkRest =  SIGNED_SESSION_DATA_LEN % wDataChunkLen;
    size_t chunks = (SIGNED_SESSION_DATA_LEN / wDataChunkLen);
    for (int chunk = 0; chunk < chunks; chunk++) {
        NRF_COMM_PROTOCOL_DATA_send(
        		PN_GW_READ_DATA_CHUNK,
    			g_smartTapData->terminal_nonce + (chunk * wDataChunkLen),
				wDataChunkLen
    			);
    }
    NRF_COMM_PROTOCOL_DATA_send(
    		PN_GW_READ_DATA_CHUNK,
			g_smartTapData->terminal_nonce + (chunks * wDataChunkLen),
			wDataChunkRest
			);
    wDataChunkRest =  (g_smartTapData->der_signature_len + 1) % wDataChunkLen;
    chunks = ((g_smartTapData->der_signature_len + 1) / wDataChunkLen);
    uint8_t *signature = (uint8_t*)&(g_smartTapData->der_signature_len);
    for (int chunk = 0; chunk < chunks; chunk++) {
        NRF_COMM_PROTOCOL_DATA_send(
        		PN_GW_READ_DATA_CHUNK,
				signature + (chunk * wDataChunkLen),
				wDataChunkLen
    			);
    }
    NRF_COMM_PROTOCOL_DATA_send(
    		PN_GW_READ_DATA_CHUNK,
			signature + (chunks * wDataChunkLen),
			wDataChunkRest
			);
    wDataChunkRest =  wRxBufferLen % wDataChunkLen;
    chunks = (wRxBufferLen / wDataChunkLen);
    for (int chunk = 0; chunk < chunks; chunk++) {
    	NRF_COMM_PROTOCOL_DATA_send(PN_GW_READ_DATA_CHUNK, pRxBuffer + (chunk * wDataChunkLen), wDataChunkLen);
    }
    NRF_COMM_PROTOCOL_DATA_send(PN_GW_READ_DATA_END, pRxBuffer + (chunks * wDataChunkLen), wDataChunkRest);

	status = phhalHw_FieldOn(pHal);

	return PH_ERR_SUCCESS;  // Return success status
}

uint16_t has_to_be_removed = 0;
static uint16_t ProcessDiscLoopStatus(uint16_t wEntryPoint, phStatus_t DiscLoopStatus)
{
    phStatus_t    status;
    uint16_t      wTechDetected = 0;
    uint16_t      wNumberOfTags = 0;
    uint16_t      wValue;
    uint8_t       bIndex;
    uint16_t      wReturnEntryPoint;
    uint8_t       bCardRemovedCntr = 0;

    /* Process Discovery Loop status based on Entry Mode. */
    if(wEntryPoint == PHAC_DISCLOOP_ENTRY_POINT_POLL) {
        /* Multiple Technology is detected in Technology detection phase of Discovery Loop. */
        if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_MULTI_TECH_DETECTED) {
            DEBUG_PRINTF (" \n Multiple technology detected: \n");
            status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_TECH_DETECTED, &wTechDetected);
            CHECK_STATUS(status);

            if(PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, PHAC_DISCLOOP_POS_BIT_MASK_A)) {
                DEBUG_PRINTF (" \tType A detected... \n");
            }
            if(PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, PHAC_DISCLOOP_POS_BIT_MASK_B)) {
                DEBUG_PRINTF (" \tType B detected... \n");
            }
            if(PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, PHAC_DISCLOOP_POS_BIT_MASK_VAS)) {
                DEBUG_PRINTF (" \tType VAS detected... \n");
            }
            if(PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, PHAC_DISCLOOP_POS_BIT_MASK_F212)) {
                DEBUG_PRINTF (" \tType F detected with baud rate 212... \n");
            }
            if(PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, PHAC_DISCLOOP_POS_BIT_MASK_F424)) {
                DEBUG_PRINTF (" \tType F detected with baud rate 424... \n");
            }
            if(PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, PHAC_DISCLOOP_POS_BIT_MASK_V)) {
                DEBUG_PRINTF(" \tType V / ISO 15693 / T5T detected... \n");
            }

            /* Select 1st Detected Technology to Resolve */
            // for(bIndex = 0; bIndex < PHAC_DISCLOOP_PASS_POLL_MAX_TECHS_SUPPORTED; bIndex++) {
            // for(bIndex = 0; bIndex < sizeof(baPasTechPollSeq_Comp_Mode)/sizeof(*baPasTechPollSeq_Comp_Mode); bIndex++) {
            //     uint8_t  techBit = (1 << (baPasTechPollSeq_Comp_Mode[bIndex] - 1));
            //     // if(PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, (1 << bIndex))) {
            //     uint16_t mask = baPasTechPollSeq_Comp_Mode[bIndex];
            //     if ((baPasTechPollSeq_Comp_Mode[bIndex] != 0) && PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, mask)) {
            //         uint16_t wSelectedTech = (1 << (baPasTechPollSeq_Comp_Mode[bIndex] - 1));
            //         /* Configure for one of the detected technology */
            //         // status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG, (1 << bIndex));
            //         status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG, wSelectedTech);
            //         CHECK_STATUS(status);
            //         DEBUG_PRINTF (" \tResolving ");
            //         phApp_PrintTech(wSelectedTech);
            //         DEBUG_PRINTF ("... \n");
            //         break;
            //     }
            // }
            static const uint16_t techMaskSeq[] = {
                PHAC_DISCLOOP_POS_BIT_MASK_A,
                PHAC_DISCLOOP_POS_BIT_MASK_B,
                PHAC_DISCLOOP_POS_BIT_MASK_F212,
                PHAC_DISCLOOP_POS_BIT_MASK_F424,
                PHAC_DISCLOOP_POS_BIT_MASK_V,
                PHAC_DISCLOOP_POS_BIT_MASK_18000P3M3,
                PHAC_DISCLOOP_POS_BIT_MASK_VAS
            };

            for (size_t i = 0; i < sizeof(techMaskSeq)/sizeof(*techMaskSeq); i++) {
                uint16_t mask = techMaskSeq[i];
                if (PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, mask)) {
                    /* only poll this tech next */
                    PH_CHECK_SUCCESS_FCT(status,
                    phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG, mask));
                    DEBUG_PRINTF("  Resolving "); phApp_PrintTech(mask); DEBUG_PRINTF("...\n");

                    /* move straight to collision‐resolution state */
                    PH_CHECK_SUCCESS_FCT(status,
                        phacDiscLoop_SetConfig(
                        pDiscLoop,
                        PHAC_DISCLOOP_CONFIG_NEXT_POLL_STATE,
                        PHAC_DISCLOOP_POLL_STATE_COLLISION_RESOLUTION)
                    );

                    /* restart the loop so it only does VAS now */
                    DiscLoopStatus = phacDiscLoop_Run(pDiscLoop, wEntryPoint);
                    break;
                }
            }


            /* Print the technology resolved */
            // phApp_PrintTech((1 << bIndex));

            /* Set Discovery Poll State to collision resolution */
            status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_NEXT_POLL_STATE, PHAC_DISCLOOP_POLL_STATE_COLLISION_RESOLUTION);
            CHECK_STATUS(status);

            /* Restart discovery loop in poll mode from collision resolution phase */
            DiscLoopStatus = phacDiscLoop_Run(pDiscLoop, wEntryPoint);
        }

        /* Multiple Cards/Peers are detected in Technology detection phase of Discovery Loop. */
        if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_MULTI_DEVICES_RESOLVED)
        {
            /* Get Detected Technology Type */
            status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_TECH_DETECTED, &wTechDetected);
            CHECK_STATUS(status);

            /* Get number of tags detected */
            status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_NR_TAGS_FOUND, &wNumberOfTags);
            CHECK_STATUS(status);

            DEBUG_PRINTF (" \n Multiple cards resolved: %d cards \n",wNumberOfTags);
            phApp_PrintTagInfo(pDiscLoop, wNumberOfTags, wTechDetected);

            if(wNumberOfTags > 1)
            {
                /* Get 1st Detected Technology and Activate device at index 0 */
                for(bIndex = 0; bIndex < PHAC_DISCLOOP_PASS_POLL_MAX_TECHS_SUPPORTED; bIndex++)
                {
                    if(PHAC_DISCLOOP_CHECK_ANDMASK(wTechDetected, (1 << bIndex)))
                    {
                        DEBUG_PRINTF("\t Activating one card...\n");
                        status = phacDiscLoop_ActivateCard(pDiscLoop, bIndex, 0);
                        break;
                    }
                }

                if(((status & PH_ERR_MASK) == PHAC_DISCLOOP_DEVICE_ACTIVATED) ||
                        ((status & PH_ERR_MASK) == PHAC_DISCLOOP_PASSIVE_TARGET_ACTIVATED) ||
                        ((status & PH_ERR_MASK) == PHAC_DISCLOOP_MERGED_SEL_RES_FOUND)) {
                    /* Get Detected Technology Type */
                    status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_TECH_DETECTED, &wTechDetected);
                    CHECK_STATUS(status);

                    phApp_PrintTagInfo(pDiscLoop, 0x01, wTechDetected);
                } else {
                    PRINT_INFO("\t\tCard activation failed...\n");
                }
            }
            /* Switch to LISTEN mode after POLL mode */
        }
        /* No Technology is detected in Technology Detection phase of Discovery Loop. */
        else if (((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_NO_TECH_DETECTED) ||
                ((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_NO_DEVICE_RESOLVED)) {
            /* Switch to LISTEN mode after POLL mode */
        } else if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_EXTERNAL_RFON) {
            /*
             * If external RF is detected during POLL, return back so that the application
             * can restart the loop in LISTEN mode
             */
        } else if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_MERGED_SEL_RES_FOUND) {
            DEBUG_PRINTF (" \n Device having T4T and NFC-DEP support detected... \n");
            /* Get Detected Technology Type */
            status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_TECH_DETECTED, &wTechDetected);
            CHECK_STATUS(status);
            phApp_PrintTagInfo(pDiscLoop, 1, wTechDetected);
        } else if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_DEVICE_ACTIVATED) {
//            DEBUG_PRINTF (" \n Card detected and activated successfully... \n");
            status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_NR_TAGS_FOUND, &wNumberOfTags);
            CHECK_STATUS(status);
            /* Get Detected Technology Type */
            status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_TECH_DETECTED, &wTechDetected);
            CHECK_STATUS(status);

            if (has_to_be_removed == 0) {
				status = APPLE_PASS_read(palMfdfEVx, pDiscLoop);

	            if(status != 0) {
					if (APP_InitMbedCrypto() == PN76_STATUS_SUCCESS) {
						status = ProcessGoogleWallet(pDiscLoop);
					} else {
						DEBUG_PRINTF("Crypto initialization failure\n");
						status = -1;
					}
					APP_DeInitMbedCrypto();
					if(status != 0) {
						status = PICC_DATA_read(palMfdfEVx);
					}
	            }
            }
			has_to_be_removed = 5;

            (void)phpalI14443p4_ResetProtocol(ppalI14443p4);

        }
        else if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_ACTIVE_TARGET_ACTIVATED)
        {
            DEBUG_PRINTF (" \n Active target detected... \n");
        }
        else if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_PASSIVE_TARGET_ACTIVATED)
        {
            DEBUG_PRINTF (" \n Passive target detected... \n");

            /* Get Detected Technology Type */
            status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_TECH_DETECTED, &wTechDetected);
            CHECK_STATUS(status);

            phApp_PrintTagInfo(pDiscLoop, 1, wTechDetected);
        }
        else
        {
            if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_FAILURE)
            {
                status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_ADDITIONAL_INFO, &wValue);
                CHECK_STATUS(status);
                DEBUG_ERROR_PRINT(PrintErrorInfo(wValue));
            }
            else
            {
                DEBUG_ERROR_PRINT(PrintErrorInfo(status));
            }
        }

        /* Switch to LISTEN mode after POLL mode.
           Update the Entry point to LISTEN mode. */
        wReturnEntryPoint = PHAC_DISCLOOP_ENTRY_POINT_LISTEN;
    }
    else
    {
        if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_EXTERNAL_RFOFF)
        {
            /*
             * Enters here if in the target/card mode and external RF is not available
             * Wait for LISTEN timeout till an external RF is detected.
             * Application may choose to go into standby at this point.
             */
            status = phhalHw_EventConsume(pHal);
            CHECK_STATUS(status);

            status = phhalHw_SetConfig(pHal, PHHAL_HW_CONFIG_RFON_INTERRUPT, PH_ON);
            CHECK_STATUS(status);

            status = phhalHw_EventWait(pHal, LISTEN_PHASE_TIME_MS);
            if((status & PH_ERR_MASK) == PH_ERR_IO_TIMEOUT)
            {
                wReturnEntryPoint = PHAC_DISCLOOP_ENTRY_POINT_POLL;
            }
            else
            {
                wReturnEntryPoint = PHAC_DISCLOOP_ENTRY_POINT_LISTEN;
            }
        }
        else
        {
            if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_ACTIVATED_BY_PEER)
            {
                DEBUG_PRINTF (" \n Device activated in listen mode... \n");
            }
            else if ((DiscLoopStatus & PH_ERR_MASK) == PH_ERR_INVALID_PARAMETER)
            {
                /* In case of Front end used is RC663, then listen mode is not supported.
                 * Switch from listen mode to poll mode. */
            }
            else
            {
                if((DiscLoopStatus & PH_ERR_MASK) == PHAC_DISCLOOP_FAILURE)
                {
                    status = phacDiscLoop_GetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_ADDITIONAL_INFO, &wValue);
                    CHECK_STATUS(status);
                    DEBUG_ERROR_PRINT(PrintErrorInfo(wValue));
                }
                else
                {
                    DEBUG_ERROR_PRINT(PrintErrorInfo(status));
                }
            }

            /* On successful activated by Peer, try to switch to Poll mode for demonstrating ECP Poll mode. */
            if (has_to_be_removed > 0) {
            	has_to_be_removed--;
            }
            wReturnEntryPoint = PHAC_DISCLOOP_ENTRY_POINT_POLL;
        }
    }
    return wReturnEntryPoint;
}

/**
* This function will load/configure Discovery loop with default values based on interested profile
 * Application can read these values from EEPROM area and load/configure Discovery loop via SetConfig
* \param   bProfile      Reader Library Profile
* \note    Values used below are default and is for demonstration purpose.
*/
static phStatus_t LoadProfile(phacDiscLoop_Profile_t bProfile) {
    phStatus_t status = PH_ERR_SUCCESS;
    uint16_t   wPasPollConfig = 0;
    uint16_t   wActPollConfig = 0;  /* Disable the Active Mode Poll configuration. */
    uint16_t   wPasLisConfig = 0;
    uint16_t   wActLisConfig = 0;   /* Disable the Active Mode Listen configuration. */

    #ifdef NXPBUILD__PHAC_DISCLOOP_TYPEA_TAGS
    wPasPollConfig |= PHAC_DISCLOOP_POS_BIT_MASK_A;
    #endif
    #ifdef NXPBUILD__PHAC_DISCLOOP_TYPEB_TAGS
    wPasPollConfig |= PHAC_DISCLOOP_POS_BIT_MASK_B;
    #endif
    wPasPollConfig |= PHAC_DISCLOOP_POS_BIT_MASK_VAS;

    /* Set Active poll bitmap config. */
    status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_ACT_POLL_TECH_CFG, wActPollConfig);
    CHECK_STATUS(status);

    /* Set Active listen bitmap config. */
    status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_ACT_LIS_TECH_CFG, wActLisConfig);
    CHECK_STATUS(status);

    /* Configure the VAS Command bytes that need to be sent as per ECP Spec. */
    pDiscLoop->sVASTargetInfo.pCmdBytes = aVASCmd;
    pDiscLoop->sVASTargetInfo.bLenCmdBytes = sizeof(aVASCmd);

    /* Configure the VAS Format selection bytes that need to be sent as per ECP Spec. */
    status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_VASUP_A_FORAMT_BYTE, VASUP_A_FORMAT_SELECTION);
    CHECK_STATUS(status);

    /* Based on Discovery Loop Profile, configuration shall be performed. */
    if(bProfile == PHAC_DISCLOOP_PROFILE_NFC) {
        #ifdef NXPBUILD__PHAC_DISCLOOP_TYPEF_TAGS
        wPasPollConfig |= (PHAC_DISCLOOP_POS_BIT_MASK_F212 | PHAC_DISCLOOP_POS_BIT_MASK_F424);
        #endif

        #ifdef NXPBUILD__PHAC_DISCLOOP_TYPEV_TAGS
        wPasPollConfig |= PHAC_DISCLOOP_POS_BIT_MASK_V;
        #endif

        #ifdef NXPBUILD__PHPAL_I18000P3M3_SW
        wPasPollConfig |= PHAC_DISCLOOP_POS_BIT_MASK_18000P3M3;
        #endif

        #ifdef NXPBUILD__PHAC_DISCLOOP_TYPEA_TARGET_PASSIVE
        wPasLisConfig |= PHAC_DISCLOOP_POS_BIT_MASK_A;
        #endif
        #ifdef NXPBUILD__PHAC_DISCLOOP_TYPEF212_TARGET_PASSIVE
        wPasLisConfig |= PHAC_DISCLOOP_POS_BIT_MASK_F212;
        #endif
        #ifdef NXPBUILD__PHAC_DISCLOOP_TYPEF424_TARGET_PASSIVE
        wPasLisConfig |= PHAC_DISCLOOP_POS_BIT_MASK_F424;
        #endif

        /* Enable the Bailout bitmap configuration for Type A, B and F technology. */
        // status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_BAIL_OUT, (PHAC_DISCLOOP_POS_BIT_MASK_A | PHAC_DISCLOOP_POS_BIT_MASK_B |
        status = phacDiscLoop_SetConfig(
            pDiscLoop, 
            PHAC_DISCLOOP_CONFIG_BAIL_OUT, 
            (
                // PHAC_DISCLOOP_POS_BIT_MASK_VAS  |
                PHAC_DISCLOOP_POS_BIT_MASK_A    | 
                PHAC_DISCLOOP_POS_BIT_MASK_B    |
                PHAC_DISCLOOP_POS_BIT_MASK_F212 | 
                PHAC_DISCLOOP_POS_BIT_MASK_F424
            )
        );
        CHECK_STATUS(status);
        
        /* Set Passive poll bitmap config. */
        status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG, wPasPollConfig);
        CHECK_STATUS(status);

        /* Set Passive listen bitmap config. */
        status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_PAS_LIS_TECH_CFG, wPasLisConfig);
        CHECK_STATUS(status);

        #ifdef ENABLE_ECP_COMPATIBILITY_MODE
        /* Configure the Polling sequence as per Compatibility mode (similar to PN7150) */
        status = phacDiscLoop_CfgPollSeq(pDiscLoop, baPasTechPollSeq_Comp_Mode);
        CHECK_STATUS(status);
        #else /* ENABLE_ECP_COMPATIBILITY_MODE */
        /* Configure the Polling sequence as per NFC Forum Activity 2.2 and ECP Specification v2.0. */
        status = phacDiscLoop_CfgPollSeq(pDiscLoop, baPasTechPollSeq);
        CHECK_STATUS(status);
        #endif /* ENABLE_ECP_COMPATIBILITY_MODE */

        /* Set Discovery loop Operation mode */
        status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_OPE_MODE, RD_LIB_MODE_NFC);
        CHECK_STATUS(status);
    } else if(bProfile == PHAC_DISCLOOP_PROFILE_EMVCO) {
        /* passive Poll bitmap config. */
        status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_PAS_POLL_TECH_CFG, wPasPollConfig);
        CHECK_STATUS(status);

        /* Passive Listen bitmap config. */
        status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_PAS_LIS_TECH_CFG, wPasLisConfig);
        CHECK_STATUS(status);

        /* Configure Guard Time for VAS TypeA technology Polling */
        status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_GTVAS_VALUE_US, PH_NXPNFCRDLIB_CONFIG_TYPEA_GT);
        CHECK_STATUS(status);

        /* Configure reader library mode */
        status = phacDiscLoop_SetConfig(pDiscLoop, PHAC_DISCLOOP_CONFIG_OPE_MODE, RD_LIB_MODE_EMVCO);
        CHECK_STATUS(status);
    } else {
        /* Do Nothing */
    }
    return status;
}



