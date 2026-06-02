/*
 * main.c
 *
 * Test program for MCP2515 CAN Driver
 */

#include <stm32f4xx.h>
#include "can_driver.h"
#include "mcp2515.h" // Added for MCP2515_GetRxStatus and MCP2515_ReadRegister
#include "delay.h"

int main(void)
{
    CAN_Message_t txMessage;
    CAN_Message_t rxMessage;
    bool initResult;

    /* DEBUG: Add these variables to inspect in debugger */
    uint8_t debugRxStatus = 0; // Set breakpoint and check this
    uint8_t debugCANINTF = 0;  // Check interrupt flags
    bool txResult = false;     // Check if transmit succeeds

    /* Initialize CAN at 500 kbps */
    initResult = CAN_Init(500);

    if (!initResult)
    {
        /* Initialization failed - error loop */
        while (1)
        {
            delay(100);
        }
    }

    /* Main loop */
    while (1)
    {
        /* DEBUG: Read status registers (set breakpoint here) */
        debugRxStatus = MCP2515_GetRxStatus();
        debugCANINTF = MCP2515_ReadRegister(MCP2515_CANINTF);

        /* Check for received messages */
        if (CAN_Receive(&rxMessage))
        {
            /* Echo back the received message with data0 incremented */
            txMessage.frame.idType = rxMessage.frame.idType;
            txMessage.frame.id = rxMessage.frame.id;
            txMessage.frame.dlc = rxMessage.frame.dlc;
            txMessage.frame.data0 = rxMessage.frame.data0 + 1;
            txMessage.frame.data1 = rxMessage.frame.data1;
            txMessage.frame.data2 = rxMessage.frame.data2;
            txMessage.frame.data3 = rxMessage.frame.data3;
            txMessage.frame.data4 = rxMessage.frame.data4;
            txMessage.frame.data5 = rxMessage.frame.data5;
            txMessage.frame.data6 = rxMessage.frame.data6;
            txMessage.frame.data7 = rxMessage.frame.data7;

            CAN_Transmit(&txMessage);
        }

        /* Send periodic test message every 1 second */
        txMessage.frame.idType = CAN_MSG_STD_ID;
        txMessage.frame.id = 0x0A;
        txMessage.frame.dlc = 8;
        txMessage.frame.data0 = 0;
        txMessage.frame.data1 = 1;
        txMessage.frame.data2 = 2;
        txMessage.frame.data3 = 3;
        txMessage.frame.data4 = 4;
        txMessage.frame.data5 = 5;
        txMessage.frame.data6 = 6;
        txMessage.frame.data7 = 7;

        txResult = CAN_Transmit(&txMessage); // DEBUG: Check if this returns true

        delay(1000);
    }
}
