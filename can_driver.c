/*
 * can_driver.c
 *
 * High-Level CAN Driver Implementation
 * Bare metal implementation for STM32F4xx with MCP2515
 */

#include "can_driver.h"
#include "mcp2515.h"
#include "spi.h"
#include "delay.h"

/* ========== Private Helper Functions ========== */

/*
 * @brief  Convert CAN ID to MCP2515 register format
 * @param  id: CAN identifier (11-bit or 29-bit)
 * @param  idType: Message type (CAN_MSG_STD_ID or CAN_MSG_EXT_ID)
 * @param  idRegs: Pointer to 4-byte array for SIDH, SIDL, EID8, EID0
 * @retval None
 */
static void CAN_ConvertIdToRegs(uint32_t id, uint8_t idType, uint8_t *idRegs)
{
    if (idType == CAN_MSG_EXT_ID)
    {
        /* Extended ID (29-bit): Split into SIDH, SIDL, EID8, EID0 */
        idRegs[3] = (uint8_t)(id & 0xFF); // EID0 [7:0]
        id >>= 8;
        idRegs[2] = (uint8_t)(id & 0xFF); // EID8 [15:8]
        id >>= 8;

        uint8_t sidl = (uint8_t)(id & 0x03); // EID [17:16]
        id <<= 3;                            // Shift for alignment
        sidl |= (uint8_t)(id & 0xE0);        // SID [2:0] in bits [7:5]
        sidl |= 0x08;                        // Set EXIDE bit
        idRegs[1] = sidl & 0xEB;             // SIDL (mask reserved bits)

        id >>= 8;
        idRegs[0] = (uint8_t)(id & 0xFF); // SIDH [10:3]
    }
    else
    {
        /* Standard ID (11-bit): Only use SIDH and SIDL */
        idRegs[2] = 0x00; // EID8 = 0
        idRegs[3] = 0x00; // EID0 = 0

        id <<= 5;
        idRegs[1] = (uint8_t)(id & 0xFF); // SIDL [7:5]
        id >>= 8;
        idRegs[0] = (uint8_t)(id & 0xFF); // SIDH [10:3]
    }
}

/*
 * @brief  Convert MCP2515 register format to standard CAN ID
 * @param  sidh: SIDH register value
 * @param  sidl: SIDL register value
 * @retval 11-bit CAN ID
 */
static uint32_t CAN_ConvertRegsToStdId(uint8_t sidh, uint8_t sidl)
{
    uint32_t id;

    id = (uint32_t)sidh << 3;
    id |= (uint32_t)(sidl >> 5);

    return id;
}

/*
 * @brief  Convert MCP2515 register format to extended CAN ID
 * @param  sidh: SIDH register value
 * @param  sidl: SIDL register value
 * @param  eid8: EID8 register value
 * @param  eid0: EID0 register value
 * @retval 29-bit CAN ID
 */
static uint32_t CAN_ConvertRegsToExtId(uint8_t sidh, uint8_t sidl, uint8_t eid8, uint8_t eid0)
{
    uint32_t id;
    uint8_t sidl_lo2bits;
    uint8_t sidl_hi3bits;

    /* Extract SIDL bits */
    sidl_lo2bits = (sidl & 0x03); // EID[17:16]
    sidl_hi3bits = (sidl >> 5);   // SID[2:0]

    /* Build ID from MSB to LSB following reference algorithm */
    id = (uint32_t)sidh << 3; // SID[10:3]
    id = id + sidl_hi3bits;   // SID[2:0]
    id = id << 2;             // Shift for EID[17:16]
    id = id + sidl_lo2bits;   // EID[17:16]
    id = id << 8;             // Shift for EID[15:8]
    id = id + eid8;           // EID[15:8]
    id = id << 8;             // Shift for EID[7:0]
    id = id + eid0;           // EID[7:0]

    return id;
}

/*
 * @brief  Configure CAN bit timing for specified baud rate
 * @param  baudRate: Desired baud rate in kbps
 * @retval true if baud rate supported, false otherwise
 * @note   Assumes 16MHz MCP2515 oscillator
 */
static bool CAN_ConfigureBitTiming(uint16_t baudRate)
{
    /*
     * Bit timing calculation for 16MHz crystal:
     * TQ = 2 * (BRP + 1) / F_OSC
     * Bit Time = (SYNC_SEG + PROP_SEG + PS1 + PS2) * TQ
     *
     * We use: SYNC_SEG = 1 TQ (fixed)
     *         PROP_SEG = 5 TQ
     *         PS1 = 6 TQ
     *         PS2 = 4 TQ
     *         Total = 16 TQ per bit
     *
     * For different baud rates, we adjust BRP:
     * - 1000 kbps: BRP=0, TQ=0.125us, Bit=2us (not recommended for 16MHz)
     * -  500 kbps: BRP=0, TQ=0.125us, Bit=2us
     * -  250 kbps: BRP=1, TQ=0.25us,  Bit=4us
     * -  125 kbps: BRP=3, TQ=0.5us,   Bit=8us
     */

    uint8_t cnf1, cnf2, cnf3;

    // CNF2: BTLMODE=1, SAM=1, PHSEG1=101 (6TQ-1), PRSEG=100 (5TQ-1)
    cnf2 = 0xE5; // 1 1 100 101

    // CNF3: SOF=1, WAKFIL=0, PHSEG2=011 (4TQ-1)
    cnf3 = 0x83; // 1 0 000 011

    switch (baudRate)
    {
    case 1000: // 1 Mbps
        // BRP=0, SJW=1TQ
        cnf1 = 0x00; // 00 000000
        break;

    case 500: // 500 kbps
        // BRP=0, SJW=1TQ
        cnf1 = 0x00; // 00 000000
        break;

    case 250: // 250 kbps
        // BRP=1, SJW=1TQ
        cnf1 = 0x01; // 00 000001
        break;

    case 125: // 125 kbps
        // BRP=3, SJW=1TQ
        cnf1 = 0x03; // 00 000011
        break;

    case 100: // 100 kbps
        // BRP=4, SJW=1TQ
        cnf1 = 0x04; // 00 000100
        break;

    case 50: // 50 kbps
        // BRP=9, SJW=1TQ
        cnf1 = 0x09; // 00 001001
        break;

    default:
        return false; // Unsupported baud rate
    }

    // Write bit timing configuration registers
    MCP2515_WriteRegister(MCP2515_CNF1, cnf1);
    MCP2515_WriteRegister(MCP2515_CNF2, cnf2);
    MCP2515_WriteRegister(MCP2515_CNF3, cnf3);

    return true;
}

/* ========== Public Functions ========== */

/*
 * @brief  Initialize CAN driver and MCP2515
 * @param  baudRate: Desired CAN baud rate in kbps
 * @retval true if initialization successful, false otherwise
 */
bool CAN_Init(uint16_t baudRate)
{
    uint8_t testRead;

    /* Step 1: Initialize SPI and GPIO */
    SPI1_Pins_Init();
    SPI1_Init();

    /* Step 2: Initialize MCP2515 CS pin */
    MCP2515_Init();

    /* Step 3: Reset MCP2515 to default state */
    MCP2515_Reset();
    delay(10);

    /* DEBUG: Test SPI communication by reading CANSTAT after reset */
    testRead = MCP2515_ReadRegister(MCP2515_CANSTAT);
    // After reset, CANSTAT should be 0x80 (config mode)
    // If testRead == 0xFF or 0x00, SPI is not working
    // Set breakpoint here and check testRead value

    /* Step 4: Enter configuration mode */
    if (!MCP2515_SetMode(CANCTRL_REQOP_CONFIG))
    {
        return false; // Failed to enter config mode
    }

    /* Step 5: Configure bit timing */
    if (!CAN_ConfigureBitTiming(baudRate))
    {
        return false; // Unsupported baud rate
    }

    /* Step 6: Configure receive filters and masks */
    // Set all masks to 0x00 (accept all messages - promiscuous mode)
    uint8_t mask[4] = {0x00, 0x00, 0x00, 0x00};
    MCP2515_WriteByteSequence(0x20, 0x23, mask); // RXM0
    MCP2515_WriteByteSequence(0x24, 0x27, mask); // RXM1

    /* Step 7: Configure RX buffers (EXACT match to Microchip CANSPI.c) */
    // RXB0CTRL: 0x04 = Enable BUKT (rollover), Accept Filter 0
    // Bit 2 (BUKT) = 1: Rollover enabled
    // Bits 6-5 (RXM) = 00: Receive all valid messages using filters
    MCP2515_WriteRegister(MCP2515_RXB0CTRL, 0x04);

    // RXB1CTRL: 0x01 = Accept Filter 1
    // Bits 6-5 (RXM) = 00: Receive all valid messages using filters
    MCP2515_WriteRegister(MCP2515_RXB1CTRL, 0x01);

    /* Step 8: Enable interrupts for RX buffers (Microchip CANSPI.c uses this) */
    // CANINTE: Enable RX0IF and RX1IF interrupts
    // This is important even if you're polling - keeps MCP2515 in correct state
    MCP2515_WriteRegister(MCP2515_CANINTE, 0x03); // Bit 0 = RX0IE, Bit 1 = RX1IE

    /* Step 9: Clear all interrupt flags */
    MCP2515_WriteRegister(MCP2515_CANINTF, 0x00);

    /* Step 10: Enter loopback mode for testing without CAN transceiver */
    // Microchip reference uses Normal mode, but we use Loopback for testing
    if (!MCP2515_SetMode(CANCTRL_REQOP_LOOPBACK))
    {
        return false; // Failed to enter loopback mode
    }

    // Small delay to stabilize
    delay(10);

    return true;
}

/*
 * @brief  Transmit CAN message
 * @param  msg: Pointer to CAN message structure
 * @retval true if message queued for transmission, false if all buffers full
 */
bool CAN_Transmit(CAN_Message_t *msg)
{
    uint8_t idRegs[4];
    uint8_t status;
    uint8_t dlc;

    /* Validate and limit DLC to prevent buffer overflow */
    dlc = (msg->frame.dlc > 8) ? 8 : msg->frame.dlc;

    /* Convert CAN ID to register format */
    CAN_ConvertIdToRegs(msg->frame.id, msg->frame.idType, idRegs);

    /* Read status to find empty TX buffer */
    status = MCP2515_ReadStatus();

    /* Check TX buffer 0 */
    if ((status & 0x04) == 0) // TXB0REQ bit is clear
    {
        MCP2515_LoadTxSequence(MCP2515_LOAD_TXB0SIDH, idRegs, dlc, &msg->frame.data0);
        MCP2515_RequestToSend(MCP2515_RTS_TX0);
        return true;
    }
    /* Check TX buffer 1 */
    else if ((status & 0x10) == 0) // TXB1REQ bit is clear
    {
        MCP2515_LoadTxSequence(MCP2515_LOAD_TXB1SIDH, idRegs, dlc, &msg->frame.data0);
        MCP2515_RequestToSend(MCP2515_RTS_TX1);
        return true;
    }
    /* Check TX buffer 2 */
    else if ((status & 0x40) == 0) // TXB2REQ bit is clear
    {
        MCP2515_LoadTxSequence(MCP2515_LOAD_TXB2SIDH, idRegs, dlc, &msg->frame.data0);
        MCP2515_RequestToSend(MCP2515_RTS_TX2);
        return true;
    }

    /* All buffers are full */
    return false;
}

/*
 * @brief  Receive CAN message
 * @param  msg: Pointer to CAN message structure to store received message
 * @retval true if message received, false if no message available
 */
bool CAN_Receive(CAN_Message_t *msg)
{
    uint8_t rxStatus;
    uint8_t rxBuffer[13]; // Buffer for ID + DLC + 8 data bytes
    uint8_t bufferLocation;
    uint8_t msgType;

    /* Get RX status */
    rxStatus = MCP2515_GetRxStatus();

    /* Extract buffer location and message type (matching Microchip reference) */
    /* Bits [7:6]: rxBuffer (0=no msg, 1=RXB0, 2=RXB1, 3=both) */
    /* Bits [4:3]: msgType (0=std, 1=std RTR, 2=ext, 3=ext RTR) */
    bufferLocation = (rxStatus >> 6) & 0x03; // Bits [7:6]: buffer location
    msgType = (rxStatus >> 3) & 0x03;        // Bits [4:3]: message type

    /* Check if any message is available */
    if (bufferLocation == 0)
    {
        return false; // No message
    }

    /* Determine which buffer has the message */
    /* bufferLocation: 1 = MSG_IN_RXB0, 2 = MSG_IN_RXB1, 3 = MSG_IN_BOTH_BUFFERS */
    if ((bufferLocation == 0x01) || (bufferLocation == 0x03)) // RXB0 or both
    {
        MCP2515_ReadRxSequence(MCP2515_READ_RXB0SIDH, rxBuffer, 13);
    }
    else // RXB1
    {
        MCP2515_ReadRxSequence(MCP2515_READ_RXB1SIDH, rxBuffer, 13);
    }

    /* Check if extended or standard ID (msgType: 0x00=std, 0x01=std RTR, 0x02=ext, 0x03=ext RTR) */
    if (msgType >= 0x02) // Extended ID
    {
        msg->frame.idType = CAN_MSG_EXT_ID;
        msg->frame.id = CAN_ConvertRegsToExtId(rxBuffer[0], rxBuffer[1], rxBuffer[2], rxBuffer[3]);
    }
    else // Standard ID
    {
        msg->frame.idType = CAN_MSG_STD_ID;
        msg->frame.id = CAN_ConvertRegsToStdId(rxBuffer[0], rxBuffer[1]);
    }

    /* Extract DLC and data */
    msg->frame.dlc = rxBuffer[4] & 0x0F; // DLC is lower 4 bits
    msg->frame.data0 = rxBuffer[5];
    msg->frame.data1 = rxBuffer[6];
    msg->frame.data2 = rxBuffer[7];
    msg->frame.data3 = rxBuffer[8];
    msg->frame.data4 = rxBuffer[9];
    msg->frame.data5 = rxBuffer[10];
    msg->frame.data6 = rxBuffer[11];
    msg->frame.data7 = rxBuffer[12];

    /* Clear interrupt flags after reading message */
    /* Important: This must be done to allow new messages to be received */
    if ((bufferLocation == 0x01) || (bufferLocation == 0x03)) // RXB0
    {
        MCP2515_BitModify(MCP2515_CANINTF, 0x01, 0x00); // Clear RX0IF (bit 0)
    }
    else // RXB1 (bufferLocation == 0x02)
    {
        MCP2515_BitModify(MCP2515_CANINTF, 0x02, 0x00); // Clear RX1IF (bit 1)
    }

    return true;
}
