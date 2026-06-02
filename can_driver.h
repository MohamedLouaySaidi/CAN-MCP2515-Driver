/*
 * can_driver.h
 *
 * High-Level CAN Driver for MCP2515
 * Provides user-friendly API for CAN communication
 */

#ifndef CAN_DRIVER_H_
#define CAN_DRIVER_H_

#include <stdint.h>
#include <stdbool.h>

/* ========== CAN Message Types ========== */
#define CAN_MSG_STD_ID 1 // Standard CAN 2.0A (11-bit ID)
#define CAN_MSG_EXT_ID 2 // Extended CAN 2.0B (29-bit ID)

/* ========== CAN Message Structure ========== */
typedef union
{
    struct
    {
        uint8_t idType; // Message ID type (CAN_MSG_STD_ID or CAN_MSG_EXT_ID)
        uint32_t id;    // CAN identifier (11-bit or 29-bit)
        uint8_t dlc;    // Data length code (0-8)
        uint8_t data0;  // Data byte 0
        uint8_t data1;  // Data byte 1
        uint8_t data2;  // Data byte 2
        uint8_t data3;  // Data byte 3
        uint8_t data4;  // Data byte 4
        uint8_t data5;  // Data byte 5
        uint8_t data6;  // Data byte 6
        uint8_t data7;  // Data byte 7
    } frame;
    uint8_t array[14]; // Array access to entire structure
} CAN_Message_t;

/* ========== Function Prototypes ========== */

/*
 * @brief  Initialize CAN driver and MCP2515
 * @param  baudRate: Desired CAN baud rate (e.g., 125, 250, 500, 1000 kbps)
 * @retval true if initialization successful, false otherwise
 */
bool CAN_Init(uint16_t baudRate);

/*
 * @brief  Transmit CAN message
 * @param  msg: Pointer to CAN message structure
 * @retval true if message queued for transmission, false if all buffers full
 */
bool CAN_Transmit(CAN_Message_t *msg);

/*
 * @brief  Receive CAN message
 * @param  msg: Pointer to CAN message structure to store received message
 * @retval true if message received, false if no message available
 */
bool CAN_Receive(CAN_Message_t *msg);

/*
 * @brief  Check number of messages in receive buffer
 * @retval Number of messages waiting (0-2)
 */
uint8_t CAN_MessagesAvailable(void);

/*
 * @brief  Check if CAN bus is in bus-off state
 * @retval true if bus-off, false otherwise
 */
bool CAN_IsBusOff(void);

/*
 * @brief  Get transmit error counter
 * @retval Transmit error count
 */
uint8_t CAN_GetTxErrorCount(void);

/*
 * @brief  Get receive error counter
 * @retval Receive error count
 */
uint8_t CAN_GetRxErrorCount(void);

#endif /* CAN_DRIVER_H_ */
