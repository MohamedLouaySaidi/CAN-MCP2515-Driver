#ifndef MCP2515_H_
#define MCP2515_H_

#include <stdint.h>
#include <stdbool.h>

/* ========== MCP2515 SPI Instruction Set ========== */
#define MCP2515_RESET 0xC0
#define MCP2515_READ 0x03
#define MCP2515_WRITE 0x02
#define MCP2515_BIT_MODIFY 0x05
#define MCP2515_READ_STATUS 0xA0
#define MCP2515_RX_STATUS 0xB0

/* Fast Read RX Buffer Instructions */
#define MCP2515_READ_RXB0SIDH 0x90
#define MCP2515_READ_RXB1SIDH 0x94

/* Fast Load TX Buffer Instructions */
#define MCP2515_LOAD_TXB0SIDH 0x40
#define MCP2515_LOAD_TXB1SIDH 0x42
#define MCP2515_LOAD_TXB2SIDH 0x44

/* Request-to-Send Instructions */
#define MCP2515_RTS_TX0 0x81
#define MCP2515_RTS_TX1 0x82
#define MCP2515_RTS_TX2 0x84

/* ========== MCP2515 Register Addresses ========== */
/* Control and Status Registers */
#define MCP2515_CANCTRL 0x0F
#define MCP2515_CANSTAT 0x0E
#define MCP2515_CANINTE 0x2B
#define MCP2515_CANINTF 0x2C
#define MCP2515_EFLG 0x2D

/* Bit Timing Configuration Registers */
#define MCP2515_CNF1 0x2A
#define MCP2515_CNF2 0x29
#define MCP2515_CNF3 0x28

/* Error Counters */
#define MCP2515_TEC 0x1C
#define MCP2515_REC 0x1D

/* Pin Control Registers */
#define MCP2515_BFPCTRL 0x0C
#define MCP2515_TXRTSCTRL 0x0D

/* RX Buffer Control Registers */
#define MCP2515_RXB0CTRL 0x60
#define MCP2515_RXB1CTRL 0x70

/* ========== CANCTRL Register Bits ========== */
#define CANCTRL_REQOP_MASK 0xE0
#define CANCTRL_REQOP_NORMAL 0x00
#define CANCTRL_REQOP_SLEEP 0x20
#define CANCTRL_REQOP_LOOPBACK 0x40
#define CANCTRL_REQOP_LISTENONLY 0x60
#define CANCTRL_REQOP_CONFIG 0x80

/* ========== CANSTAT Register Bits ========== */
#define CANSTAT_OPMOD_MASK 0xE0

/* ========== RXBnCTRL Register Bits ========== */
#define MCP_RXB_RX_MASK 0x60   // Receive buffer operating mode bits
#define MCP_RXB_RX_ANY 0x60    // Accept all messages (including invalid)
#define MCP_RXB_RX_STDEXT 0x00 // Accept standard and extended frames
#define MCP_RXB_BUKT_MASK 0x04 // Rollover enable bit (RXB0 -> RXB1)

/* ========== BFPCTRL Register Bits ========== */
#define MCP_BxBFS_MASK 0x30 // BF pin function select bits
#define MCP_BxBFE_MASK 0x0C // BF pin enable bits

/* ========== Function Prototypes ========== */

/* Initialization and Control */
void MCP2515_Init(void);
void MCP2515_Reset(void);
bool MCP2515_SetMode(uint8_t mode);

/* Register Access */
uint8_t MCP2515_ReadRegister(uint8_t address);
void MCP2515_WriteRegister(uint8_t address, uint8_t data);
void MCP2515_WriteByteSequence(uint8_t startAddress, uint8_t endAddress, uint8_t *data);
void MCP2515_BitModify(uint8_t address, uint8_t mask, uint8_t data);

/* Buffer Operations */
void MCP2515_ReadRxSequence(uint8_t instruction, uint8_t *data, uint8_t length);
void MCP2515_LoadTxSequence(uint8_t instruction, uint8_t *idReg, uint8_t dlc, uint8_t *data);
void MCP2515_RequestToSend(uint8_t instruction);

/* Status Functions */
uint8_t MCP2515_ReadStatus(void);
uint8_t MCP2515_GetRxStatus(void);

#endif /* MCP2515_H_ */