/*
 * mcp2515.c
 *
 * MCP2515 CAN Controller Driver - Hardware Abstraction Layer
 * Bare metal implementation for STM32F4xx
 */

#include "mcp2515.h"
#include "spi.h"
#include "delay.h"

/* ========== Private Helper Functions ========== */

/*
 * @brief  Send single byte via SPI
 * @param  data: Byte to transmit
 * @retval None
 */
static void MCP2515_SPI_Tx(uint8_t data)
{
    spi1_transmit(&data, 1);
}

/*
 * @brief  Receive single byte via SPI
 * @retval Received byte
 */
static uint8_t MCP2515_SPI_Rx(void)
{
    uint8_t data = 0;
    spi1_receive(&data, 1);
    return data;
}

/*
 * @brief  Transmit buffer via SPI
 * @param  buffer: Pointer to data buffer
 * @param  length: Number of bytes to transmit
 * @retval None
 */
static void MCP2515_SPI_TxBuffer(uint8_t *buffer, uint8_t length)
{
    spi1_transmit(buffer, length);
}

/*
 * @brief  Receive buffer via SPI
 * @param  buffer: Pointer to receive buffer
 * @param  length: Number of bytes to receive
 * @retval None
 */
static void MCP2515_SPI_RxBuffer(uint8_t *buffer, uint8_t length)
{
    spi1_receive(buffer, length);
}

/* ========== Public Functions ========== */

/*
 * @brief  Initialize MCP2515 module
 * @note   This function initializes CS pin and ensures MCP2515 is ready
 * @retval None
 */
void MCP2515_Init(void)
{
    /* Initialize CS pin (PB0) as output */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

    /* Configure PB0 as output */
    GPIOB->MODER |= GPIO_MODER_MODE0_0;
    GPIOB->MODER &= ~GPIO_MODER_MODE0_1;

    /* Set output type to push-pull */
    GPIOB->OTYPER &= ~GPIO_OTYPER_OT0;

    /* Set speed to high */
    GPIOB->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR0;

    /* No pull-up, pull-down */
    GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPD0);

    /* Disable CS (set high) */
    cs_disable();

    /* Small delay to allow MCP2515 to power up */
    delay(10);
}

/*
 * @brief  Send RESET command to MCP2515
 * @note   Resets internal registers to default state
 * @retval None
 */
void MCP2515_Reset(void)
{
    cs_enable();

    MCP2515_SPI_Tx(MCP2515_RESET);

    cs_disable();

    /* Wait for MCP2515 to reset (typically takes ~128 oscillator cycles) */
    delay(10);
}

/*
 * @brief  Read single register from MCP2515
 * @param  address: Register address to read
 * @retval Register value
 */
uint8_t MCP2515_ReadRegister(uint8_t address)
{
    uint8_t retVal;

    cs_enable();

    /* Send READ instruction */
    MCP2515_SPI_Tx(MCP2515_READ);

    /* Send register address */
    MCP2515_SPI_Tx(address);

    /* Read data */
    retVal = MCP2515_SPI_Rx();

    cs_disable();

    return retVal;
}

/*
 * @brief  Write single register to MCP2515
 * @param  address: Register address to write
 * @param  data: Data to write
 * @retval None
 */
void MCP2515_WriteRegister(uint8_t address, uint8_t data)
{
    cs_enable();

    /* Send WRITE instruction */
    MCP2515_SPI_Tx(MCP2515_WRITE);

    /* Send register address */
    MCP2515_SPI_Tx(address);

    /* Send data */
    MCP2515_SPI_Tx(data);

    cs_disable();
}

/*
 * @brief  Modify specific bits in a register
 * @param  address: Register address
 * @param  mask: Bit mask (1 = bit will be modified)
 * @param  data: New bit values
 * @retval None
 * @note   This is a powerful MCP2515 feature that allows atomic bit changes
 *         Example: To set bit 5, use mask=0x20, data=0x20
 *                  To clear bit 3, use mask=0x08, data=0x00
 */
void MCP2515_BitModify(uint8_t address, uint8_t mask, uint8_t data)
{
    cs_enable();

    /* Send BIT MODIFY instruction */
    MCP2515_SPI_Tx(MCP2515_BIT_MODIFY);

    /* Send register address */
    MCP2515_SPI_Tx(address);

    /* Send mask */
    MCP2515_SPI_Tx(mask);

    /* Send data */
    MCP2515_SPI_Tx(data);

    cs_disable();
}

/*
 * @brief  Set MCP2515 operating mode
 * @param  mode: Desired mode (use CANCTRL_REQOP_xxx constants)
 * @retval true if mode change successful, false otherwise
 *
 * This matches Microchip's official MCP2515.c implementation.
 * Uses direct CANCTRL write (not BitModify) for better reliability.
 */
bool MCP2515_SetMode(uint8_t mode)
{
    uint8_t loop = 10;

    /* Write mode directly to CANCTRL register (Microchip method) */
    MCP2515_WriteRegister(MCP2515_CANCTRL, mode);

    /* Wait and verify mode change */
    while (loop > 0)
    {
        /* Read CANSTAT to verify mode */
        if ((MCP2515_ReadRegister(MCP2515_CANSTAT) & CANSTAT_OPMOD_MASK) == mode)
        {
            return true;
        }

        delay(1);
        loop--;
    }

    return false;
}

/*
 * @brief  Write multiple bytes to sequential registers
 * @param  startAddress: Starting register address
 * @param  endAddress: Ending register address
 * @param  data: Pointer to data buffer
 * @retval None
 * @note   Used for writing filter/mask registers efficiently
 */
void MCP2515_WriteByteSequence(uint8_t startAddress, uint8_t endAddress, uint8_t *data)
{
    cs_enable();

    /* Send WRITE instruction */
    MCP2515_SPI_Tx(MCP2515_WRITE);

    /* Send starting register address */
    MCP2515_SPI_Tx(startAddress);

    /* Send data bytes */
    MCP2515_SPI_TxBuffer(data, (endAddress - startAddress + 1));

    cs_disable();
}

/*
 * @brief  Read RX buffer using fast read command
 * @param  instruction: Fast read instruction (MCP2515_READ_RXB0SIDH or MCP2515_READ_RXB1SIDH)
 * @param  data: Pointer to receive buffer
 * @param  length: Number of bytes to read
 * @retval None
 * @note   This uses the optimized READ RX BUFFER command for faster reception
 */
void MCP2515_ReadRxSequence(uint8_t instruction, uint8_t *data, uint8_t length)
{
    cs_enable();

    /* Send fast READ RX BUFFER instruction */
    MCP2515_SPI_Tx(instruction);

    /* Read data */
    MCP2515_SPI_RxBuffer(data, length);

    cs_disable();
}

/*
 * @brief  Load TX buffer with CAN message (fast load command)
 * @param  instruction: Fast load instruction (MCP2515_LOAD_TXB0SIDH, etc.)
 * @param  idReg: Pointer to ID registers (4 bytes: SIDH, SIDL, EID8, EID0)
 * @param  dlc: Data length code (0-8)
 * @param  data: Pointer to message data
 * @retval None
 * @note   This uses the optimized LOAD TX BUFFER command
 */
void MCP2515_LoadTxSequence(uint8_t instruction, uint8_t *idReg, uint8_t dlc, uint8_t *data)
{
    cs_enable();

    /* Send fast LOAD TX BUFFER instruction */
    MCP2515_SPI_Tx(instruction);

    /* Send ID registers (4 bytes) */
    MCP2515_SPI_TxBuffer(idReg, 4);

    /* Send DLC */
    MCP2515_SPI_Tx(dlc);

    /* Send data bytes */
    MCP2515_SPI_TxBuffer(data, dlc);

    cs_disable();
}

/*
 * @brief  Request to send (RTS) command
 * @param  instruction: RTS instruction (MCP2515_RTS_TX0, MCP2515_RTS_TX1, MCP2515_RTS_TX2)
 * @retval None
 * @note   Initiates transmission of a loaded TX buffer
 */
void MCP2515_RequestToSend(uint8_t instruction)
{
    cs_enable();

    /* Send RTS instruction */
    MCP2515_SPI_Tx(instruction);

    cs_disable();
}

/*
 * @brief  Read status register (quick status check)
 * @retval Status byte containing TX/RX buffer status
 * @note   Bit mapping:
 *         [7] TX2IF, [6] TXB2REQ, [5] TX1IF, [4] TXB1REQ
 *         [3] TX0IF, [2] TXB0REQ, [1] RX1IF, [0] RX0IF
 */
uint8_t MCP2515_ReadStatus(void)
{
    uint8_t retVal;

    cs_enable();

    /* Send READ STATUS instruction */
    MCP2515_SPI_Tx(MCP2515_READ_STATUS);

    /* Read status byte */
    retVal = MCP2515_SPI_Rx();

    cs_disable();

    return retVal;
}

/*
 * @brief  Get RX status (quick receive status check)
 * @retval RX status byte
 * @note   Bit mapping:
 *         [7:6] Message type, [5:3] Filter match, [2:0] RX buffer status
 */
uint8_t MCP2515_GetRxStatus(void)
{
    uint8_t retVal;

    cs_enable();

    /* Send RX STATUS instruction */
    MCP2515_SPI_Tx(MCP2515_RX_STATUS);

    /* Read RX status byte */
    retVal = MCP2515_SPI_Rx();

    cs_disable();

    return retVal;
}
