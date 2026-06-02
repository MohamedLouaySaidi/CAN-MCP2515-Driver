# MCP2515 CAN Driver for STM32F4 (Bare Metal C)

Bare-metal (register-level) driver for the MCP2515 CAN controller on STM32F407. Includes register-level SPI1, SysTick timing utilities, a high-level CAN API, and a simple test application.

## Highlights
- MCP2515 SPI instruction set and register access
- Register-level SPI1 driver (Mode 0, MSB-first)
- SysTick timing utilities for microsecond/millisecond delays
- High-level CAN API: init, transmit, receive, status
- Test app: echo frames and periodic TX

## Bare-Metal Drivers (Register Level)
- SPI: spi.c/.h configures GPIOA PA5/PA6/PA7 for SPI1 and provides blocking transmit/receive plus CS control
- Timer/Delay: delay.c/.h uses SysTick at register level for delay utilities

## Files
- can_driver.c/.h - High-level CAN API
- mcp2515.c/.h - MCP2515 low-level driver
- spi.c/.h - SPI1 transport (register-level)
- delay.c/.h - SysTick delay utilities (register-level)
- main.c - Test application
- CAN-MCP2515.uvprojx - Keil uVision project

## Build
Open CAN-MCP2515.uvprojx in Keil uVision and build for the STM32F407 target.

## Usage
Use the high-level API from can_driver.h:
- CAN_Init(baud_kbps)
- CAN_Transmit(&msg)
- CAN_Receive(&msg)

See main.c for a working example.

## Notes
- Update SPI pins or CS pin mapping in spi.c if your wiring differs
- SysTick delay constants assume a 16 MHz SysTick clock; adjust for your system clock
