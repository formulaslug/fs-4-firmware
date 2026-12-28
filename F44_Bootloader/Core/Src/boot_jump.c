/*
 * bootloader_jump.c
 *
 *  Created on: Nov 23, 2026
 *      Author: emmas
 */

#include <boot_jump.h>
#include <main_bootloader.h>
#include "flash_layout.h"
#include "app_header.h"

#define APP_MAGIC 0xABCDEFAB

typedef void (*pFunction)(void); // pointer to a function

void JumpToApplication(void) {

	uint32_t appStack;
	uint32_t appResetHandler;
	pFunction appEntry; // appEntry is a pointer to a function

	appStack = *(volatile uint32_t*) APP_START_ADDR; // read application stack pointer

	appResetHandler = *(volatile uint32_t*) (APP_START_ADDR+4); //read reset handler address

	appEntry = (pFunction) appResetHandler; // point to what is at reset handler address

	__disable_irq(); // disable interrupts

	__set_MSP(appStack); // set main stack pointer

	appEntry(); // go to application reset handler
}

int IsAppValid(void) {

	uint32_t HDR_ADDR = APP_HEADER_ADDR;
	const app_header_t *app_header = (const app_header_t *)HDR_ADDR; // read app header struct stored at header address

	if (app_header->magic != APP_MAGIC) // return 1 if magic numbers do not match
		return 1;

	uint32_t reset_handler = *(uint32_t *)(APP_START_ADDR+4); // return 2 if reset handler address does not start after application
	if ((reset_handler & 0xFF000000) != 0x08000000)
		return 2;

	if (app_header->size == 0 || app_header->size > APP_MAX_SIZE)
		return 3;

	uint32_t calc_crc = CalculateCRC();
	if (calc_crc != app_header->crc)
		return 4;

	return 0;

}

int CalculateCRC(const uint32_t* data) {

	RCC->AHB1ENR |= 0x01000; // enable CRC clock
	CRC->CR |= 0x01; // reset CRC calculator and initialize data register to 0xFFFF FFFF

	CRC->DR = *data; // write to CRC_DR

	uint32_t crc = CRC->DR; // read crc from data register

	CRC->CR |= 0x01;

	return crc;

}
