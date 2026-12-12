/*
 * app_header.h
 *
 *  Created on: Nov 23, 2026
 *      Author: emmas
 */

#ifndef INC_APP_HEADER_H_
#define INC_APP_HEADER_H_

#include "flash_layout.h"

typedef struct
{
	uint32_t ota_flag; // set flag when ready to flash update
	uint32_t magic;
	uint32_t size; // size of application
	uint32_t crc;
	uint32_t version; // application version
} app_header_t;

#endif /* INC_APP_HEADER_H_ */
