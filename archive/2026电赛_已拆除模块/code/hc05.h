#ifndef _HC05_H
#define _HC05_H

#include "headfile.h"

#include <stdint.h>


void HC05_SendString(char *Buf);
uint16_t HC05_ReadRecv(uint8_t *outBuf, uint16_t maxLen);

#endif