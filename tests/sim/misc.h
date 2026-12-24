/* Host stand-in for the SDK's common/misc/misc.h: the parts the tests use. */
#ifndef __MISC_H__
#define __MISC_H__

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef enum {
    SUCCESS = 0,
    ERROR = 1,
    TIMEOUT = 2,
    INVALID = 3,
    NORESC = 4
} BL_Err_Type;

#define ATTR_CLOCK_SECTION

#define ARCH_MemCpy_Fast memcpy

void memcopy_to_fifo(void *fifo_addr, uint8_t *data, uint32_t length);
void fifocopy_to_mem(void *fifo_addr, uint8_t *data, uint32_t length);

#endif
