#ifndef LINK_H
#define LINK_H

#include <stdint.h>

void     Link_Init(void);
uint32_t Link_Requests(void);    /* POS? answered since boot */
uint32_t Link_Errors(void);      /* lines answered with ERR */

#endif
