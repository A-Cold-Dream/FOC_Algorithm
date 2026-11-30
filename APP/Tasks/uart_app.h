#ifndef __UART_APP_H
#define __UART_APP_H

#include <stdarg.h>
#include <stdio.h>
#include "cmsis_os.h"
#include "usart.h"
#include "MT6701CT.h"

void TX_proc(void);
void uart_printf(const char *fmt,...);

#endif  
