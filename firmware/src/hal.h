#ifndef HAL_H
#define HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "bms_logic.h"

void     hal_init(void);
uint32_t hal_millis(void);
void     hal_delay_ms(uint32_t ms);

/* Zero the current channel; call with both FETs off */
void     hal_current_autozero(void);

void     hal_measure(bms_meas_t *m);
void     hal_set_fets(bool chg, bool dsg);
void     hal_set_balance(uint8_t mask);
void     hal_uart_write(const char *s);

#endif
