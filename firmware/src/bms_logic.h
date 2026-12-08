#ifndef BMS_LOGIC_H
#define BMS_LOGIC_H

/*
 * Hardware-independent BMS logic: protection, state machine, balancing
 * and SoC. Builds on the target and on a PC for the unit tests.
 */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "bms_config.h"

typedef struct {
    uint16_t cell_mV[NCELLS];
    int32_t  current_mA;        /* + charging, - discharging */
    int16_t  temp_dC;           /* 0.1 degC */
} bms_meas_t;

typedef enum {
    BMS_IDLE = 0,
    BMS_CHARGE,
    BMS_DISCHARGE,
    BMS_FAULT
} bms_state_t;

/* Fault bits */
#define F_OV        0x01u
#define F_UV        0x02u
#define F_OT        0x04u
#define F_UT_CHG    0x08u
#define F_OC        0x10u

typedef struct {
    bms_state_t state;
    uint8_t     faults;
    bool        chg_fet;
    bool        dsg_fet;
    uint8_t     bal_mask;       /* bit n = bleed on cell n */

    float       soc;            /* % */
    uint32_t    rest_ms;
    bool        ocv_done;       /* OCV correction already applied this rest */

    /* debounce counters */
    uint8_t     ov_cnt, uv_cnt, ot_cnt, ut_cnt;
    uint32_t    oc_timer_ms;
} bms_t;

void        bms_init(bms_t *b, const bms_meas_t *m);
void        bms_step(bms_t *b, const bms_meas_t *m, uint32_t dt_ms);

float       bms_soc_from_ocv(uint16_t cell_mV);
uint16_t    bms_min_cell(const bms_meas_t *m);
uint16_t    bms_max_cell(const bms_meas_t *m);

/* "$BMS,t,v1,v2,v3,v4,i,temp,soc10,state,faults,bal*CS\r\n" */
int         bms_format_frame(const bms_t *b, const bms_meas_t *m, uint32_t t_ms,
                             char *buf, size_t len);

#endif
