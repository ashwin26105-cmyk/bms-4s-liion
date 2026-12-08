#include <stdio.h>
#include "bms_logic.h"

/* Approximate rested OCV for an NMC 18650 cell, 0..100 % in 10 % steps */
static const uint16_t k_ocv_mV[11] = {
    3270, 3540, 3620, 3670, 3710, 3760, 3850, 3930, 4010, 4090, 4180
};

float bms_soc_from_ocv(uint16_t mv)
{
    uint32_t i;

    if (mv <= k_ocv_mV[0])  { return 0.0f; }
    if (mv >= k_ocv_mV[10]) { return 100.0f; }

    for (i = 0; i < 10u; i++) {
        if (mv < k_ocv_mV[i + 1u]) {
            float frac = (float)(mv - k_ocv_mV[i]) /
                         (float)(k_ocv_mV[i + 1u] - k_ocv_mV[i]);
            return 10.0f * ((float)i + frac);
        }
    }
    return 100.0f;
}

uint16_t bms_min_cell(const bms_meas_t *m)
{
    uint16_t v = m->cell_mV[0];
    for (int i = 1; i < NCELLS; i++) {
        if (m->cell_mV[i] < v) { v = m->cell_mV[i]; }
    }
    return v;
}

uint16_t bms_max_cell(const bms_meas_t *m)
{
    uint16_t v = m->cell_mV[0];
    for (int i = 1; i < NCELLS; i++) {
        if (m->cell_mV[i] > v) { v = m->cell_mV[i]; }
    }
    return v;
}

static uint16_t avg_cell(const bms_meas_t *m)
{
    uint32_t s = 0;
    for (int i = 0; i < NCELLS; i++) { s += m->cell_mV[i]; }
    return (uint16_t)(s / NCELLS);
}

/* Set after `set` is true for FAULT_DEBOUNCE samples, clear when `clr` is true */
static void debounce(uint8_t *faults, uint8_t bit, uint8_t *cnt, bool set, bool clr)
{
    if (*faults & bit) {
        if (clr) {
            *faults &= (uint8_t)~bit;
            *cnt = 0;
        }
    } else if (set) {
        if (++(*cnt) >= FAULT_DEBOUNCE) {
            *faults |= bit;
            *cnt = 0;
        }
    } else {
        *cnt = 0;
    }
}

static void update_faults(bms_t *b, const bms_meas_t *m, uint32_t dt_ms)
{
    uint16_t vmax = bms_max_cell(m);
    uint16_t vmin = bms_min_cell(m);
    int32_t  i    = m->current_mA;
    int32_t  iabs = (i < 0) ? -i : i;

    debounce(&b->faults, F_OV, &b->ov_cnt, vmax >= OV_SET_MV, vmax <= OV_CLR_MV);
    debounce(&b->faults, F_UV, &b->uv_cnt, vmin <= UV_SET_MV, vmin >= UV_CLR_MV);
    debounce(&b->faults, F_OT, &b->ot_cnt, m->temp_dC >= OT_SET_DC, m->temp_dC <= OT_CLR_DC);
    debounce(&b->faults, F_UT_CHG, &b->ut_cnt,
             (m->temp_dC <= UT_CHG_SET_DC) && (i > I_ACTIVE_ENTER_MA),
             m->temp_dC >= UT_CHG_CLR_DC);

    /* Overcurrent trips at once; the FETs are off so retry after a delay */
    if (b->faults & F_OC) {
        b->oc_timer_ms += dt_ms;
        if (b->oc_timer_ms >= OC_RETRY_MS) {
            b->faults &= (uint8_t)~F_OC;
        }
    } else if (iabs >= OC_SET_MA) {
        b->faults |= F_OC;
        b->oc_timer_ms = 0;
    }

    /* Back-to-back FETs: block only the direction that is unsafe */
    b->chg_fet = (b->faults & (F_OV | F_OT | F_UT_CHG | F_OC)) == 0u;
    b->dsg_fet = (b->faults & (F_UV | F_OT | F_OC)) == 0u;
}

static void update_state(bms_t *b, const bms_meas_t *m)
{
    int32_t i = m->current_mA;

    if (b->faults != 0u) {
        b->state = BMS_FAULT;
        return;
    }

    switch (b->state) {
    case BMS_CHARGE:
        if (i < -I_ACTIVE_ENTER_MA)     { b->state = BMS_DISCHARGE; }
        else if (i < I_ACTIVE_EXIT_MA)  { b->state = BMS_IDLE; }
        break;
    case BMS_DISCHARGE:
        if (i > I_ACTIVE_ENTER_MA)      { b->state = BMS_CHARGE; }
        else if (i > -I_ACTIVE_EXIT_MA) { b->state = BMS_IDLE; }
        break;
    case BMS_FAULT:
    case BMS_IDLE:
    default:
        if (i > I_ACTIVE_ENTER_MA)       { b->state = BMS_CHARGE; }
        else if (i < -I_ACTIVE_ENTER_MA) { b->state = BMS_DISCHARGE; }
        else                             { b->state = BMS_IDLE; }
        break;
    }
}

static void update_balancing(bms_t *b, const bms_meas_t *m)
{
    uint16_t vmin = bms_min_cell(m);
    uint8_t  mask = b->bal_mask;

    bool allowed = (b->state == BMS_CHARGE || b->state == BMS_IDLE) &&
                   (b->faults == 0u) &&
                   (m->temp_dC < BAL_MAX_TEMP_DC);

    if (!allowed) {
        b->bal_mask = 0;
        return;
    }

    for (int n = 0; n < NCELLS; n++) {
        uint16_t delta = (uint16_t)(m->cell_mV[n] - vmin);
        uint8_t  bit   = (uint8_t)(1u << n);

        if (mask & bit) {
            if (delta <= BAL_STOP_DELTA_MV) { mask &= (uint8_t)~bit; }
        } else if (delta >= BAL_START_DELTA_MV && m->cell_mV[n] >= BAL_MIN_CELL_MV) {
            mask |= bit;
        }
    }
    b->bal_mask = mask;
}

static void update_soc(bms_t *b, const bms_meas_t *m, uint32_t dt_ms)
{
    int32_t i    = m->current_mA;
    int32_t iabs = (i < 0) ? -i : i;

    /* Coulomb counting: dSoC = I * dt / capacity */
    b->soc += ((float)i * (float)dt_ms / 3600000.0f) / CELL_CAPACITY_MAH * 100.0f;

    /* At rest long enough, the cell voltage is close to OCV */
    if (iabs < REST_CURRENT_MA) {
        b->rest_ms += dt_ms;
        if (b->rest_ms >= REST_TIME_MS && !b->ocv_done) {
            b->soc = bms_soc_from_ocv(avg_cell(m));
            b->ocv_done = true;
        }
    } else {
        b->rest_ms = 0;
        b->ocv_done = false;
    }

    /* End of CV charge: top cell at full voltage and current tapered off */
    if (b->state == BMS_CHARGE && bms_max_cell(m) >= FULL_CELL_MV && i < FULL_TAPER_MA) {
        b->soc = 100.0f;
    }

    if (b->soc < 0.0f)   { b->soc = 0.0f; }
    if (b->soc > 100.0f) { b->soc = 100.0f; }
}

void bms_init(bms_t *b, const bms_meas_t *m)
{
    b->state    = BMS_IDLE;
    b->faults   = 0;
    b->chg_fet  = false;
    b->dsg_fet  = false;
    b->bal_mask = 0;
    b->rest_ms  = 0;
    b->ocv_done = true;
    b->ov_cnt = b->uv_cnt = b->ot_cnt = b->ut_cnt = 0;
    b->oc_timer_ms = 0;

    /* Assume the pack has been resting at power-up */
    b->soc = bms_soc_from_ocv(avg_cell(m));
}

void bms_step(bms_t *b, const bms_meas_t *m, uint32_t dt_ms)
{
    update_faults(b, m, dt_ms);
    update_state(b, m);
    update_balancing(b, m);
    update_soc(b, m, dt_ms);
}

int bms_format_frame(const bms_t *b, const bms_meas_t *m, uint32_t t_ms,
                     char *buf, size_t len)
{
    int n;
    uint8_t cs = 0;

    n = snprintf(buf, len, "$BMS,%lu,%u,%u,%u,%u,%ld,%d,%d,%d,%02X,%X",
                 (unsigned long)t_ms,
                 m->cell_mV[0], m->cell_mV[1], m->cell_mV[2], m->cell_mV[3],
                 (long)m->current_mA, m->temp_dC,
                 (int)(b->soc * 10.0f + 0.5f), (int)b->state,
                 b->faults, b->bal_mask);
    if (n < 0 || (size_t)n + 6u > len) {
        return -1;
    }

    /* NMEA-style XOR of everything between '$' and '*' */
    for (int k = 1; k < n; k++) {
        cs ^= (uint8_t)buf[k];
    }
    n += snprintf(buf + n, len - (size_t)n, "*%02X\r\n", cs);
    return n;
}
