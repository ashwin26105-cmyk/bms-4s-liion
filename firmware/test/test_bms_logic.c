/* Host tests for bms_logic.c:  make -C firmware/test */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "bms_logic.h"

static int fails;

#define CHECK(cond) do { \
    if (!(cond)) { printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); fails++; } \
} while (0)

static bms_meas_t meas(uint16_t v1, uint16_t v2, uint16_t v3, uint16_t v4,
                       int32_t i_mA, int16_t t_dC)
{
    bms_meas_t m = { { v1, v2, v3, v4 }, i_mA, t_dC };
    return m;
}

static void steps(bms_t *b, const bms_meas_t *m, int n)
{
    for (int k = 0; k < n; k++) { bms_step(b, m, SAMPLE_PERIOD_MS); }
}

static void test_ocv(void)
{
    CHECK(bms_soc_from_ocv(3000) == 0.0f);
    CHECK(bms_soc_from_ocv(4200) == 100.0f);
    CHECK(fabsf(bms_soc_from_ocv(3710) - 40.0f) < 0.01f);
    CHECK(fabsf(bms_soc_from_ocv(3805) - 55.0f) < 0.01f);
}

static void test_coulomb_counting(void)
{
    bms_t b;
    bms_meas_t m = meas(4180, 4180, 4180, 4180, 0, 250);
    bms_init(&b, &m);
    CHECK(b.soc == 100.0f);

    /* 1 C discharge for 30 min -> 50 % */
    m = meas(3800, 3800, 3800, 3800, -2500, 250);
    for (int k = 0; k < 30 * 60 * 10; k++) { bms_step(&b, &m, SAMPLE_PERIOD_MS); }
    CHECK(fabsf(b.soc - 50.0f) < 0.1f);
    CHECK(b.state == BMS_DISCHARGE);
}

static void test_ocv_correction_after_rest(void)
{
    bms_t b;
    bms_meas_t m = meas(3710, 3710, 3710, 3710, 0, 250);
    bms_init(&b, &m);
    b.soc = 70.0f;                       /* drifted estimate */
    b.ocv_done = false;

    steps(&b, &m, (int)(REST_TIME_MS / SAMPLE_PERIOD_MS) - 1);
    CHECK(b.soc == 70.0f);
    steps(&b, &m, 1);
    CHECK(fabsf(b.soc - 40.0f) < 0.01f);
}

static void test_overvoltage(void)
{
    bms_t b;
    bms_meas_t m = meas(4000, 4000, 4000, 4000, 500, 250);
    bms_init(&b, &m);
    steps(&b, &m, 1);
    CHECK(b.chg_fet && b.dsg_fet);

    m = meas(4260, 4100, 4100, 4100, 500, 250);
    steps(&b, &m, FAULT_DEBOUNCE - 1);
    CHECK(!(b.faults & F_OV));           /* not debounced yet */
    steps(&b, &m, 1);
    CHECK(b.faults & F_OV);
    CHECK(!b.chg_fet && b.dsg_fet);      /* can still discharge */
    CHECK(b.state == BMS_FAULT);

    m = meas(4150, 4100, 4100, 4100, -300, 250);
    steps(&b, &m, 5);
    CHECK(b.faults & F_OV);              /* hysteresis: still above 4.10 V */

    m = meas(4090, 4080, 4080, 4080, -300, 250);
    steps(&b, &m, 1);
    CHECK(!(b.faults & F_OV));
    CHECK(b.chg_fet && b.dsg_fet);
    CHECK(b.state == BMS_DISCHARGE);
}

static void test_undervoltage(void)
{
    bms_t b;
    bms_meas_t m = meas(3500, 3500, 3500, 3500, 0, 250);
    bms_init(&b, &m);

    m = meas(3500, 2750, 3500, 3500, -1000, 250);
    steps(&b, &m, FAULT_DEBOUNCE);
    CHECK(b.faults & F_UV);
    CHECK(b.chg_fet && !b.dsg_fet);      /* can still charge */

    m = meas(3500, 2950, 3500, 3500, 500, 250);
    steps(&b, &m, 3);
    CHECK(b.faults & F_UV);
    m = meas(3500, 3010, 3500, 3500, 500, 250);
    steps(&b, &m, 1);
    CHECK(!(b.faults & F_UV));
}

static void test_overcurrent_retry(void)
{
    bms_t b;
    bms_meas_t m = meas(3700, 3700, 3700, 3700, 0, 250);
    bms_init(&b, &m);

    m.current_mA = -7000;
    steps(&b, &m, 1);
    CHECK(b.faults & F_OC);              /* no debounce on OC */
    CHECK(!b.chg_fet && !b.dsg_fet);

    m.current_mA = 0;                    /* FETs open */
    steps(&b, &m, (int)(OC_RETRY_MS / SAMPLE_PERIOD_MS) - 1);
    CHECK(b.faults & F_OC);
    steps(&b, &m, 1);
    CHECK(!(b.faults & F_OC));
    CHECK(b.chg_fet && b.dsg_fet);
}

static void test_temperature(void)
{
    bms_t b;
    bms_meas_t m = meas(3700, 3700, 3700, 3700, 0, 250);
    bms_init(&b, &m);

    m.temp_dC = 610;
    steps(&b, &m, FAULT_DEBOUNCE);
    CHECK(b.faults & F_OT);
    CHECK(!b.chg_fet && !b.dsg_fet);
    m.temp_dC = 550;
    steps(&b, &m, 2);
    CHECK(b.faults & F_OT);
    m.temp_dC = 490;
    steps(&b, &m, 1);
    CHECK(!(b.faults & F_OT));

    /* Charging below 0 degC blocks charge only */
    m.temp_dC = -20;
    m.current_mA = 800;
    steps(&b, &m, FAULT_DEBOUNCE);
    CHECK(b.faults & F_UT_CHG);
    CHECK(!b.chg_fet && b.dsg_fet);
}

static void test_state_hysteresis(void)
{
    bms_t b;
    bms_meas_t m = meas(3700, 3700, 3700, 3700, 80, 250);
    bms_init(&b, &m);

    steps(&b, &m, 1);
    CHECK(b.state == BMS_IDLE);          /* below enter threshold */
    m.current_mA = 150;
    steps(&b, &m, 1);
    CHECK(b.state == BMS_CHARGE);
    m.current_mA = 60;
    steps(&b, &m, 1);
    CHECK(b.state == BMS_CHARGE);        /* above exit threshold */
    m.current_mA = 40;
    steps(&b, &m, 1);
    CHECK(b.state == BMS_IDLE);
}

static void test_balancing(void)
{
    bms_t b;
    bms_meas_t m = meas(4000, 3970, 3975, 3990, 500, 250);
    bms_init(&b, &m);

    steps(&b, &m, 1);
    CHECK(b.bal_mask == 0x09);           /* cells 1 (+30 mV) and 4 (+20 mV) */

    m = meas(3985, 3970, 3975, 3974, 500, 250);
    steps(&b, &m, 1);
    CHECK(b.bal_mask == 0x01);           /* cell 4 within 5 mV, cell 1 still +15 */

    m = meas(3974, 3970, 3975, 3974, 500, 250);
    steps(&b, &m, 1);
    CHECK(b.bal_mask == 0x00);

    /* Not while discharging */
    m = meas(4000, 3970, 3975, 3990, -500, 250);
    steps(&b, &m, 1);
    CHECK(b.bal_mask == 0x00);

    /* Not below the top-of-charge window */
    m = meas(3700, 3650, 3660, 3670, 0, 250);
    steps(&b, &m, 1);
    CHECK(b.bal_mask == 0x00);
}

static void test_frame(void)
{
    bms_t b;
    char buf[96];
    bms_meas_t m = meas(3701, 3702, 3703, 3704, -1234, 251);
    bms_init(&b, &m);
    b.soc = 42.36f;

    int n = bms_format_frame(&b, &m, 123456, buf, sizeof buf);
    CHECK(n > 0);
    CHECK(strncmp(buf, "$BMS,123456,3701,3702,3703,3704,-1234,251,424,0,00,0*", 53) == 0);

    unsigned cs = 0, got = 0;
    char *star = strchr(buf, '*');
    for (char *p = buf + 1; p < star; p++) { cs ^= (unsigned char)*p; }
    sscanf(star + 1, "%2X", &got);
    CHECK(cs == got);
    CHECK(buf[n - 2] == '\r' && buf[n - 1] == '\n');
}

int main(void)
{
    test_ocv();
    test_coulomb_counting();
    test_ocv_correction_after_rest();
    test_overvoltage();
    test_undervoltage();
    test_overcurrent_retry();
    test_temperature();
    test_state_hysteresis();
    test_balancing();
    test_frame();

    if (fails == 0) {
        printf("all tests passed\n");
        return 0;
    }
    printf("%d failure(s)\n", fails);
    return 1;
}
