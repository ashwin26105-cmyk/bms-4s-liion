/*
 * 4S Li-ion BMS, TM4C123GH6PM.
 *
 * Every 100 ms: switch the bleed resistors off, let the taps settle,
 * measure, run the BMS logic, then apply FETs and balancing.
 * Telemetry goes out on UART0 once a second.
 */
#include <stdint.h>
#include <stdbool.h>
#include "bms_config.h"
#include "bms_logic.h"
#include "hal.h"

int main(void)
{
    bms_t      bms;
    bms_meas_t meas;
    char       line[96];
    uint32_t   next_sample;
    uint32_t   next_tx;

    hal_init();

    /* FETs are still off, so no current flows: zero the current amp */
    hal_current_autozero();
    hal_measure(&meas);
    bms_init(&bms, &meas);

    next_sample = hal_millis();
    next_tx     = next_sample;

    for (;;) {
        if ((int32_t)(hal_millis() - next_sample) >= 0) {
            next_sample += SAMPLE_PERIOD_MS;

            /* Bleed current would pull the tap voltages, so stop it while measuring */
            hal_set_balance(0);
            hal_delay_ms(BAL_SETTLE_MS);
            hal_measure(&meas);

            bms_step(&bms, &meas, SAMPLE_PERIOD_MS);

            hal_set_fets(bms.chg_fet, bms.dsg_fet);
            hal_set_balance(bms.bal_mask);
        }

        if ((int32_t)(hal_millis() - next_tx) >= 0) {
            next_tx += TELEMETRY_PERIOD_MS;
            if (bms_format_frame(&bms, &meas, hal_millis(), line, sizeof line) > 0) {
                hal_uart_write(line);
            }
        }
    }
}
