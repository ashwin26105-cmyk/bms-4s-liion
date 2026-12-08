#ifndef BMS_CONFIG_H
#define BMS_CONFIG_H

#define NCELLS              4

/* Cell: NMC 18650 */
#define CELL_CAPACITY_MAH   2500.0f

/* Protection thresholds, with hysteresis (set / clear) */
#define OV_SET_MV           4250u
#define OV_CLR_MV           4100u
#define UV_SET_MV           2800u
#define UV_CLR_MV           3000u
#define OT_SET_DC           600     /* 0.1 degC */
#define OT_CLR_DC           500
#define UT_CHG_SET_DC       0       /* no charging below 0 degC */
#define UT_CHG_CLR_DC       50
#define OC_SET_MA           6000    /* either direction */
#define OC_RETRY_MS         5000u
#define FAULT_DEBOUNCE      3u      /* samples (100 ms each) */

/* State detection, with hysteresis */
#define I_ACTIVE_ENTER_MA   100
#define I_ACTIVE_EXIT_MA    50

/* Passive balancing */
#define BAL_MIN_CELL_MV     3900u   /* only balance near the top */
#define BAL_START_DELTA_MV  20u
#define BAL_STOP_DELTA_MV   5u
#define BAL_MAX_TEMP_DC     450

/* SoC */
#define REST_CURRENT_MA     20
#define REST_TIME_MS        (30u * 60u * 1000u)   /* OCV correction after 30 min rest */
#define FULL_CELL_MV        4180u
#define FULL_TAPER_MA       125                   /* C/20 */

/* Timing */
#define SAMPLE_PERIOD_MS    100u
#define BAL_SETTLE_MS       2u      /* bleed off before measuring */
#define TELEMETRY_PERIOD_MS 1000u
#define UART_BAUD           115200u

#endif
