/*
 * TM4C123G hardware layer.
 *
 *  PE3 AIN0  tap 1 (cell 1 +)        divider, see k_tap_gain
 *  PE2 AIN1  tap 2 (cell 2 +)
 *  PE1 AIN2  tap 3 (cell 3 +)
 *  PE0 AIN3  tap 4 (pack +)
 *  PE5 AIN8  current amp (5 mohm shunt, gain 50, 1.65 V ref -> 0.25 V/A)
 *  PE4 AIN9  10k NTC to ground, 10k pull-up to 3.3 V
 *  PB2       charge FET enable
 *  PB3       discharge FET enable
 *  PA4..PA7  bleed FETs, cells 1..4
 *  PA0/PA1   UART0 -> ICDI virtual COM port
 */
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "inc/hw_memmap.h"
#include "inc/hw_ints.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/adc.h"
#include "driverlib/uart.h"
#include "driverlib/systick.h"
#include "driverlib/interrupt.h"
#include "bms_config.h"
#include "hal.h"

#define ADC_MV(raw)        ((float)(raw) * 3300.0f / 4095.0f)

/* Divider ratios per tap (Vin / Vadc), trimmed against a DMM */
static const float k_tap_gain[NCELLS] = { 2.000f, 3.000f, 4.300f, 6.000f };

#define CUR_MV_PER_A       250.0f
#define NTC_R25            10000.0f
#define NTC_BETA           3950.0f
#define NTC_PULLUP         10000.0f

static volatile uint32_t g_ms;
static float s_cur_zero_mV = 1650.0f;

void SysTick_Handler(void)
{
    g_ms++;
}

uint32_t hal_millis(void)
{
    return g_ms;
}

void hal_delay_ms(uint32_t ms)
{
    uint32_t start = g_ms;
    while ((g_ms - start) < ms) { }
}

static void periph_on(uint32_t p)
{
    SysCtlPeripheralEnable(p);
    while (!SysCtlPeripheralReady(p)) { }
}

void hal_init(void)
{
    SysCtlClockSet(SYSCTL_SYSDIV_5 | SYSCTL_USE_PLL | SYSCTL_XTAL_16MHZ | SYSCTL_OSC_MAIN);

    periph_on(SYSCTL_PERIPH_GPIOA);
    periph_on(SYSCTL_PERIPH_GPIOB);
    periph_on(SYSCTL_PERIPH_GPIOE);
    periph_on(SYSCTL_PERIPH_ADC0);
    periph_on(SYSCTL_PERIPH_UART0);

    /* FETs off first */
    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, GPIO_PIN_2 | GPIO_PIN_3);
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_2 | GPIO_PIN_3, 0);
    GPIOPinTypeGPIOOutput(GPIO_PORTA_BASE, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);
    GPIOPinWrite(GPIO_PORTA_BASE, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7, 0);

    /* ADC: one sequence for all six channels */
    GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 |
                                    GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5);
    ADCHardwareOversampleConfigure(ADC0_BASE, 16);
    ADCSequenceConfigure(ADC0_BASE, 0, ADC_TRIGGER_PROCESSOR, 0);
    ADCSequenceStepConfigure(ADC0_BASE, 0, 0, ADC_CTL_CH0);
    ADCSequenceStepConfigure(ADC0_BASE, 0, 1, ADC_CTL_CH1);
    ADCSequenceStepConfigure(ADC0_BASE, 0, 2, ADC_CTL_CH2);
    ADCSequenceStepConfigure(ADC0_BASE, 0, 3, ADC_CTL_CH3);
    ADCSequenceStepConfigure(ADC0_BASE, 0, 4, ADC_CTL_CH8);
    ADCSequenceStepConfigure(ADC0_BASE, 0, 5, ADC_CTL_CH9 | ADC_CTL_IE | ADC_CTL_END);
    ADCSequenceEnable(ADC0_BASE, 0);
    ADCIntClear(ADC0_BASE, 0);

    /* UART0, 115200 8N1 */
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTConfigSetExpClk(UART0_BASE, SysCtlClockGet(), UART_BAUD,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);

    /* 1 ms tick */
    SysTickPeriodSet(SysCtlClockGet() / 1000u);
    SysTickIntEnable();
    SysTickEnable();
    IntMasterEnable();
}

static void adc_read_all(uint32_t raw[6])
{
    ADCProcessorTrigger(ADC0_BASE, 0);
    while (!ADCIntStatus(ADC0_BASE, 0, false)) { }
    ADCIntClear(ADC0_BASE, 0);
    ADCSequenceDataGet(ADC0_BASE, 0, raw);
}

void hal_current_autozero(void)
{
    uint32_t raw[8];
    float sum = 0.0f;

    for (int k = 0; k < 16; k++) {
        adc_read_all(raw);
        sum += ADC_MV(raw[4]);
        hal_delay_ms(1);
    }
    s_cur_zero_mV = sum / 16.0f;
}

static int16_t ntc_temp_dC(float v_mV)
{
    float r, t_k;

    if (v_mV < 1.0f)    { v_mV = 1.0f; }
    if (v_mV > 3299.0f) { v_mV = 3299.0f; }

    r   = NTC_PULLUP * v_mV / (3300.0f - v_mV);
    t_k = 1.0f / (1.0f / 298.15f + logf(r / NTC_R25) / NTC_BETA);
    return (int16_t)((t_k - 273.15f) * 10.0f);
}

void hal_measure(bms_meas_t *m)
{
    uint32_t raw[8];
    float tap[NCELLS];
    float prev = 0.0f;

    adc_read_all(raw);

    /* Cell n = tap n - tap n-1 */
    for (int n = 0; n < NCELLS; n++) {
        tap[n] = ADC_MV(raw[n]) * k_tap_gain[n];
        m->cell_mV[n] = (tap[n] > prev) ? (uint16_t)(tap[n] - prev + 0.5f) : 0u;
        prev = tap[n];
    }

    m->current_mA = (int32_t)((ADC_MV(raw[4]) - s_cur_zero_mV) * 1000.0f / CUR_MV_PER_A);
    m->temp_dC    = ntc_temp_dC(ADC_MV(raw[5]));
}

void hal_set_fets(bool chg, bool dsg)
{
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_2 | GPIO_PIN_3,
                 (chg ? GPIO_PIN_2 : 0) | (dsg ? GPIO_PIN_3 : 0));
}

void hal_set_balance(uint8_t mask)
{
    /* cell 1..4 -> PA4..PA7 */
    GPIOPinWrite(GPIO_PORTA_BASE, GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7,
                 (uint8_t)((mask & 0x0Fu) << 4));
}

void hal_uart_write(const char *s)
{
    while (*s) {
        UARTCharPut(UART0_BASE, *s++);
    }
}
