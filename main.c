
#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/pwm.h"
#include "driverlib/adc.h"

#define PWM_FREQUENCY  20000
#define ADC_MAX        4095
#define ADC_CENTER     2048
#define DEAD_ZONE      100

#define MOTOR_PINS     (GPIO_PIN_6 | GPIO_PIN_7)
#define PWM_OUTPUTS    (PWM_OUT_2_BIT | PWM_OUT_3_BIT)

static uint32_t pwmPeriod;

/* Enable peripheral and wait until ready */
static void enable_peripheral(uint32_t peripheral)
{
    SysCtlPeripheralEnable(peripheral);

    while (!SysCtlPeripheralReady(peripheral))
    {
    }
}

/* Initialize potentiometer ADC: PE3 / AIN0 */
static void init_adc(void)
{
    enable_peripheral(SYSCTL_PERIPH_GPIOE);
    enable_peripheral(SYSCTL_PERIPH_ADC0);

    GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_3);

    ADCSequenceDisable(ADC0_BASE, 3);

    ADCSequenceConfigure(ADC0_BASE, 3,
                         ADC_TRIGGER_PROCESSOR, 0);

    ADCSequenceStepConfigure(ADC0_BASE, 3, 0,
                             ADC_CTL_CH0 |
                             ADC_CTL_IE |
                             ADC_CTL_END);

    ADCSequenceEnable(ADC0_BASE, 3);
    ADCIntClear(ADC0_BASE, 3);
}

/* Read the 12-bit ADC value */
static uint32_t read_adc(void)
{
    uint32_t value;

    ADCIntClear(ADC0_BASE, 3);
    ADCProcessorTrigger(ADC0_BASE, 3);

    while (!ADCIntStatus(ADC0_BASE, 3, false))
    {
    }

    ADCSequenceDataGet(ADC0_BASE, 3, &value);
    ADCIntClear(ADC0_BASE, 3);

    return value;
}

/* Initialize PWM on PA6 and PA7 */
static void init_pwm(void)
{
    enable_peripheral(SYSCTL_PERIPH_GPIOA);
    enable_peripheral(SYSCTL_PERIPH_PWM1);

    /* Initially hold both motor inputs LOW */
    GPIOPinTypeGPIOOutput(GPIO_PORTA_BASE, MOTOR_PINS);
    GPIOPinWrite(GPIO_PORTA_BASE, MOTOR_PINS, 0);

    /* PWM clock = 40 MHz / 1 */
    SysCtlPWMClockSet(SYSCTL_PWMDIV_1);

    pwmPeriod = SysCtlClockGet() / PWM_FREQUENCY;

    PWMGenConfigure(PWM1_BASE, PWM_GEN_1,
                    PWM_GEN_MODE_DOWN |
                    PWM_GEN_MODE_NO_SYNC);

    PWMGenPeriodSet(PWM1_BASE, PWM_GEN_1,
                    pwmPeriod);

    /* Valid initial pulse widths */
    PWMPulseWidthSet(PWM1_BASE, PWM_OUT_2, 1);
    PWMPulseWidthSet(PWM1_BASE, PWM_OUT_3, 1);

    /* Disable both outputs before connecting pins */
    PWMOutputState(PWM1_BASE, PWM_OUTPUTS, false);

    GPIOPinConfigure(GPIO_PA6_M1PWM2);
    GPIOPinConfigure(GPIO_PA7_M1PWM3);

    GPIOPinTypePWM(GPIO_PORTA_BASE, MOTOR_PINS);

    PWMGenEnable(PWM1_BASE, PWM_GEN_1);
}

/* Stop motor: IN1 = 0, IN2 = 0 */
static void motor_stop(void)
{
    PWMOutputState(PWM1_BASE, PWM_OUTPUTS, false);
}

/* Signed motor command: -1000 to +1000 */
static void motor_set(int32_t command)
{
    static int32_t lastDirection = 0;
    int32_t direction;
    uint32_t magnitude;
    uint32_t pulse;

    if (command > 1000)
        command = 1000;

    if (command < -1000)
        command = -1000;

    if (command == 0)
    {
        motor_stop();
        return;
    }

    direction = (command > 0) ? 1 : -1;

    /* Coast briefly before reversing direction */
    if (lastDirection != 0 &&
        direction != lastDirection)
    {
        motor_stop();

        /* Approximately 200 ms */
        SysCtlDelay(SysCtlClockGet() / 15);
    }

    magnitude = (command > 0) ?
                command : -command;

    pulse = (pwmPeriod * magnitude) / 1000;

    /* Avoid invalid zero or full-period widths */
    if (pulse == 0)
        pulse = 1;

    if (pulse >= pwmPeriod)
        pulse = pwmPeriod - 1;

    if (direction > 0)
    {
        /* Forward: PA6 = PWM, PA7 = LOW */
        PWMOutputState(PWM1_BASE,
                       PWM_OUT_3_BIT, false);

        PWMPulseWidthSet(PWM1_BASE,
                         PWM_OUT_2, pulse);

        PWMOutputState(PWM1_BASE,
                       PWM_OUT_2_BIT, true);
    }
    else
    {
        /* Reverse: PA6 = LOW, PA7 = PWM */
        PWMOutputState(PWM1_BASE,
                       PWM_OUT_2_BIT, false);

        PWMPulseWidthSet(PWM1_BASE,
                         PWM_OUT_3, pulse);

        PWMOutputState(PWM1_BASE,
                       PWM_OUT_3_BIT, true);
    }

    lastDirection = direction;
}

/* Convert ADC reading to signed motor command */
static int32_t adc_to_command(uint32_t adc)
{
    int32_t value = (int32_t)adc;

    if (value > ADC_CENTER + DEAD_ZONE)
    {
        return (value - ADC_CENTER - DEAD_ZONE)
               * 1000 /
               (ADC_MAX - ADC_CENTER - DEAD_ZONE);
    }

    if (value < ADC_CENTER - DEAD_ZONE)
    {
        return -(ADC_CENTER - DEAD_ZONE - value)
                * 1000 /
                (ADC_CENTER - DEAD_ZONE);
    }

    return 0;
}

int main(void)
{
    uint32_t adcValue;
    int32_t motorCommand;

    /* Configure system clock to 40 MHz */
    SysCtlClockSet(SYSCTL_SYSDIV_5 |
                   SYSCTL_USE_PLL |
                   SYSCTL_OSC_MAIN |
                   SYSCTL_XTAL_16MHZ);

    init_pwm();
    init_adc();

    motor_stop();

    /* Safety: wait until potentiometer is centered */
    do
    {
        adcValue = read_adc();
        motorCommand = adc_to_command(adcValue);

    } while (motorCommand != 0);

    while (1)
    {
        adcValue = read_adc();

        motorCommand = adc_to_command(adcValue);

        motor_set(motorCommand);

        /* Approximately 10 ms between readings */
        SysCtlDelay(SysCtlClockGet() / 300);
    }
}
