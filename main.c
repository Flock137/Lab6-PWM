
/* ============================================================
 * ELEC4020 / ELEC5200 - Lab 6: Pulse Width Modulation
 *
 * Microcontroller: TM4C123GH6PM (Tiva C LaunchPad)
 * Motor driver:    DRV8833
 * Potentiometer:   10 kOhm
 * Motor supply:    Maximum 6 V
 *
 * FEATURES:
 *   - Bidirectional motor speed control
 *   - Potentiometer / UART control modes
 *   - SW1 (PF4) toggles control mode
 *   - Quadrature encoder speed measurement (X2)
 *   - Signed RPM on 3-digit 7-segment display
 *   - Periodic UART speed transmission
 *   - Non-blocking motor direction reversal
 *
 * PIN ASSIGNMENTS:
 *   Potentiometer : PE3 (AIN0)
 *   Motor IN1     : PA6 (M1PWM2)
 *   Motor IN2     : PA7 (M1PWM3)
 *   Encoder H1    : PD6
 *   Encoder H2    : PD7
 *   Switch SW1    : PF4
 *   UART RX       : PA0
 *   UART TX       : PA1
 *
 *   Segment A     : PC4
 *   Segment B     : PC6
 *   Segment C     : PE2
 *   Segment D     : PD3
 *   Segment E     : PD2
 *   Segment F     : PC5
 *   Segment G     : PC7
 *   Segment DP    : PE1
 *
 *   Digit 1       : PA2
 *   Digit 2       : PA3
 *   Digit 3       : PA4
 *
 * TIMERS:
 *   Timer0A : 2 ms   - Display multiplexing
 *   Timer1A : 10 ms  - Motor control and switch debounce
 *   Timer2A : 100 ms - Encoder speed measurement
 *
 * UART:
 *   115200 baud, 8 data bits, no parity, 1 stop bit
 *   Send signed duty-cycle percentage followed by Enter.
 *   Examples: 50, -50, 100, -100, 0
 *
 * NOTES:
 *   UART commands specify PWM duty cycle, not target RPM.
 *   Display and UART report actual measured RPM.
 *   Assumes 3 encoder pulses per motor shaft revolution,
 *   90:1 gearbox and X2 decoding.
 *   Verify encoder direction and counts on physical hardware.
 *   Firmware has not been compiled or hardware-tested.
 * ============================================================ */

#include <stdint.h>
#include <stdbool.h>

#include "inc/tm4c123gh6pm.h"
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_gpio.h"
#include "inc/hw_ints.h"

#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/pwm.h"
#include "driverlib/adc.h"
#include "driverlib/timer.h"
#include "driverlib/interrupt.h"
#include "driverlib/uart.h"

/* ============================================================
 * 1. CONSTANTS AND CONFIGURATION
 * ============================================================ */

#define SYSTEM_CLOCK        40000000UL
#define PWM_FREQUENCY       20000UL
#define UART_BAUD_RATE      115200UL

/* Potentiometer configuration */
#define ADC_MAX             4095
#define ADC_CENTER          2048
// Adjust this value so the knob is more "sensitive"
// As the name suggest, 
//  it's the potentialmeter zone where it's not very responsive
#define ADC_DEAD_ZONE       25       

// Voltage level (V)
#define MOTOR_SUPPLY_MV    6000
// Adjust this value so the knob is more "sensitive"
// This is min value where the potentiometer "zero" would start from
#define MOTOR_MIN_MV       3000

/* Motor configuration */
#define MOTOR_PINS          (GPIO_PIN_6 | GPIO_PIN_7)
#define MOTOR_PWM_BITS      (PWM_OUT_2_BIT | PWM_OUT_3_BIT)
#define COMMAND_MAX         1000
#define REVERSAL_TICKS      20      /* 20 x 10 ms = 200 ms */

/* Encoder configuration */
#define ENCODER_A           GPIO_PIN_6
#define ENCODER_B           GPIO_PIN_7
#define ENCODER_MASK        (ENCODER_A | ENCODER_B)

#define ENCODER_PPR         3
#define GEAR_RATIO          90
#define ENCODER_MULTIPLIER  2

#define COUNTS_PER_REV      (ENCODER_PPR * GEAR_RATIO * \
                             ENCODER_MULTIPLIER)

/* Change to -1 if measured direction is reversed */
#define ENCODER_SIGN        1

/* Switch configuration */
#define SW1_PIN             GPIO_PIN_4
#define DEBOUNCE_TICKS      3       /* 30 ms */

/* Display configuration */
#define SEG_PORTC_MASK      (GPIO_PIN_4 | GPIO_PIN_5 | \
                             GPIO_PIN_6 | GPIO_PIN_7)

#define SEG_PORTD_MASK      (GPIO_PIN_2 | GPIO_PIN_3)
#define SEG_PORTE_MASK      (GPIO_PIN_1 | GPIO_PIN_2)

#define DIGIT_MASK          (GPIO_PIN_2 | GPIO_PIN_3 | \
                             GPIO_PIN_4)

#define PAT_BLANK           0x00
#define PAT_MINUS           0x40

/* Timer periods */
#define DISPLAY_PERIOD_MS   2
#define CONTROL_PERIOD_MS   10
#define SPEED_PERIOD_MS     100

/* UART telemetry every 5 x 100 ms = 500 ms */
#define UART_REPORT_TICKS   5

/* UART receive buffer */
#define UART_BUFFER_SIZE    32



/* ============================================================
 * 2. GLOBAL VARIABLES
 * ============================================================ */

typedef enum
{
    MODE_POTENTIOMETER = 0,
    MODE_UART = 1

} ControlMode;

static volatile ControlMode controlMode = MODE_POTENTIOMETER;

/* UART initial motor command = 0% */
static volatile int32_t uartCommand = 0;

/* Current motor command: -1000 to +1000 */
static volatile int32_t motorCommand = 0;

/* Latest ADC reading */
static volatile uint32_t adcValue = ADC_CENTER;

/* Signed encoder pulse counter */
static volatile int32_t encoderCount = 0;

/* Measured motor speed */
static volatile int32_t measuredRPM = 0;
static volatile int32_t measuredRPM10 = 0;

/* Speed averaging buffer: five 100 ms measurements */
static int32_t speedSamples[5] = {0, 0, 0, 0, 0};
static uint8_t speedIndex = 0;
static int32_t speedSum = 0;

/* PWM period */
static uint32_t pwmPeriod = 0;

/* Startup / mode-change safety */
static bool potArmed = false;

/* Motor direction reversal state */
static int32_t lastDirection = 0;
static uint32_t coastTicks = REVERSAL_TICKS;

/* UART transmission flag */
static volatile bool uartReportFlag = false;

/* UART receive buffer */
static char uartBuffer[UART_BUFFER_SIZE];
static uint32_t uartIndex = 0;
static bool uartOverflow = false;

/* Display buffer */
static volatile uint8_t displayBuffer[3] =
{
    PAT_BLANK, PAT_BLANK, 0x3F
};

static uint8_t displayIndex = 0;

/* Common-cathode segment patterns
 * Bit order: DP G F E D C B A
 */
static const uint8_t SEG_TABLE[10] =
{
    0x3F,   /* 0 */
    0x06,   /* 1 */
    0x5B,   /* 2 */
    0x4F,   /* 3 */
    0x66,   /* 4 */
    0x6D,   /* 5 */
    0x7D,   /* 6 */
    0x07,   /* 7 */
    0x7F,   /* 8 */
    0x6F    /* 9 */
};

/* ============================================================
 * 3. FUNCTION PROTOTYPES
 * ============================================================ */

static void enable_peripheral(uint32_t peripheral);

static void init_gpio(void);
static void init_adc(void);
static void init_pwm(void);
static void init_encoder(void);
static void init_uart(void);
static void init_timers(void);

static uint32_t read_adc(void);
static int32_t adc_to_command(uint32_t adc);

static void motor_stop(void);
static void motor_set(int32_t command);

static void write_segments(uint8_t pattern);
static void digit_select(uint8_t digit);
static void display_number(int32_t number);

static void process_switch(void);

static void uart_send_string(const char *str);
static void uart_send_integer(int32_t value);
static void uart_process_command(void);
static void uart_receive(void);
static void uart_report(void);

void GPIOPortD_Handler(void);
void Timer0A_Handler(void);
void Timer1A_Handler(void);
void Timer2A_Handler(void);

/* ============================================================
 * 4. PERIPHERAL ENABLE
 * ============================================================ */

static void enable_peripheral(uint32_t peripheral)
{
    SysCtlPeripheralEnable(peripheral);

    while (!SysCtlPeripheralReady(peripheral))
    {
    }
}

/* ============================================================
 * 5. GPIO INITIALIZATION
 * ============================================================ */

static void init_gpio(void)
{
    enable_peripheral(SYSCTL_PERIPH_GPIOA);
    enable_peripheral(SYSCTL_PERIPH_GPIOC);
    enable_peripheral(SYSCTL_PERIPH_GPIOD);
    enable_peripheral(SYSCTL_PERIPH_GPIOE);
    enable_peripheral(SYSCTL_PERIPH_GPIOF);

    /* Motor inputs initially LOW */
    GPIOPinTypeGPIOOutput(GPIO_PORTA_BASE, MOTOR_PINS);
    GPIOPinWrite(GPIO_PORTA_BASE, MOTOR_PINS, 0);

    /* Display digit outputs */
    GPIOPinTypeGPIOOutput(GPIO_PORTA_BASE, DIGIT_MASK);

    /* Display segment outputs */
    GPIOPinTypeGPIOOutput(GPIO_PORTC_BASE, SEG_PORTC_MASK);
    GPIOPinTypeGPIOOutput(GPIO_PORTD_BASE, SEG_PORTD_MASK);
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, SEG_PORTE_MASK);

    /* Initially disable all digits and segments */
    GPIOPinWrite(GPIO_PORTA_BASE, DIGIT_MASK, 0);
    GPIOPinWrite(GPIO_PORTC_BASE, SEG_PORTC_MASK, 0);
    GPIOPinWrite(GPIO_PORTD_BASE, SEG_PORTD_MASK, 0);
    GPIOPinWrite(GPIO_PORTE_BASE, SEG_PORTE_MASK, 0);

    /* SW1: PF4, active LOW */
    GPIOPinTypeGPIOInput(GPIO_PORTF_BASE, SW1_PIN);

    GPIOPadConfigSet(GPIO_PORTF_BASE,
                     SW1_PIN,
                     GPIO_STRENGTH_2MA,
                     GPIO_PIN_TYPE_STD_WPU);
}

/* ============================================================
 * 6. ADC INITIALIZATION
 *
 * ADC0, Sample Sequencer 3
 * PE3 = AIN0
 * 12-bit resolution: 0 to 4095
 * ============================================================ */

static void init_adc(void)
{
    enable_peripheral(SYSCTL_PERIPH_ADC0);

    GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_3);

    ADCSequenceDisable(ADC0_BASE, 3);

    ADCSequenceConfigure(ADC0_BASE,
                         3,
                         ADC_TRIGGER_PROCESSOR,
                         0);

    ADCSequenceStepConfigure(ADC0_BASE,
                             3,
                             0,
                             ADC_CTL_CH0 |
                             ADC_CTL_IE |
                             ADC_CTL_END);

    /* Hardware averaging reduces potentiometer noise */
    ADCHardwareOversampleConfigure(ADC0_BASE, 16);

    ADCSequenceEnable(ADC0_BASE, 3);
    ADCIntClear(ADC0_BASE, 3);
}

/* ============================================================
 * 7. READ POTENTIOMETER
 * ============================================================ */

static uint32_t read_adc(void)
{
    uint32_t value;
    uint32_t timeout = 10000;

    ADCIntClear(ADC0_BASE, 3);
    ADCProcessorTrigger(ADC0_BASE, 3);

    while (!ADCIntStatus(ADC0_BASE, 3, false))
    {
        if (--timeout == 0)
        {
            /* ADC failure: disarm potentiometer and stop */
            potArmed = false;
            return ADC_CENTER;
        }
    }

    ADCSequenceDataGet(ADC0_BASE, 3, &value);
    ADCIntClear(ADC0_BASE, 3);

    return value;
}

/* ============================================================
 * 8. ADC TO SIGNED MOTOR COMMAND
 *
 * ADC = 0       -> -1000
 * ADC = 2048    ->     0
 * ADC = 4095    -> +1000
 *
 * Old Dead zone: 1948 to 2148
 * New Dead Zone: 
 * ============================================================ */

static int32_t adc_to_command(uint32_t adc)
{
    int32_t value = (int32_t)adc;

    if (value > ADC_CENTER + ADC_DEAD_ZONE)
    {
        return (value - ADC_CENTER - ADC_DEAD_ZONE)
               * COMMAND_MAX
               / (ADC_MAX - ADC_CENTER - ADC_DEAD_ZONE);
    }

    if (value < ADC_CENTER - ADC_DEAD_ZONE)
    {
        return -(ADC_CENTER - ADC_DEAD_ZONE - value)
                * COMMAND_MAX
                / (ADC_CENTER - ADC_DEAD_ZONE);
    }

    return 0;
}

/* ============================================================
 * 9. PWM INITIALIZATION
 *
 * PWM module 1, Generator 1
 *
 * PA6 = M1PWM2
 * PA7 = M1PWM3
 *
 * PWM clock = 40 MHz
 * PWM frequency = 20 kHz
 * PWM period = 2000 clock ticks
 * ============================================================ */

static void init_pwm(void)
{
    enable_peripheral(SYSCTL_PERIPH_PWM1);

    SysCtlPWMClockSet(SYSCTL_PWMDIV_1);

    pwmPeriod = SysCtlClockGet() / PWM_FREQUENCY;

    PWMGenConfigure(PWM1_BASE,
                    PWM_GEN_1,
                    PWM_GEN_MODE_DOWN |
                    PWM_GEN_MODE_NO_SYNC);

    PWMGenPeriodSet(PWM1_BASE,
                    PWM_GEN_1,
                    pwmPeriod);

    PWMPulseWidthSet(PWM1_BASE, PWM_OUT_2, 1);
    PWMPulseWidthSet(PWM1_BASE, PWM_OUT_3, 1);

    /* Disable both PWM outputs */
    PWMOutputState(PWM1_BASE, MOTOR_PWM_BITS, false);

    GPIOPinConfigure(GPIO_PA6_M1PWM2);
    GPIOPinConfigure(GPIO_PA7_M1PWM3);

    GPIOPinTypePWM(GPIO_PORTA_BASE, MOTOR_PINS);

    PWMGenEnable(PWM1_BASE, PWM_GEN_1);
}

/* ============================================================
 * 10. MOTOR STOP
 *
 * DRV8833:
 * IN1 = LOW
 * IN2 = LOW
 *
 * Motor coasts to a stop.
 * ============================================================ */

static void motor_stop(void)
{
    PWMOutputState(PWM1_BASE,
                   MOTOR_PWM_BITS,
                   false);

    motorCommand = 0;
}

/* ============================================================
 * 11. BIDIRECTIONAL MOTOR CONTROL
 *
 * Positive command:
 *   PA6 = PWM, PA7 = LOW
 *
 * Negative command:
 *   PA6 = LOW, PA7 = PWM
 *
 * Zero command:
 *   PA6 = LOW, PA7 = LOW
 *
 * Called every 10 ms.
 * Non-blocking 200 ms coast before direction reversal.
 * ============================================================ */

static void motor_set(int32_t command)
{
    int32_t direction;
    uint32_t magnitude;
    uint32_t pulseWidth;

    /* Clamp command */
    if (command > COMMAND_MAX)
    {
        command = COMMAND_MAX;
    }

    if (command < -COMMAND_MAX)
    {
        command = -COMMAND_MAX;
    }

    /* Stop command */
    if (command == 0)
    {
        motor_stop();

        if (coastTicks < REVERSAL_TICKS)
        {
            coastTicks++;
        }

        return;
    }

    direction = (command > 0) ? 1 : -1;

    /* Wait before reversing direction */
    if ((lastDirection != 0) &&
        (direction != lastDirection) &&
        (coastTicks < REVERSAL_TICKS))
    {
        motor_stop();
        coastTicks++;
        return;
    }

    magnitude = (command > 0) ?
                (uint32_t)command :
                (uint32_t)(-command);

    uint32_t minPulse;

    minPulse = (pwmPeriod * MOTOR_MIN_MV) / MOTOR_SUPPLY_MV;

    pulseWidth = minPulse +
             ((pwmPeriod - minPulse) * magnitude)
             / COMMAND_MAX;

    /* Keep pulse width within valid hardware limits */
    if (pulseWidth == 0)
    {
        pulseWidth = 1;
    }

    if (pulseWidth >= pwmPeriod)
    {
        pulseWidth = pwmPeriod - 1;
    }

    if (direction > 0)
    {
        /* Forward */
        PWMOutputState(PWM1_BASE,
                       PWM_OUT_3_BIT,
                       false);

        PWMPulseWidthSet(PWM1_BASE,
                         PWM_OUT_2,
                         pulseWidth);

        PWMOutputState(PWM1_BASE,
                       PWM_OUT_2_BIT,
                       true);
    }
    else
    {
        /* Reverse */
        PWMOutputState(PWM1_BASE,
                       PWM_OUT_2_BIT,
                       false);

        PWMPulseWidthSet(PWM1_BASE,
                         PWM_OUT_3,
                         pulseWidth);

        PWMOutputState(PWM1_BASE,
                       PWM_OUT_3_BIT,
                       true);
    }

    lastDirection = direction;
    coastTicks = 0;
    motorCommand = command;
}

/* ============================================================
 * 12. ENCODER INITIALIZATION
 *
 * PD6 = Channel A / H1
 * PD7 = Channel B / H2
 *
 * X2 decoding:
 * Interrupt on both edges of channel A.
 * Read channel B to determine direction.
 * ============================================================ */

static void init_encoder(void)
{
    /* Unlock PD7 */
    HWREG(GPIO_PORTD_BASE + GPIO_O_LOCK) = GPIO_LOCK_KEY;

    HWREG(GPIO_PORTD_BASE + GPIO_O_CR) |= GPIO_PIN_7;

    HWREG(GPIO_PORTD_BASE + GPIO_O_LOCK) = 0;

    GPIOPinTypeGPIOInput(GPIO_PORTD_BASE, ENCODER_MASK);

    GPIOPadConfigSet(GPIO_PORTD_BASE,
                     ENCODER_MASK,
                     GPIO_STRENGTH_2MA,
                     GPIO_PIN_TYPE_STD_WPU);

    GPIOIntDisable(GPIO_PORTD_BASE, ENCODER_MASK);

    GPIOIntClear(GPIO_PORTD_BASE, ENCODER_MASK);

    GPIOIntTypeSet(GPIO_PORTD_BASE,
                   ENCODER_A,
                   GPIO_BOTH_EDGES);

    /* Dynamically register interrupt handler */
    GPIOIntRegister(GPIO_PORTD_BASE,
                    GPIOPortD_Handler);

    /* Encoder has highest interrupt priority */
    IntPrioritySet(INT_GPIOD, 0x00);

    GPIOIntEnable(GPIO_PORTD_BASE, ENCODER_A);

    IntEnable(INT_GPIOD);
}

/* ============================================================
 * 13. ENCODER INTERRUPT HANDLER
 * ============================================================ */

void GPIOPortD_Handler(void)
{
    uint32_t status;
    uint32_t pins;
    bool channelA;
    bool channelB;

    status = GPIOIntStatus(GPIO_PORTD_BASE, true);

    GPIOIntClear(GPIO_PORTD_BASE, status);

    if (status & ENCODER_A)
    {
        pins = GPIOPinRead(GPIO_PORTD_BASE, ENCODER_MASK);

        channelA = (pins & ENCODER_A) != 0;
        channelB = (pins & ENCODER_B) != 0;

        /* Quadrature direction detection */
        if (channelA != channelB)
        {
            encoderCount += ENCODER_SIGN;
        }
        else
        {
            encoderCount -= ENCODER_SIGN;
        }
    }
}

/* ============================================================
 * 14. WRITE 7-SEGMENT PATTERN
 *
 * Common cathode: HIGH = segment ON
 *
 * A  -> PC4
 * B  -> PC6
 * C  -> PE2
 * D  -> PD3
 * E  -> PD2
 * F  -> PC5
 * G  -> PC7
 * DP -> PE1
 * ============================================================ */

static void write_segments(uint8_t pattern)
{
    GPIOPinWrite(GPIO_PORTC_BASE,
                 SEG_PORTC_MASK,

                 ((pattern & 0x01) << 4) |
                 ((pattern & 0x02) << 5) |
                 ((pattern & 0x20) << 0) |
                 ((pattern & 0x40) << 1));

    GPIOPinWrite(GPIO_PORTD_BASE,
                 SEG_PORTD_MASK,

                 ((pattern & 0x08) << 0) |
                 ((pattern & 0x10) >> 2));

    GPIOPinWrite(GPIO_PORTE_BASE,
                 SEG_PORTE_MASK,

                 ((pattern & 0x04) << 0) |
                 ((pattern & 0x80) >> 6));
}

/* ============================================================
 * 15. DIGIT SELECTION
 *
 * Only one digit may be enabled at a time.
 * ============================================================ */

static void digit_select(uint8_t digit)
{
    uint8_t bits = 0;

    switch (digit)
    {
        case 1:
            bits = GPIO_PIN_2;
            break;

        case 2:
            bits = GPIO_PIN_3;
            break;

        case 3:
            bits = GPIO_PIN_4;
            break;

        default:
            bits = 0;
            break;
    }

    GPIOPinWrite(GPIO_PORTA_BASE,
                 DIGIT_MASK,
                 bits);
}

/* ============================================================
 * 16. SIGNED NUMBER DISPLAY
 *
 * Display range: -99 to +99 RPM
 *
 * Examples:
 *    0  -> "  0"
 *    5  -> "  5"
 *   25  -> " 25"
 *   -5  -> " -5"
 *  -25  -> "-25"
 *
 * Values outside the range are saturated.
 * ============================================================ */

static void display_number(int32_t number)
{
    uint8_t d1;
    uint8_t d2;
    uint8_t d3;

    uint32_t magnitude;
    bool previousInterruptState;

    if (number > 99)
    {
        number = 99;
    }

    if (number < -99)
    {
        number = -99;
    }

    magnitude = (number < 0) ?
                (uint32_t)(-number) :
                (uint32_t)number;

    d1 = PAT_BLANK;
    d2 = PAT_BLANK;
    d3 = SEG_TABLE[magnitude % 10];

    if (magnitude >= 10)
    {
        d2 = SEG_TABLE[(magnitude / 10) % 10];

        if (number < 0)
        {
            d1 = PAT_MINUS;
        }
    }
    else if (number < 0)
    {
        d2 = PAT_MINUS;
    }

    /* Update display buffer atomically */
    previousInterruptState = IntMasterDisable();

    displayBuffer[0] = d1;
    displayBuffer[1] = d2;
    displayBuffer[2] = d3;

    if (!previousInterruptState)
    {
        IntMasterEnable();
    }
}

/* ============================================================
 * 17. SWITCH DEBOUNCE AND MODE SELECTION
 *
 * SW1 toggles between:
 *   MODE_POTENTIOMETER
 *   MODE_UART
 *
 * Called every 10 ms.
 * Require three consecutive stable readings.
 * ============================================================ */

static void process_switch(void)
{
    static bool stableState = true;
    static bool lastReading = true;
    static uint8_t debounceCounter = 0;

    bool reading;

    reading = GPIOPinRead(GPIO_PORTF_BASE, SW1_PIN) != 0;

    if (reading == lastReading)
    {
        if (debounceCounter < DEBOUNCE_TICKS)
        {
            debounceCounter++;
        }
    }
    else
    {
        debounceCounter = 1;
        lastReading = reading;
    }

    if ((debounceCounter >= DEBOUNCE_TICKS) &&
        (reading != stableState))
    {
        stableState = reading;

        /* Toggle only on button press */
        if (stableState == false)
        {
            motor_stop();

            /* Require a fresh command after mode change */
            uartCommand = 0;
            potArmed = false;

            if (controlMode == MODE_POTENTIOMETER)
            {
                controlMode = MODE_UART;
            }
            else
            {
                controlMode = MODE_POTENTIOMETER;
            }

            uartReportFlag = true;
        }
    }
}

/* ============================================================
 * 18. UART INITIALIZATION
 *
 * UART0 through LaunchPad USB virtual COM port
 * PA0 = RX
 * PA1 = TX
 *
 * 115200 baud, 8N1
 * ============================================================ */

static void init_uart(void)
{
    enable_peripheral(SYSCTL_PERIPH_UART0);

    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);

    GPIOPinTypeUART(GPIO_PORTA_BASE,
                    GPIO_PIN_0 | GPIO_PIN_1);

    UARTConfigSetExpClk(UART0_BASE,
                       SysCtlClockGet(),
                       UART_BAUD_RATE,

                       UART_CONFIG_WLEN_8 |
                       UART_CONFIG_STOP_ONE |
                       UART_CONFIG_PAR_NONE);

    UARTFIFOEnable(UART0_BASE);
    UARTEnable(UART0_BASE);
}

/* ============================================================
 * 19. UART TRANSMIT STRING
 *
 * Called only from main loop, never inside an ISR.
 * ============================================================ */

static void uart_send_string(const char *str)
{
    while (*str != '\0')
    {
        UARTCharPut(UART0_BASE, *str);
        str++;
    }
}

/* ============================================================
 * 20. UART TRANSMIT SIGNED INTEGER
 *
 * Avoids using printf and floating-point formatting.
 * ============================================================ */

static void uart_send_integer(int32_t value)
{
    char digits[12];
    uint32_t magnitude;
    uint32_t index = 0;

    if (value < 0)
    {
        UARTCharPut(UART0_BASE, '-');

        magnitude = (uint32_t)(-(int64_t)value);
    }
    else
    {
        magnitude = (uint32_t)value;
    }

    if (magnitude == 0)
    {
        UARTCharPut(UART0_BASE, '0');
        return;
    }

    while (magnitude > 0)
    {
        digits[index++] = '0' + (magnitude % 10);
        magnitude /= 10;
    }

    while (index > 0)
    {
        UARTCharPut(UART0_BASE, digits[--index]);
    }
}

/* ============================================================
 * 21. UART COMMAND PROCESSING
 *
 * Valid input: signed integer from -100 to +100
 *
 * Examples:
 *   100  = maximum forward duty cycle
 *    50  = 50% forward duty cycle
 *     0  = stop
 *   -50  = 50% reverse duty cycle
 *  -100  = maximum reverse duty cycle
 * ============================================================ */

static void uart_process_command(void)
{
    int32_t value = 0;
    int32_t sign = 1;
    uint32_t i = 0;
    uint32_t digitCount = 0;
    bool previousInterruptState;

    if (uartIndex == 0)
    {
        return;
    }

    uartBuffer[uartIndex] = '\0';

    /* Skip leading spaces */
    while (uartBuffer[i] == ' ')
    {
        i++;
    }

    /* Optional sign */
    if (uartBuffer[i] == '-')
    {
        sign = -1;
        i++;
    }
    else if (uartBuffer[i] == '+')
    {
        i++;
    }

    /* Convert decimal string to integer */
    while ((uartBuffer[i] >= '0') &&
           (uartBuffer[i] <= '9'))
    {
        value = value * 10 + (uartBuffer[i] - '0');

        digitCount++;
        i++;

        if (value > 100)
        {
            uart_send_string(
                "ERROR: Range is -100 to 100.\r\n");

            return;
        }
    }

    /* Skip trailing spaces */
    while (uartBuffer[i] == ' ')
    {
        i++;
    }

    /* Reject malformed commands */
    if ((digitCount == 0) ||
        (uartBuffer[i] != '\0'))
    {
        uart_send_string("ERROR: Invalid command.\r\n");
        return;
    }

    value *= sign;

    /* Check mode and update command atomically */
    previousInterruptState = IntMasterDisable();

    if (controlMode != MODE_UART)
    {
        if (!previousInterruptState)
        {
            IntMasterEnable();
        }

        uart_send_string(
            "ERROR: Press SW1 to select UART mode.\r\n");

        return;
    }

    /* Convert percentage to -1000 ... +1000 */
    uartCommand = value * 10;

    if (!previousInterruptState)
    {
        IntMasterEnable();
    }

    uart_send_string("Command accepted: ");
    uart_send_integer(value);
    uart_send_string("%\r\n");
}

/* ============================================================
 * 22. NON-BLOCKING UART RECEIVE
 * ============================================================ */

static void uart_receive(void)
{
    int32_t received;
    char c;

    if (UARTRxErrorGet(UART0_BASE) != 0)
    {
        UARTRxErrorClear(UART0_BASE);

        uartIndex = 0;
        uartOverflow = true;
        uartCommand = 0;
    }

    while (UARTCharsAvail(UART0_BASE))
    {
        received = UARTCharGetNonBlocking(UART0_BASE);

        if (received < 0)
        {
            break;
        }

        c = (char)received;

        /* Enter terminates a command */
        if ((c == '\r') || (c == '\n'))
        {
            if (uartOverflow)
            {
                uart_send_string(
                    "ERROR: Invalid receive buffer.\r\n");
            }
            else if (uartIndex > 0)
            {
                uart_process_command();
            }

            uartIndex = 0;
            uartOverflow = false;
        }

        /* Backspace */
        else if ((c == '\b') || (c == 127))
        {
            if ((uartIndex > 0) && !uartOverflow)
            {
                uartIndex--;
            }
        }

        /* Store received character */
        else if (!uartOverflow)
        {
            if (uartIndex < UART_BUFFER_SIZE - 1)
            {
                uartBuffer[uartIndex++] = c;
            }
            else
            {
                uartOverflow = true;
            }
        }
    }
}

/* ============================================================
 * 23. UART SPEED TELEMETRY
 *
 * Example:
 * MODE=POT | ADC=3072 | PWM=47.3% | SPEED=42.5 RPM
 * MODE=UART | ADC=2048 | PWM=-50.0% | SPEED=-45.2 RPM
 * ============================================================ */

static void uart_report(void)
{
    ControlMode modeSnapshot;

    uint32_t adcSnapshot;
    int32_t commandSnapshot;
    int32_t rpmSnapshot;

    uint32_t magnitude;
    bool previousInterruptState;

    /* Take consistent snapshot of shared variables */
    previousInterruptState = IntMasterDisable();

    modeSnapshot = controlMode;
    adcSnapshot = adcValue;
    commandSnapshot = motorCommand;
    rpmSnapshot = measuredRPM10;

    if (!previousInterruptState)
    {
        IntMasterEnable();
    }

    uart_send_string("MODE=");

    if (modeSnapshot == MODE_POTENTIOMETER)
    {
        uart_send_string("POT");
    }
    else
    {
        uart_send_string("UART");
    }

    uart_send_string(" | ADC=");
    uart_send_integer((int32_t)adcSnapshot);

    /* Print signed PWM percentage */
    uart_send_string(" | PWM=");

    if (commandSnapshot < 0)
    {
        uart_send_string("-");
        magnitude = (uint32_t)(-commandSnapshot);
    }
    else
    {
        magnitude = (uint32_t)commandSnapshot;
    }

    uart_send_integer((int32_t)(magnitude / 10));
    uart_send_string(".");
    uart_send_integer((int32_t)(magnitude % 10));
    uart_send_string("%");

    /* Print measured speed with one decimal place */
    uart_send_string(" | SPEED=");

    if (rpmSnapshot < 0)
    {
        uart_send_string("-");
        magnitude = (uint32_t)(-rpmSnapshot);
    }
    else
    {
        magnitude = (uint32_t)rpmSnapshot;
    }

    uart_send_integer((int32_t)(magnitude / 10));
    uart_send_string(".");
    uart_send_integer((int32_t)(magnitude % 10));

    uart_send_string(" RPM\r\n");
}

/* ============================================================
 * 24. TIMER INITIALIZATION
 *
 * Timer0A: 2 ms
 *   Display scanning, 166.7 complete frames per second.
 *
 * Timer1A: 10 ms
 *   ADC reading, switch debounce and motor control.
 *
 * Timer2A: 100 ms
 *   Encoder measurement and RPM calculation.
 * ============================================================ */

static void init_timers(void)
{
    uint32_t clock = SysCtlClockGet();

    enable_peripheral(SYSCTL_PERIPH_TIMER0);
    enable_peripheral(SYSCTL_PERIPH_TIMER1);
    enable_peripheral(SYSCTL_PERIPH_TIMER2);

    /* ---------------- Timer0A: 2 ms ---------------- */

    TimerDisable(TIMER0_BASE, TIMER_A);

    TimerConfigure(TIMER0_BASE,
                   TIMER_CFG_PERIODIC);

    TimerLoadSet(TIMER0_BASE,
                 TIMER_A,
                 (clock / 1000) * DISPLAY_PERIOD_MS - 1);

    TimerIntRegister(TIMER0_BASE,
                     TIMER_A,
                     Timer0A_Handler);

    TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);

    TimerIntEnable(TIMER0_BASE, TIMER_TIMA_TIMEOUT);

    IntPrioritySet(INT_TIMER0A, 0x60);
    IntEnable(INT_TIMER0A);

    /* ---------------- Timer1A: 10 ms --------------- */

    TimerDisable(TIMER1_BASE, TIMER_A);

    TimerConfigure(TIMER1_BASE,
                   TIMER_CFG_PERIODIC);

    TimerLoadSet(TIMER1_BASE,
                 TIMER_A,
                 (clock / 1000) * CONTROL_PERIOD_MS - 1);

    TimerIntRegister(TIMER1_BASE,
                     TIMER_A,
                     Timer1A_Handler);

    TimerIntClear(TIMER1_BASE, TIMER_TIMA_TIMEOUT);

    TimerIntEnable(TIMER1_BASE, TIMER_TIMA_TIMEOUT);

    IntPrioritySet(INT_TIMER1A, 0x80);
    IntEnable(INT_TIMER1A);

    /* ---------------- Timer2A: 100 ms -------------- */

    TimerDisable(TIMER2_BASE, TIMER_A);

    TimerConfigure(TIMER2_BASE,
                   TIMER_CFG_PERIODIC);

    TimerLoadSet(TIMER2_BASE,
                 TIMER_A,
                 (clock / 1000) * SPEED_PERIOD_MS - 1);

    TimerIntRegister(TIMER2_BASE,
                     TIMER_A,
                     Timer2A_Handler);

    TimerIntClear(TIMER2_BASE, TIMER_TIMA_TIMEOUT);

    TimerIntEnable(TIMER2_BASE, TIMER_TIMA_TIMEOUT);

    IntPrioritySet(INT_TIMER2A, 0x20);
    IntEnable(INT_TIMER2A);

    /* Start all timers */
    TimerEnable(TIMER0_BASE, TIMER_A);
    TimerEnable(TIMER1_BASE, TIMER_A);
    TimerEnable(TIMER2_BASE, TIMER_A);
}

/* ============================================================
 * 25. TIMER0A INTERRUPT - DISPLAY MULTIPLEXING
 *
 * Period = 2 ms
 * Full display frame = 6 ms
 * Refresh rate = 166.7 Hz
 *
 * Disable digits before changing segment patterns
 * to prevent ghosting.
 * ============================================================ */

void Timer0A_Handler(void)
{
    static uint8_t frame[3];

    TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);

    /* Disable all digits */
    digit_select(0);

    /* Snapshot a complete frame */
    if (displayIndex == 0)
    {
        frame[0] = displayBuffer[0];
        frame[1] = displayBuffer[1];
        frame[2] = displayBuffer[2];
    }

    /* Update segments before enabling digit */
    write_segments(frame[displayIndex]);

    digit_select(displayIndex + 1);

    displayIndex++;

    if (displayIndex >= 3)
    {
        displayIndex = 0;
    }
}

/* ============================================================
 * 26. TIMER1A INTERRUPT - MOTOR CONTROL
 *
 * Period = 10 ms
 *
 * Tasks:
 *   1. Debounce SW1
 *   2. Read potentiometer
 *   3. Select motor command
 *   4. Update PWM
 * ============================================================ */

void Timer1A_Handler(void)
{
    int32_t command = 0;

    TimerIntClear(TIMER1_BASE, TIMER_TIMA_TIMEOUT);

    process_switch();

    adcValue = read_adc();

    if (controlMode == MODE_POTENTIOMETER)
    {
        command = adc_to_command(adcValue);

        /* Require centered potentiometer at startup
         * and when switching into potentiometer mode.
         */
        if (!potArmed)
        {
            if (command == 0)
            {
                potArmed = true;
            }

            command = 0;
        }
    }
    else
    {
        command = uartCommand;
    }

    motor_set(command);
}

/* ============================================================
 * 27. TIMER2A INTERRUPT - SPEED MEASUREMENT
 *
 * Period = 100 ms
 *
 * Encoder:
 *   3 pulses / motor shaft revolution
 *   Gearbox ratio = 90:1
 *   X2 decoding
 *
 * Counts per output shaft revolution:
 *   3 x 90 x 2 = 540
 *
 * RPM = (counts x 60) / (540 x 0.1)
 *
 * A five-sample moving average gives a 500 ms
 * measurement window, updated every 100 ms.
 *
 * RPM x 10 = (sum of counts x 1200) / 540
 * ============================================================ */

void Timer2A_Handler(void)
{
    static uint32_t reportCounter = 0;
    static uint32_t sampleCount = 0;

    int32_t counts;
    int32_t numerator;
    int32_t denominator;

    bool previousInterruptState;

    TimerIntClear(TIMER2_BASE, TIMER_TIMA_TIMEOUT);

    /* Read and reset encoder counter atomically */
    previousInterruptState = IntMasterDisable();

    counts = encoderCount;
    encoderCount = 0;

    if (!previousInterruptState)
    {
        IntMasterEnable();
    }

    /* Update moving-average buffer */
    speedSum -= speedSamples[speedIndex];

    speedSamples[speedIndex] = counts;

    speedSum += counts;

    speedIndex++;

    if (speedIndex >= 5)
    {
        speedIndex = 0;
    }

    if (sampleCount < 5)
    {
        sampleCount++;
    }

    /* Calculate signed RPM with 0.1 RPM resolution.
     *
     * General formula for N samples of 100 ms:
     *
     * RPM x 10 = (sum x 6000) / (540 x N)
     */
    numerator = speedSum * 6000;

    denominator = COUNTS_PER_REV * (int32_t)sampleCount;

    /* Round to nearest 0.1 RPM */
    if (numerator >= 0)
    {
        measuredRPM10 =
            (numerator + denominator / 2) / denominator;
    }
    else
    {
        measuredRPM10 =
            (numerator - denominator / 2) / denominator;
    }

    /* Round to nearest integer RPM for display */
    if (measuredRPM10 >= 0)
    {
        measuredRPM = (measuredRPM10 + 5) / 10;
    }
    else
    {
        measuredRPM = (measuredRPM10 - 5) / 10;
    }

    /* Update signed 7-segment display */
    display_number(measuredRPM);

    /* Request UART transmission every 500 ms */
    reportCounter++;

    if (reportCounter >= UART_REPORT_TICKS)
    {
        reportCounter = 0;
        uartReportFlag = true;
    }
}

/* ============================================================
 * 28. MAIN PROGRAM
 * ============================================================ */

int main(void)
{
    bool report;
    bool previousInterruptState;

    /* Disable interrupts during initialization */
    IntMasterDisable();

    /* Configure system clock to 40 MHz */
    SysCtlClockSet(SYSCTL_SYSDIV_5 |
                   SYSCTL_USE_PLL |
                   SYSCTL_OSC_MAIN |
                   SYSCTL_XTAL_16MHZ);

    /* Initialize all peripherals */
    init_gpio();
    init_pwm();
    init_adc();
    init_uart();
    init_encoder();

    /* Safe initial state */
    controlMode = MODE_POTENTIOMETER;

    uartCommand = 0;
    motorCommand = 0;

    encoderCount = 0;
    measuredRPM = 0;
    measuredRPM10 = 0;

    potArmed = false;

    motor_stop();
    display_number(0);

    /* UART startup message */
    uart_send_string("\r\n");
    uart_send_string("================================\r\n");
    uart_send_string("ELEC4020 - LAB 6 MOTOR CONTROL\r\n");
    uart_send_string("================================\r\n");
    uart_send_string("PWM frequency: 20 kHz\r\n");
    uart_send_string("Potentiometer: 10 kOhm\r\n");
    uart_send_string("Initial mode: POTENTIOMETER\r\n");
    uart_send_string("Initial UART command: 0%\r\n");
    uart_send_string("Center potentiometer to enable.\r\n");
    uart_send_string("Press SW1 to change control mode.\r\n");
    uart_send_string("UART commands: -100 to 100\r\n");
    uart_send_string("Speed measurement: RPM\r\n");
    uart_send_string("================================\r\n\r\n");

    /* Configure and start periodic timers */
    init_timers();

    /* Enable global interrupts */
    IntMasterEnable();

    /* Main foreground loop */
    while (1)
    {
        /* Process incoming UART commands */
        uart_receive();

        /* Read and clear telemetry flag atomically */
        previousInterruptState = IntMasterDisable();

        report = uartReportFlag;
        uartReportFlag = false;

        if (!previousInterruptState)
        {
            IntMasterEnable();
        }

        /* Periodically transmit measured motor speed */
        if (report)
        {
            uart_report();
        }
    }
}
