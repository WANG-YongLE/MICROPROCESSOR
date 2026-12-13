/*
 * hw_test.c - PIC18F4520 hardware test (no game), XC8
 *
 * Same pins / config / clock as tetris_vs_pic18f4520.asm, so it checks the
 * wiring of both boards (single-player board: ignore the P2 / LED parts).
 *
 *   Power up : LED1 on 0.5 s, LED2 on 0.5 s, then a banner on UART.
 *   Buttons  : RB0..RB5 = P1 (internal pull-ups), RD0..RD6 = P2 (10k pull-ups)
 *              every change prints one line, e.g.
 *                P1[L.....] P2[.......] ADC=128 LED1=128 LED2=127
 *              letter = pressed, '.' = released
 *              any P1 key held -> LED1 blinks, any P2 key held -> LED2 blinks
 *   Knob     : AN0 -> LED1 brightness = ADC, LED2 brightness = 255 - ADC
 *   UART TX  : a line on every change, and once per second anyway
 *   UART RX  : characters typed in the terminal are echoed  RX: 'a' = 97
 *
 * Watch it with a serial terminal (PuTTY / Tera Term / Arduino Serial
 * Monitor) at 115200 8N1. Close the Tetris web page first (it holds the port).
 *
 * Reading the result
 *   letter shows while NOT pressed  -> pin shorted to GND, or (PORTD)
 *                                      10k pull-up missing / floating
 *   letter never shows when pressed -> button / wire open, wrong pin
 *   ADC stuck at 0 or 255           -> wiper not on pin 2, or ends open
 *   LED never lights                -> LED reversed, 330R / CCP pin wrong
 *   nothing on terminal             -> TX/RX not crossed, GND not shared,
 *                                      wrong COM port or baud rate
 */

#pragma config OSC = INTIO67    // internal oscillator, RA6/RA7 are I/O
#pragma config FCMEN = OFF, IESO = OFF
#pragma config PWRT = ON, BOREN = OFF, BORV = 3
#pragma config WDT = OFF, WDTPS = 32768
#pragma config CCP2MX = PORTC   // CCP2 on RC1 (RB3 is a button)
#pragma config PBADEN = OFF     // RB0..RB4 digital at reset
#pragma config LPT1OSC = OFF
#pragma config MCLRE = OFF      // no 10k on pin 1; ICSP uses VPP
#pragma config STVREN = ON, LVP = OFF, XINST = OFF, DEBUG = OFF
#pragma config CP0 = OFF, CP1 = OFF, CP2 = OFF, CP3 = OFF, CPB = OFF, CPD = OFF
#pragma config WRT0 = OFF, WRT1 = OFF, WRT2 = OFF, WRT3 = OFF
#pragma config WRTC = OFF, WRTB = OFF, WRTD = OFF
#pragma config EBTR0 = OFF, EBTR1 = OFF, EBTR2 = OFF, EBTR3 = OFF, EBTRB = OFF

#include <xc.h>
#include <stdint.h>
#include <stdio.h>

#define _XTAL_FREQ   32000000UL

#define ADC_STEP     4      // knob change that triggers a new line
#define REPORT_TICKS 100    // 100 x 10 ms = forced line every 1 s

/* printf() goes out through the UART */
void putch(char c)
{
    while (!PIR1bits.TXIF)
        ;
    TXREG = c;
}

static void init(void)
{
    // ---- clock : internal 8 MHz x4 PLL = 32 MHz ----
    OSCCON = 0x70;
    OSCTUNEbits.PLLEN = 1;
    __delay_ms(2);                  // PLL lock

    // ---- ports ----
    ADCON1 = 0x0E;                  // AN0 analog, the rest digital
    ADCON2 = 0x16;                  // left justified, 4 TAD, Fosc/64
    ADCON0 = 0x01;                  // channel 0, ADC on
    TRISA = 0xFF;
    TRISB = 0xFF;
    TRISD = 0xFF;                   // RD0..RD6 buttons (external pull-ups)
    INTCON2bits.RBPU = 0;           // PORTB pull-ups on
    TRISC = 0x80;                   // RC7 in, RC6 TX, RC1 / RC2 PWM out

    // ---- PWM : Timer2 prescaler 16, PR2 = 255 -> 1.95 kHz ----
    PR2 = 255;
    CCPR1L = 0;
    CCPR2L = 0;
    CCP1CON = 0x0C;
    CCP2CON = 0x0C;
    T2CON = 0x06;

    // ---- UART : 115200 8N1, BRG16 = 1, BRGH = 1, SPBRG = 68 ----
    TXSTA = 0x24;                   // TXEN, BRGH
    RCSTA = 0x90;                   // SPEN, CREN
    BAUDCONbits.BRG16 = 1;
    SPBRGH = 0;
    SPBRG = 68;
}

static uint8_t read_adc(void)
{
    ADCON0bits.GO = 1;
    while (ADCON0bits.GO)
        ;
    return ADRESH;
}

static void put_keys(uint8_t bits, const char *names)
{
    while (*names) {
        putch((bits & 1) ? *names : '.');
        bits >>= 1;
        names++;
    }
}

void main(void)
{
    uint8_t k1, k2, adc, diff;
    uint8_t last_k1 = 0xFF, last_k2 = 0xFF, last_adc = 0;
    uint8_t rep_cnt = 0, ftick = 0;
    char c;

    init();

    // ---- LED self test ----
    CCPR1L = 255;
    __delay_ms(500);
    CCPR1L = 0;
    CCPR2L = 255;
    __delay_ms(500);
    CCPR2L = 0;

    printf("\r\n=== PIC18F4520 hardware test (32 MHz, 115200 8N1) ===\r\n");
    printf("P1: L=RB0 R=RB1 S=RB2 H=RB3 T=RB4 P=RB5\r\n");
    printf("P2: L=RD0 R=RD1 S=RD2 H=RD3 T=RD4 1=RD5 2=RD6\r\n");
    printf("letter = pressed, '.' = released\r\n");
    printf("knob AN0: LED1 = ADC, LED2 = 255-ADC; key held = LED blinks\r\n");
    printf("type any key here to test RX\r\n");

    while (1) {
        __delay_ms(10);
        ftick++;

        // ---- inputs (buttons are active low -> 1 = pressed) ----
        k1 = (uint8_t)~PORTB & 0x3F;
        k2 = (uint8_t)~PORTD & 0x7F;
        adc = read_adc();

        // ---- LEDs : knob brightness, blink while a key is held ----
        CCPR1L = adc;
        CCPR2L = 255 - adc;
        if (k1)
            CCPR1L = (ftick & 0x08) ? 255 : 0;   // 80 ms on / 80 ms off
        if (k2)
            CCPR2L = (ftick & 0x08) ? 255 : 0;

        // ---- UART RX echo ----
        if (RCSTAbits.OERR) {                   // clear overrun
            RCSTAbits.CREN = 0;
            RCSTAbits.CREN = 1;
        }
        if (PIR1bits.RCIF) {
            c = RCREG;
            printf("RX: '%c' = %u\r\n", c, (uint8_t)c);
        }

        // ---- print a line when something changed, or once per second ----
        diff = (adc > last_adc) ? adc - last_adc : last_adc - adc;
        if (++rep_cnt < REPORT_TICKS && k1 == last_k1 && k2 == last_k2
                && diff < ADC_STEP)
            continue;

        rep_cnt = 0;
        last_k1 = k1;
        last_k2 = k2;
        last_adc = adc;

        printf("P1[");
        put_keys(k1, "LRSHTP");
        printf("] P2[");
        put_keys(k2, "LRSHT12");
        printf("] ADC=%3u LED1=%3u LED2=%3u\r\n", adc, CCPR1L, CCPR2L);
    }
}
