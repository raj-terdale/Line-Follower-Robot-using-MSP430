/* Host-side stub of msp430.h: registers become plain variables so the real
 * firmware sources can be compiled and exercised on a PC. */
#ifndef STUB_MSP430_H
#define STUB_MSP430_H
#include <stdint.h>
#define BIT0 0x01
#define BIT1 0x02
#define BIT2 0x04
#define BIT3 0x08
#define BIT4 0x10
#define BIT5 0x20
#define BIT6 0x40
#define BIT7 0x80
#define WDTPW 0x5A00
#define WDTHOLD 0x0080
#define OUTMOD_7 0x00E0
#define TASSEL_2 0x0200
#define MC_1 0x0010
#define TACLR 0x0004
#define ID_3 0x00C0
#define CCIFG 0x0001
#define ADC12SHT0_2 0x0200
#define ADC12MSC 0x0080
#define ADC12ON 0x0010
#define ADC12ENC 0x0002
#define ADC12SC 0x0001
#define ADC12SHP 0x0200
#define ADC12CONSEQ_1 0x0002
#define ADC12BUSY 0x0001
#define ADC12EOS 0x0080
#define ADC12INCH_0 0
#define ADC12INCH_1 1
#define ADC12INCH_2 2
#define ADC12INCH_3 3
#define ADC12INCH_4 4
extern volatile uint16_t WDTCTL, TA0CCR0, TA0CCR1, TA0CCR2, TA0CCTL1, TA0CCTL2, TA0CTL;
extern volatile uint16_t TA1CCR0, TA1CTL, ADC12CTL0, ADC12CTL1;
extern volatile uint8_t  P1DIR, P1OUT, P1SEL, P2DIR, P2REN, P2OUT, P2IN, P4DIR, P4OUT, P6SEL, P8DIR, P8OUT;
extern volatile uint8_t  ADC12MCTL0, ADC12MCTL1, ADC12MCTL2, ADC12MCTL3, ADC12MCTL4;
uint16_t *sim_ta1cctl0(void);
uint16_t sim_adc(int ch);
#define TA1CCTL0 (*sim_ta1cctl0())
#define ADC12MEM0 sim_adc(0)
#define ADC12MEM1 sim_adc(1)
#define ADC12MEM2 sim_adc(2)
#define ADC12MEM3 sim_adc(3)
#define ADC12MEM4 sim_adc(4)
#define __delay_cycles(x) ((void)0)
#endif
