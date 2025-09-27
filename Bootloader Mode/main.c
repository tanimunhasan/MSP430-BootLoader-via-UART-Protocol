#include <msp430.h>

/* Author - Sayed Tanimun Hasan
 * Electronics Design Engineer, Barter For Things Ltd (B4T)
 *
 * Target Device- (MSP430FR5043):
 * - LED on P6.0
 * - BSL entry point at 0x1000
 * - UART BSL uses UCA0 on P2.0 (TXD) / P2.1 (RXD) – adjust pins if yours differ
 */

static void clockConfigure(void);
static void blink_before_bsl(void);
static void jump_to_bsl(void);

int main(void)
{
    WDTCTL = WDTPW | WDTHOLD;      // Stop watchdog
    clockConfigure();

    PM5CTL0 &= ~LOCKLPM5;          // Unlock GPIO (FRAM parts default hi‑Z)

    // Small pause after power-up so you can see life
    __delay_cycles(500000);        // ~0.5s @ 1 MHz

    // Blink LED and then jump to BSL
    blink_before_bsl();
    jump_to_bsl();

    while (1) { __no_operation(); } // should never get here
}

static void blink_before_bsl(void)
{
    // Configure P6.0 as output (LED)
    P6DIR |= BIT0;
    P6OUT &= ~BIT0;

    // Optional: make sure UART pins are in GPIO mode and inputs
    // (UCA0 on P2.0 = TXD, P2.1 = RXD for FR5043 default mapping)
    P2SEL0 &= ~(BIT0 | BIT1);
    P2SEL1 &= ~(BIT0 | BIT1);
    P2DIR  &= ~(BIT0 | BIT1);

    // Stop timers that might touch pins/interrupts
    TB0CTL = 0; TB0CCTL0 = 0; TB0CCTL1 = 0; TB0CCTL2 = 0;
    TA0CTL = 0; TA0CCTL0 = 0;
    TA1CTL = 0; TA1CCTL0 = 0;

    // IMPORTANT: Do NOT hold UCA0 in reset here—let the BSL reconfigure UART itself.

    // Blink 3 times quickly to indicate we're about to enter BSL
    unsigned i;
    for ( i= 0; i < 3; ++i)
    {
        P6OUT ^= BIT0;             // on
        __delay_cycles(150000);    // ~150 ms
        P6OUT ^= BIT0;             // off
        __delay_cycles(150000);    // ~150 ms
    }

    // Leave LED ON for a moment as a final cue
    P6OUT |= BIT0;
    __delay_cycles(250000);        // ~250 ms
    P6OUT &= ~BIT0;                // turn off before jump
}

static void jump_to_bsl(void)
{
    __disable_interrupt();         // BSL does not auto-disable; do it here
    // Give hardware a brief settle time
    __delay_cycles(20000);         // ~20 ms @ 1 MHz

    // Jump to ROM BSL (FR5xx/FR6xx devices)
    ((void (*)(void))0x1000)();
}

static void clockConfigure(void)
{
    // Run DCO at ~1 MHz for simple timing
    CSCTL0_H = CSKEY_H;                      // Unlock CS
    CSCTL1   = DCOFSEL_0;                    // ~1 MHz DCO
    CSCTL2   = SELA__VLOCLK | SELS__DCOCLK | SELM__DCOCLK;
    CSCTL3   = DIVA__1 | DIVS__1 | DIVM__1;  // No dividers
    CSCTL0_H = 0;                            // Lock CS
}
