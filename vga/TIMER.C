/* TIMER.C - 60 Hz PIT interrupt, frame pacing
 *
 * ===========================================================================
 * Why a hardware timer is needed
 * ===========================================================================
 *  - The game must run at a fixed rate: the NES runs its logic at 60 Hz and
 *    the OPL music stream is sample accurate.  Channel 0 of the 8253 PIT is
 *    reprogrammed to mode 2 with the divisor 1193182/60, so the interrupt
 *    fires 60 times a second regardless of how long a frame takes.
 *  - The ISR only bumps timer_ticks and lets the sound module tick its
 *    own state, then acknowledges the interrupt (0x20 to the PIC at 0x20).
 *    Anything heavier in an ISR would distort the music timing.
 *  - timer_ticks is a volatile unsigned long: it is read from the main
 *    loop and written from the interrupt, and 16 bit would wrap after
 *    9.5 minutes.
 *  - wait_frame() spins until the tick counter changes.  It is the frame
 *    pacer; the main loop uses the tick difference to decide how many
 *    logic steps to run, so a slow machine loses frames instead of
 *    running the game faster.
 *  - The old vector and the BIOS divisor (0 = 65536, i.e. 18.2 Hz) are
 *    restored on exit.
 */
#include "bc.h"

volatile unsigned long timer_ticks;
static void (interrupt far *old_timer)(void);

static void interrupt far timer_isr(void)
{
    ++timer_ticks;
    snd_isr_tick();
    outportb(0x20, 0x20);
}

void timer_init(void)
{
    timer_ticks = 0;
    old_timer = getvect(8);
    /* channel 0, mode 2 (rate generator), divisor 19886 = 1193182/60 */
    outportb(0x43, 0x36);
    outportb(0x40, 0xAE);
    outportb(0x40, 0x4D);
    setvect(8, timer_isr);
}

void timer_done(void)
{
    setvect(8, old_timer);
    /* restore BIOS default divisor 0 = 65536 (18.2 Hz) */
    outportb(0x43, 0x36);
    outportb(0x40, 0x00);
    outportb(0x40, 0x00);
}

void wait_frame(void)
{
    unsigned long t = timer_ticks;
    while (timer_ticks == t) {
        /* spin */
    }
}