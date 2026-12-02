/* TIMER.C - 60 Hz PIT interrupt, frame pacing */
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