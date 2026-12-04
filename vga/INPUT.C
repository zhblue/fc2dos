/* INPUT.C - INT 9 keyboard handler: WASD move, J/K = A/B, U/I = autofire
 *
 * ===========================================================================
 * Why the keyboard is read in an interrupt
 * ===========================================================================
 *  - The BIOS keyboard buffer holds 15 keystrokes and polls, which is both
 *    slow and lossy under a fast game loop.  INT 9 gives every scancode as
 *    it happens, so the handler keeps three tables: kb_held (currently
 *    down), kb_prev (down in the previous frame) and kb_pend (pressed
 *    since the last frame).  "Pressed" is therefore a frame edge, not a
 *    poll.
 *  - The handler runs in interrupt context: it only writes those tables
 *    and acknowledges the keyboard (0x20 to the PIC).  It never draws and
 *    never calls into the game, because the game may be inside a far
 *    pointer operation at that moment.
 *  - The extended prefix (0xE0) carries the arrow keys.  On a break code
 *    the high bit must be preserved: E0 C8 releases the arrow, it is not
 *    a second make code.
 *  - Two sets of keys exist: the cooked keys (game semantics) and the raw
 *    keys (emulator friendly, KB_RAW_*).  The editor and the demo AI use
 *    the cooked ones.
 *  - INT 9 is replaced with setvect() and restored on exit, so the DOS
 *    keyboard stays usable afterwards.
 */
#include "bc.h"

volatile unsigned char kb_held[128], kb_prev[128];
static volatile unsigned char kb_pend[128];

static void (interrupt far *old_kb)(void);
static unsigned char e0flag;

static void kb_scancode(unsigned char sc)
{
    if (sc == 0xE0) { e0flag = 1; return; }
    if (sc == 0xE1) { e0flag = 0; return; }

    if (e0flag) {
        /* Extended arrow scancodes already match SC_UP/DOWN/LEFT/RIGHT.
         * Preserve bit 7 on break codes: E0 C8 releases Up, it is not a
         * second make code. */
        e0flag = 0;
    }

    {
        unsigned char make = (unsigned char)((sc & 0x80) ? 0 : 1);
        unsigned char code = (unsigned char)(sc & 0x7F);
        if (make) {
            if (!kb_held[code]) kb_pend[code] = 1;
            kb_held[code] = 1;
        } else kb_held[code] = 0;
    }
}

static void interrupt far kb_isr(void)
{
    kb_scancode(inportb(0x60));
    outportb(0x20, 0x20);
}

void kb_init(void)
{
    memset((void *)kb_held, 0, sizeof(kb_held));
    memset((void *)kb_prev, 0, sizeof(kb_prev));
    memset((void *)kb_pend, 0, sizeof(kb_pend));
    e0flag = 0;
    old_kb = getvect(9);
    setvect(9, kb_isr);
}

void kb_done(void)
{
    setvect(9, old_kb);
}

void kb_update(void)
{
    int i;
    for (i = 0; i < 128; ++i) {
        kb_prev[i] = kb_pend[i];
        kb_pend[i] = 0;
    }
}

static unsigned char arrow_alias(unsigned char sc)
{
    switch (sc) {
    case SC_W: return SC_UP;
    case SC_A: return SC_LEFT;
    case SC_S: return SC_DOWN;
    case SC_D: return SC_RIGHT;
    default: return 0;
    }
}

int key_pressed(unsigned char sc)
{
    unsigned char a = arrow_alias(sc);
    return kb_prev[sc] || (a && kb_prev[a]);
}

int key_held(unsigned char sc)
{
    unsigned char a = arrow_alias(sc);
    return kb_held[sc] || (a && kb_held[a]);
}

int raw_key_pressed(unsigned char sc)
{
    return kb_prev[sc & 0x7F];
}

int raw_key_held(unsigned char sc)
{
    return kb_held[sc & 0x7F];
}

#ifdef BC_SELFTEST
void kb_test_key(unsigned char sc, int down)
{
    kb_scancode((unsigned char)(down ? (sc & 0x7F) : (sc | 0x80)));
}
void kb_test_extended(unsigned char sc)
{
    kb_scancode(0xE0);
    kb_scancode(sc);
}
#endif