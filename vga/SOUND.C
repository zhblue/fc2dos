/* SOUND.C - OPL2 sound effects and the PC speaker fallback
 *
 * ===========================================================================
 * Sound hardware and its limits
 * ===========================================================================
 *  - The OPL2 is programmed through the ports 0x388/0x389.  It is an old
 *    chip: the register select and the data write have to be separated by
 *    an I/O access delay on a real ISA bus, which is why the writes go
 *    through small outportb() sequences instead of a single write.
 *  - There are 9 channels and 18 operators, so a sound effect is a fixed
 *    set of voices; the tables below never exceed the chip's capacity and
 *    the mixer respects it.
 *  - A machine without an OPL card (the HP 200lx this port was tested on)
 *    must still work: the effects fall back to the PC speaker, and the
 *    background music is simply skipped.
 *  - The music itself lives in MUSIC.C and is streamed from the sound
 *    module's own timer tick, so the interrupt handler stays small.
 *  - Every write to the sound chip happens with the interrupts in a known
 *    state; the game loop never calls the chip from an interrupt.
 */
#include "bc.h"

#define OPL_ADDR 0x388
#define OPL_DATA 0x389
#define OPL3_ADDR 0x38A
#define OPL3_DATA 0x38B
#define NVOICES  3

/* Power of two.  Normal audio frames need at most a few dozen writes. */
#define OPLQ_SIZE 256
#define OPLQ_MASK (OPLQ_SIZE - 1)
#define OPLQ_DRAIN_MAX 64

typedef struct { unsigned char reg, val; } OplCmd;
typedef struct { unsigned int f; unsigned char d, v; } Step;
typedef struct { unsigned int fnum; unsigned char block; } Note;

typedef struct {
    const Step *step;
    unsigned char active;
    unsigned char dur;
} Voice;

/* The PC speaker is a second output path for the effects.  A machine
 * without a sound card (the HP 200lx, for example) still has the PC
 * beeper, so the same effect table is replayed there as plain tones. */
typedef struct {
    const Step *step;
    unsigned char active;
    unsigned char dur;
} SpkVoice;

static Voice voices[NVOICES];
static SpkVoice spk_voice;
static unsigned char fx_backend;   /* FXB_OPL or FXB_SPK */
static unsigned char next_voice;
static int snd_present;
static int opl3_mode;
static unsigned char snd_in_isr;
static OplCmd oplq[OPLQ_SIZE];
static volatile unsigned int oplq_head, oplq_tail;
static unsigned long oplq_dropped;
#ifdef BC_SELFTEST
static FILE *snd_trace;
static int snd_test_no_opl;
#endif

/* --- OPL register access --- */
static void opl_delay(void)
{
    int i;
    for (i = 0; i < 16; ++i) (void)inportb(OPL_ADDR);
}

/* Hardware access is used only by detection/init/shutdown and by the ISR
 * after a command has been removed from the ring buffer. */
static void opl_hw_write(unsigned char reg, unsigned char val)
{
    opl_delay();
    outportb(OPL_ADDR, reg);
    opl_delay();
    outportb(OPL_DATA, val);
    opl_delay();
}

/* Producers run either in the PIT ISR or in a short main-loop critical
 * section, so head/tail updates cannot race with each other. */
static void opl_wr(unsigned char reg, unsigned char val)
{
    unsigned int next = (oplq_head + 1U) & OPLQ_MASK;

    if (next == oplq_tail) {
        ++oplq_dropped;
        return;
    }
    oplq[oplq_head].reg = reg;
    oplq[oplq_head].val = val;
    oplq_head = next;
}

static void opl_flush_locked(void)
{
    while (oplq_tail != oplq_head) {
        OplCmd cmd = oplq[oplq_tail];
        oplq_tail = (oplq_tail + 1U) & OPLQ_MASK;
        opl_hw_write(cmd.reg, cmd.val);
    }
}

static void opl_drain_isr(void)
{
    unsigned int n = 0;

    while (oplq_tail != oplq_head && n < OPLQ_DRAIN_MAX) {
        OplCmd cmd = oplq[oplq_tail];
        oplq_tail = (oplq_tail + 1U) & OPLQ_MASK;
        opl_hw_write(cmd.reg, cmd.val);
        ++n;
    }
}

/* OPL2 and OPL3 share the register layout used by channels 0..5.
 * 0xFFFF means that the register does not exist on OPL2 and is skipped. */
static unsigned int opl_native_reg(unsigned char reg)
{
    if (opl3_mode) return (unsigned int)reg;
    if (reg >= 0xE0) return 0xFFFF;          /* YM3812 has fixed waveforms */
    return (unsigned int)reg;
}

static unsigned char opl_channel_value(unsigned char reg, unsigned char val)
{
    /* Bits 0..5 (feedback and FM/AM connection) are common to OPL2/OPL3.
     * OPL3 uses bits 4..5 for stereo panning, but masking them to 0x0F also
     * erased the feedback depth and made every music voice a dull sine. */
    if (!opl3_mode && reg >= 0xC0 && reg <= 0xC8)
        val &= 0x3F;
    return val;
}

static void opl_reg_write(unsigned char reg, unsigned char val)
{
    unsigned int native = opl_native_reg(reg);
    if (native == 0xFFFF) return;
    val = opl_channel_value(reg, val);
#ifdef BC_SELFTEST
    if (snd_trace != NULL && !snd_in_isr)
        fprintf(snd_trace, "%02X %02X\n", (unsigned char)native, val);
#endif
    opl_wr((unsigned char)native, val);
}

/* The music stream also uses the virtual OPL3 two-operator layout.
 * Keep the modulators at the previous 5-step boost so the timbre does not
 * change.  The three carrier TL registers (0x4B..0x4D) use 13 steps instead:
 * OPL TL steps are 0.75 dB, so this adds 6 dB to the carriers and roughly
 * doubles the music amplitude.  TL=0 is already the chip's maximum level. */
static unsigned char music_volume_value(unsigned char reg, unsigned char val)
{
    if (reg >= 0x48 && reg <= 0x4D) {
        unsigned int tl = val & 0x3F;
        unsigned int steps = reg >= 0x4B ? 13U : 5U;
        tl = tl >= steps ? tl - steps : 0U;
        val = (unsigned char)((val & 0xC0) | tl);
    }
    return val;
}

void opl_music_write(unsigned char reg, unsigned char val)
{
    opl_reg_write(reg, music_volume_value(reg, val));
}

static int opl_detect(void)
{
    unsigned char s;

#ifdef BC_SELFTEST
    if (snd_test_no_opl) return 0;
#endif
    opl_hw_write(0x04, 0x60);   /* stop and reset timers */
    opl_hw_write(0x04, 0x80);
    s = inportb(OPL_ADDR);
    /* An unpopulated ISA address normally floats high. YM3812 reports 0x06
     * in status bits 1-2; YMF262 reports zero there. Timer polling is avoided
     * because several accurate emulators do not advance OPL timers on reads. */
    return s != 0xFF;
}

static Note freq_to_note(unsigned int freq)
{
    Note n;
    unsigned char block;

    n.fnum = 1023;
    n.block = 7;
    for (block = 0; block < 7; ++block) {
        unsigned long fnum;
        fnum = ((unsigned long)freq * (1UL << (20 - block)) + 24858UL) /
               49716UL;
        if (fnum <= 1023UL) {
            n.fnum = (unsigned int)fnum;
            n.block = block;
            break;
        }
    }
    if (n.fnum < 1) n.fnum = 1;
    if (n.fnum > 1023) n.fnum = 1023;
    return n;
}

/* --- effects --- */
static const Step sfx_none[] = { {0,0,0} };
static const Step sfx_fire[] = { {900,2,6},{700,2,6},{520,2,8},{0,0,0} };
static const Step sfx_brick[] = { {170,2,10},{120,2,12},{0,0,0} };
static const Step sfx_steel[] = { {1800,2,4},{1400,2,6},{0,0,0} };
static const Step sfx_boom[] = { {260,3,2},{210,3,2},{160,3,4},{120,3,4},{85,4,6},{0,0,0} };
static const Step sfx_death[] = { {420,4,2},{330,4,2},{260,4,3},{200,5,4},{150,6,5},{100,8,6},{70,8,8},{0,0,0} };
static const Step sfx_itemspawn[] = { {660,2,4},{880,2,4},{1100,2,4},{1320,3,4},{0,0,0} };
static const Step sfx_grab[] = { {880,2,4},{1100,2,4},{1320,2,4},{1760,3,4},{0,0,0} };
static const Step sfx_life[] = { {784,3,4},{988,3,4},{1175,3,4},{1568,4,4},{0,0,0} };
static const Step sfx_gameover[] = { {392,6,4},{330,6,4},{262,8,4},{196,10,4},{131,14,5},{0,0,0} };
static const Step sfx_pause[] = { {990,3,6},{0,0,0} };
static const Step sfx_start[] = { {523,3,6},{659,3,6},{784,4,6},{0,0,0} };
static const Step sfx_clear[] = { {659,3,5},{784,3,5},{988,3,5},{1319,6,5},{0,0,0} };
/* Short confirmation tone for the audio output switch. */
static const Step sfx_blip[] = { {1400,2,4},{0,0,0} };

static const Step *sfx_tab[] = {
    sfx_none, sfx_fire, sfx_brick, sfx_steel, sfx_boom, sfx_death,
    sfx_itemspawn, sfx_grab, sfx_life, sfx_gameover, sfx_pause,
    sfx_start, sfx_clear, sfx_blip
};

/* --- PC speaker output --- */
/* PIT channel 2 is free in DOS, so it can drive the standard PC beeper:
 * the counter generates a square wave and bits 0/1 of port 0x61 connect
 * it to the speaker cone.  The output frequency of channel 2 in mode 3 is
 * the 1.19318 MHz clock divided by the count value, so the count for a
 * wanted tone is 1193180 / hz. */
#define PIT_CMD_PORT 0x43
#define PIT_CH2_PORT 0x42
#define SPK_PORT     0x61
#define SPK_GATE     0x01      /* timer 2 output drives the speaker */
#define SPK_ENABLE   0x02      /* speaker data enable */
#define PIT_TICK     1193180UL

static void spk_silence(void)
{
    unsigned char v = (unsigned char)inportb(SPK_PORT);
    outportb(SPK_PORT, (unsigned char)(v & ~(SPK_GATE | SPK_ENABLE)));
}

static void spk_tone(unsigned int hz)
{
    unsigned long div;
    unsigned char v;

    if (hz == 0) { spk_silence(); return; }
    div = PIT_TICK / (unsigned long)hz;
    if (div < 1UL) div = 1UL;
    if (div > 65535UL) div = 65535UL;
    outportb(PIT_CMD_PORT, 0xB6);        /* channel 2, lobyte/hibyte, mode 3 */
    outportb(PIT_CH2_PORT, (unsigned char)(div & 0xFFUL));
    outportb(PIT_CH2_PORT, (unsigned char)((div >> 8) & 0xFFUL));
    v = (unsigned char)inportb(SPK_PORT);
    outportb(SPK_PORT, (unsigned char)(v | SPK_GATE | SPK_ENABLE));
}

static void spk_apply(void)
{
    if (spk_voice.step->f == 0) spk_silence();
    else spk_tone(spk_voice.step->f);
}

static void spk_start(const Step *steps)
{
    spk_voice.step = steps;
    spk_voice.dur = (unsigned char)steps->d;
    spk_voice.active = 1;
    spk_apply();
}

/* Advances the speaker effect in the same 60 Hz tick as the OPL voices. */
static void spk_tick(void)
{
    if (!spk_voice.active) return;
    if (spk_voice.dur > 0) --spk_voice.dur;
    if (spk_voice.dur != 0) return;
    ++spk_voice.step;
    if (spk_voice.step->d == 0) {
        spk_voice.active = 0;
        spk_silence();
        return;
    }
    spk_voice.dur = (unsigned char)spk_voice.step->d;
    spk_apply();
}

static void spk_stop(void)
{
    spk_voice.active = 0;
    spk_voice.step = sfx_none;
    spk_voice.dur = 0;
    asm cli;
    spk_silence();
    asm sti;
}

/* Virtual OPL3 register offsets for channels 0..2. */
static const unsigned char sfx_mod_op[3] = { 0, 1, 2 };
static const unsigned char sfx_car_op[3] = { 3, 4, 5 };

static void apply_step(int ch)
{
    const Step *s = voices[ch].step;
    Note n;

    voices[ch].dur = s->d;
    if (s->f == 0) {
        opl_reg_write(0xB0 + ch, 0x00);
        return;
    }
    n = freq_to_note(s->f);
    opl_reg_write(0x40 + sfx_car_op[ch], s->v);
    opl_reg_write(0xA0 + ch, (unsigned char)(n.fnum & 0xFF));
    opl_reg_write(0xB0 + ch, (unsigned char)(0x20 | ((n.block & 7) << 2) |
                                             ((n.fnum >> 8) & 3)));
}

static void voice_setup(int ch)
{
    unsigned char mod = sfx_mod_op[ch], car = sfx_car_op[ch];

    opl_reg_write(0x20 + mod, 0x01);      /* MULT=1 */
    opl_reg_write(0x20 + car, 0x01);
    opl_reg_write(0x40 + mod, 0x40);      /* modulator quiet */
    opl_reg_write(0x40 + car, 0x00);      /* carrier loud */
    opl_reg_write(0x60 + mod, 0xF0);      /* fast attack */
    opl_reg_write(0x60 + car, 0xF0);
    opl_reg_write(0x80 + mod, 0x77);      /* sustain/release */
    opl_reg_write(0x80 + car, 0x77);
    opl_reg_write(0xC0 + ch, 0x30);       /* FM, both OPL3 outputs enabled */
    opl_reg_write(0xE0 + mod, 0x00);      /* sine (OPL3 only) */
    opl_reg_write(0xE0 + car, 0x00);
}

void snd_init(void)
{
    int i;

    asm cli;
    snd_present = 0;
    oplq_head = oplq_tail = 0;
    oplq_dropped = 0;
    spk_voice.step = sfx_none;
    spk_voice.dur = 0;
    spk_voice.active = 0;
    fx_backend = FXB_SPK;
    asm sti;

    if (!opl_detect()) {
        /* No sound card: the effects go to the PC speaker and there is no
         * background music at all.  MUSIC.BIN is not even opened, which
         * keeps the resident set small on machines like the HP 200lx. */
        return;
    }
    /* YMF262 reports zero in status bits 1-2; YM3812 always reports 0x06. */
    opl3_mode = (inportb(OPL_ADDR) & 0x06) == 0;
    if (opl3_mode) {
        opl_delay();
        outportb(OPL3_ADDR, 0x05);
        opl_delay();
        outportb(OPL3_DATA, 0x01);        /* enable OPL3 mode */
        opl_delay();
    }
    opl_wr(0x01, opl3_mode ? 0x20 : 0x00); /* waveform select on OPL3 */
    opl_wr(0x08, 0x00);                   /* no CSM / note select */
    for (i = 0; i < 6; ++i) opl_reg_write(0xB0 + i, 0x00);
    next_voice = 0;
    for (i = 0; i < NVOICES; ++i) {
        voice_setup(i);
        voices[i].active = 0;
        voices[i].dur = 0;
    }
    /* Load the music file while the audio ISR is still disabled. */
    snd_music_init();
    asm cli;
    opl_flush_locked();
    snd_present = 1;
    fx_backend = FXB_OPL;
    asm sti;
}

void snd_done(void)
{
    int i;
    snd_music_stop();
    snd_music_done();
    spk_stop();
    if (!snd_present) return;
    asm cli;
    snd_present = 0;
    for (i = 0; i < 6; ++i) opl_reg_write(0xB0 + i, 0x00);
    opl_flush_locked();
    if (opl3_mode) {
        opl_delay();
        outportb(OPL3_ADDR, 0x05);
        opl_delay();
        outportb(OPL3_DATA, 0x00);
        opl_delay();
    }
    opl_hw_write(0x04, 0x80);
    opl3_mode = 0;
    asm sti;
}

/* Selects where the effects are played.  A machine without a sound card
 * has only the PC speaker, so the request is pinned to it there. */
void snd_fx_backend_toggle(void)
{
    unsigned char next;

    if (snd_present) next = (unsigned char)(fx_backend == FXB_OPL ? FXB_SPK : FXB_OPL);
    else next = FXB_SPK;

    if (next != fx_backend) {
        if (next == FXB_SPK) {
            /* Leave the OPL effect channels silent. */
            int i;
            for (i = 0; i < NVOICES; ++i) voices[i].active = 0;
            opl_reg_write(0xB0 + 0, 0x00);
            opl_reg_write(0xB0 + 1, 0x00);
            opl_reg_write(0xB0 + 2, 0x00);
        } else {
            spk_stop();
        }
        fx_backend = next;
    }
    snd_fx(SFX_BLIP);
}

int snd_fx_backend(void)
{
    return (int)fx_backend;
}

void snd_fx(int id)
{
    int ch = -1, i;

    if (id <= SFX_NONE || id >= (int)(sizeof(sfx_tab) / sizeof(sfx_tab[0]))) return;

    if (fx_backend == FXB_SPK) {
        /* The beeper has one channel, so the newest effect replaces the
         * one that is still playing.  The port writes must not be split by
         * the interrupt that advances the effect. */
        asm cli;
        spk_start(sfx_tab[id]);
        asm sti;
        return;
    }

    if (!snd_present) return;
    asm cli;
    for (i = 0; i < NVOICES; ++i)
        if (!voices[i].active) { ch = i; break; }
    if (ch < 0) {
        ch = next_voice;
        next_voice = (unsigned char)((next_voice + 1) % NVOICES);
    }
    voices[ch].step = sfx_tab[id];
    voices[ch].active = 1;
    apply_step(ch);
    asm sti;
}

/* Advances both music and effects.  Normally called only from snd_isr_tick;
 * the self-test may call it directly before installing the PIT handler. */
void snd_tick(void)
{
    int ch;

    if (snd_present) {
        for (ch = 0; ch < NVOICES; ++ch) {
            if (!voices[ch].active) continue;
            if (voices[ch].dur > 0) --voices[ch].dur;
            if (voices[ch].dur == 0) {
                ++voices[ch].step;
                if (voices[ch].step->d == 0) {
                    opl_reg_write(0xB0 + ch, 0x00);
                    voices[ch].active = 0;
                } else {
                    apply_step(ch);
                }
            }
        }
        snd_music_tick();
    }
    if (fx_backend == FXB_SPK) spk_tick();
}

void snd_isr_tick(void)
{
    snd_in_isr = 1;
    snd_tick();
    if (snd_present) opl_drain_isr();
    snd_in_isr = 0;
}

#ifdef BC_SELFTEST
void snd_test_trace(int on)
{
    if (on && snd_trace == NULL) snd_trace = fopen("OPLTRACE.TXT", "w");
    else if (!on && snd_trace != NULL) {
        fclose(snd_trace);
        snd_trace = NULL;
    }
}
int snd_test_present(void) { return snd_present; }
int snd_test_opl3(void) { return opl3_mode; }
int snd_test_fx_backend(void) { return (int)fx_backend; }
int snd_test_spk_active(void) { return spk_voice.active != 0; }
unsigned int snd_test_spk_freq(void) { return spk_voice.step->f; }
unsigned char snd_test_spk_port(void) { return (unsigned char)inportb(SPK_PORT); }
void snd_test_force_no_opl(int on) { snd_test_no_opl = on; }
int snd_test_fx_active(void)
{
    int i, n = 0;
    for (i = 0; i < NVOICES; ++i) n += voices[i].active != 0;
    return n;
}
unsigned char snd_test_native_reg(unsigned char reg)
{
    unsigned int native = opl_native_reg(reg);
    return native == 0xFFFF ? 0xFF : (unsigned char)native;
}
unsigned char snd_test_music_value(unsigned char reg, unsigned char val)
{
    return music_volume_value(reg, val);
}
unsigned char snd_test_channel_value(unsigned char reg, unsigned char val)
{
    return opl_channel_value(reg, val);
}
unsigned int snd_test_opl_pending(void)
{
    return (oplq_head - oplq_tail) & OPLQ_MASK;
}
unsigned long snd_test_opl_dropped(void)
{
    return oplq_dropped;
}
void snd_test_opl_flush(void)
{
    asm cli;
    opl_flush_locked();
    asm sti;
}
#endif
