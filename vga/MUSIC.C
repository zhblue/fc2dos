/* MUSIC.C - the theme player: streams a track from MUSIC.BIN
 *
 * ===========================================================================
 * Why the music is streamed instead of played from a buffer
 * ===========================================================================
 *  - A whole track does not fit into the 64 KiB of a DOS segment, and the
 *    conventional memory is already busy with the frame buffer, the
 *    background copy and the map.  The track data therefore stays on
 *    disk / in XMS and is read in small blocks while the music plays.
 *  - The player is driven from the 60 Hz timer interrupt (see TIMER.C).
 *    The interrupt only advances a byte counter; the actual I/O happens
 *    in the main loop, because the OPL writes must not be interrupted.
 *  - The tracker format is a fixed record size, so seeking to a track or
 *    a loop point is a division, not a scan.
 *  - The 8088 is slow: the mixer writes the OPL registers with the
 *    shortest possible delay, and the number of voices is limited so a
 *    386SX is not required for smooth playback.
 */
#include "bc.h"
#include <fcntl.h>
#include <io.h>

/* Largest converted track is Hell's Requiem at 38840 bytes.  Keep each
 * buffer below 64 KiB so a DOS segment never wraps; two slots total 96 KiB. */
#define MUSIC_TRACK_MAX 49152UL
#define MUSIC_MAX_TRK   16
#define MUSIC_LOOP_FIRST 3
#define MUSIC_SCAN_SIZE 512

typedef struct {
    FILE *fp;
    unsigned char buf[MUSIC_SCAN_SIZE];
    unsigned int pos, len;
    unsigned long offset;
} MusicReader;

static unsigned char huge *music_buf[2];
static unsigned char far *music_blocks[2];
static int music_fd = -1;
static int music_loaded[2] = {-1, -1};
static unsigned long music_len;
static unsigned long music_trk_off[MUSIC_MAX_TRK];
static unsigned long music_trk_size[MUSIC_MAX_TRK];
static unsigned long music_trk_frames[MUSIC_MAX_TRK];
static int music_trk_count;
static int music_track = -1;
static int music_slot;
static int music_follow = -1;
static int music_follow_slot;
static int music_loop;
static unsigned long music_frame;
static unsigned long music_pos;
static int music_io_error;
#ifdef BC_SELFTEST
static int music_init_count;
#endif

static void music_off_all(void)
{
    int ch;
    for (ch = 3; ch <= 5; ++ch) opl_music_write(0xB0 + ch, 0x00);
}

/* This Turbo C build's farmalloc is broken; use DOS MCB allocation, as the
 * video and data subsystems do.  Each track buffer stays below 64K. */
static unsigned char huge *music_alloc(unsigned long n)
{
    union REGS r;
    r.h.ah = 0x48;
    r.x.bx = (unsigned int)((n + 15UL) >> 4);
    int86(0x21, &r, &r);
    if (r.x.cflag) return NULL;
    return (unsigned char huge *)MK_FP(r.x.ax, 0);
}

static void music_release(int slot)
{
    union REGS r;
    struct SREGS s;
    if (music_blocks[slot] == NULL) return;
    segread(&s);
    s.es = FP_SEG(music_blocks[slot]);
    r.h.ah = 0x49;
    int86x(0x21, &r, &r, &s);
    music_blocks[slot] = NULL;
    music_buf[slot] = NULL;
}

static int mr_fill(MusicReader *r)
{
    r->len = (unsigned int)fread(r->buf, 1, MUSIC_SCAN_SIZE, r->fp);
    r->pos = 0;
    return r->len != 0;
}

static int mr_byte(MusicReader *r, unsigned char *v)
{
    if (r->pos == r->len && !mr_fill(r)) return 1;
    *v = r->buf[r->pos++];
    ++r->offset;
    return 0;
}

static int mr_u16(MusicReader *r, unsigned int *v)
{
    unsigned char a, b;
    if (mr_byte(r, &a) || mr_byte(r, &b)) return 1;
    *v = (unsigned int)a | ((unsigned int)b << 8);
    return 0;
}

static int mr_u32(MusicReader *r, unsigned long *v)
{
    unsigned char a, b, c, d;
    if (mr_byte(r, &a) || mr_byte(r, &b) ||
        mr_byte(r, &c) || mr_byte(r, &d)) return 1;
    *v = (unsigned long)a | ((unsigned long)b << 8) |
         ((unsigned long)c << 16) | ((unsigned long)d << 24);
    return 0;
}

static int mr_skip(MusicReader *r, unsigned long n)
{
    while (n) {
        unsigned int avail;
        if (r->pos == r->len && !mr_fill(r)) return 1;
        avail = r->len - r->pos;
        if ((unsigned long)avail > n) avail = (unsigned int)n;
        r->pos += avail;
        r->offset += avail;
        n -= avail;
    }
    return 0;
}

/* Scan the variable-length stream once, without retaining its payload. */
int snd_music_init(void)
{
    MusicReader r;
    unsigned char magic[4];
    unsigned int count, reserved, nw;
    unsigned long frames, start;
    int i;

#ifdef BC_SELFTEST
    /* The music file is already open and parsed: opening it a second time
     * would need another stdio buffer, and this Turbo C build runs out of
     * them once the frame buffer is allocated. */
    if (music_trk_count > 0) return 0;
#endif

    music_trk_count = 0;
    music_len = 0;
    music_buf[0] = music_alloc(MUSIC_TRACK_MAX);
    music_buf[1] = music_alloc(MUSIC_TRACK_MAX);
    music_blocks[0] = music_buf[0];
    music_blocks[1] = music_buf[1];
    if (music_buf[0] == NULL || music_buf[1] == NULL) {
        music_release(0);
        music_release(1);
        return 1;
    }
    r.fp = fopen("MUSIC.BIN", "rb");
    if (r.fp == NULL) return 1;
    r.pos = r.len = 0;
    r.offset = 0;
    if (mr_byte(&r, &magic[0]) || mr_byte(&r, &magic[1]) ||
        mr_byte(&r, &magic[2]) || mr_byte(&r, &magic[3]) ||
        mr_u16(&r, &count) || mr_u16(&r, &reserved) ||
        magic[0] != 'B' || magic[1] != 'G' ||
        magic[2] != 'M' || magic[3] != '1') {
        fclose(r.fp);
        snd_music_done();
        return 1;
    }
    if (count > MUSIC_MAX_TRK) count = MUSIC_MAX_TRK;
    for (i = 0; i < (int)count; ++i) {
        unsigned long f;
        if (mr_u32(&r, &frames)) break;
        start = r.offset;
        for (f = 0; f < frames; ++f) {
            if (mr_u16(&r, &nw) || mr_skip(&r, (unsigned long)nw * 2UL))
                break;
        }
        if (f < frames) break;
        music_trk_off[i] = start;
        music_trk_size[i] = r.offset - start;
        music_trk_frames[i] = frames;
        if (music_trk_size[i] > MUSIC_TRACK_MAX) break;
        ++music_trk_count;
    }
    music_len = r.offset;
    fclose(r.fp);
    if (music_trk_count == 0) {
        snd_music_done();
        return 1;
    }
    /* Keep only a DOS handle for track loads.  A persistent stdio FILE would
     * retain a C-heap buffer and make later fopen() calls fail on this DOS
     * build after the large framebuffer allocations. */
    music_fd = open("MUSIC.BIN", O_RDONLY);
    if (music_fd < 0) {
        snd_music_done();
        return 1;
    }
#ifdef BC_SELFTEST
    ++music_init_count;
#endif
    return 0;
}

void snd_music_done(void)
{
    if (music_fd >= 0) {
        close(music_fd);
        music_fd = -1;
    }
    music_release(0);
    music_release(1);
    music_loaded[0] = music_loaded[1] = -1;
    music_trk_count = 0;
    music_len = 0;
    music_track = -1;
    music_follow = -1;
    music_loop = 0;
    music_frame = 0;
    music_pos = 0;
}

/* Called from main-loop setup, never from the PIT interrupt. */
static int music_load(int track, int slot)
{
    unsigned long got = 0;

    if (music_loaded[slot] == track) return 0;
    music_io_error = 1;
    if (music_fd < 0) {
        music_fd = open("MUSIC.BIN", O_RDONLY);
        if (music_fd < 0) return 1;
    }
    music_io_error = 2;
    if (lseek(music_fd, music_trk_off[track], SEEK_SET) < 0) return 1;
    music_io_error = 3;
    while (got < music_trk_size[track]) {
        unsigned int n = (unsigned int)(music_trk_size[track] - got);
        int nr;
        if (n > 32767U) n = 32767U;
        nr = read(music_fd, music_buf[slot] + got, n);
        if (nr <= 0) break;
        got += (unsigned int)nr;
        if ((unsigned int)nr != n) break;
    }
    if (got != music_trk_size[track]) return 1;
    music_io_error = 0;
    music_loaded[slot] = track;
    return 0;
}

static void music_start_locked(int track, int slot)
{
    music_off_all();
    music_track = track;
    music_slot = slot;
    music_loop = track >= MUSIC_LOOP_FIRST;
    music_frame = 0;
    music_pos = 0;
}

void snd_music_play(int track)
{
    int slot;
    if (track < 0 || track >= music_trk_count) return;
    slot = music_track >= 0 ? 1 - music_slot : 0;
    if (music_load(track, slot)) return;
    asm cli;
    music_follow = -1;
    music_start_locked(track, slot);
    asm sti;
}

/* Preload the one-shot jingle's successor so its loop starts without I/O. */
void snd_music_follow(int track)
{
    int slot;
    if (track < 0 || track >= music_trk_count) return;
    slot = music_track >= 0 ? 1 - music_slot : 0;
    if (music_load(track, slot)) return;
    asm cli;
    music_follow = track;
    music_follow_slot = slot;
    asm sti;
}

void snd_music_stop(void)
{
    asm cli;
    music_track = -1;
    music_follow = -1;
    music_loop = 0;
    music_frame = 0;
    music_pos = 0;
    music_off_all();
    asm sti;
}

/* --- drum voice --- */
/* The NES noise channel is played on OPL channel 0, the same channel the
 * sound effects use.  While the effects are on the card the drum writes
 * are dropped; when the effects move to the PC speaker the drum takes the
 * channel over and the tune gets its percussion back.
 *
 * Channel 0 of this port is modulator operator 0 and carrier operator 3.
 * The music itself only touches channels 3..5, so 0xA0, 0xB0 and 0x43
 * belong to the drum alone. */
#define DRUM_CAR_OP 3
#define DRUM_TL_REG (0x40 + DRUM_CAR_OP)
#define DRUM_PATCH_MUL 0x20 + DRUM_CAR_OP
#define DRUM_PATCH_AD 0x60 + DRUM_CAR_OP
#define DRUM_PATCH_SR 0x80 + DRUM_CAR_OP

static int music_drum_patched;     /* the patch still has to be sent */
static unsigned int music_drums;    /* drum hits that were played */
static unsigned int music_drums_dropped;

static void music_drum_patch(void)
{
    opl_music_write(DRUM_PATCH_MUL, 0x01);   /* carrier MULT */
    opl_music_write(DRUM_PATCH_AD, 0x9F);    /* fast attack, quick decay */
    opl_music_write(DRUM_PATCH_SR, 0x0F);    /* no sustain, fast release */
    opl_music_write(0xC0 + 0, 0x30);         /* FM, both OPL3 outputs on */
    music_drum_patched = 1;
}

void snd_music_tick(void)
{
    unsigned char far *buf;
    unsigned long p, size;
    unsigned int nw, i;
    int drums;

    if (music_track < 0 || music_track >= music_trk_count) return;
    if (music_frame >= music_trk_frames[music_track]) {
        if (music_loop) {
            music_frame = 0;
            music_pos = 0;
        } else {
            int next = music_follow;
            int slot = music_follow_slot;
            music_off_all();
            music_follow = -1;
            if (next >= 0 && next < music_trk_count && music_loaded[slot] == next) {
                music_track = next;
                music_slot = slot;
                music_loop = next >= MUSIC_LOOP_FIRST;
                music_frame = 0;
                music_pos = 0;
            } else {
                music_track = -1;
            }
            return;
        }
    }
    /* The drums share the channel with the effects, so they only sound
     * while the effects are on the PC speaker. */
    drums = (snd_fx_backend() == FXB_SPK);
    if (!drums) music_drum_patched = 0;
    buf = music_buf[music_slot];
    size = music_trk_size[music_track];
    p = music_pos;
    if (p + 2 > size) { music_track = -1; return; }
    nw = (unsigned int)buf[p] | ((unsigned int)buf[p + 1] << 8);
    p += 2;
    if (p + (unsigned long)nw * 2UL > size) { music_track = -1; return; }
    for (i = 0; i < nw; ++i) {
        unsigned char reg = buf[p];
        unsigned char val = buf[p + 1];
        p += 2;
        if (reg == DRUM_TL_REG || reg == 0xA0 || reg == 0xB0) {
            /* A drum hit. */
            if (!drums) {
                ++music_drums_dropped;
                continue;
            }
            if (!music_drum_patched) music_drum_patch();
            ++music_drums;
        }
        opl_music_write(reg, val);
    }
    music_pos = p;
    ++music_frame;
}

#ifdef BC_SELFTEST
int snd_test_music_active(void) { return music_track >= 0; }
unsigned int snd_test_music_frame(void) { return (unsigned int)music_frame; }
int snd_test_music_track(void) { return music_track; }
int snd_test_music_loops(void) { return music_loop; }
int snd_test_music_count(void) { return music_trk_count; }
unsigned long snd_test_music_size(void) { return music_len; }
unsigned long snd_test_music_track_size(int track)
{
    return track >= 0 && track < music_trk_count ? music_trk_size[track] : 0;
}
int snd_test_music_io_error(void) { return music_io_error; }
int snd_test_music_loaded(int slot) { return music_loaded[slot]; }
int snd_test_music_init_count(void) { return music_init_count; }
int snd_test_music_drums(void) { return (int)music_drums; }
int snd_test_music_drums_dropped(void) { return (int)music_drums_dropped; }
#endif
