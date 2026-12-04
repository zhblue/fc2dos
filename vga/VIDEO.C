/* VIDEO.C - Mode 13h frame buffer, NES palette, background tiles, sprites (English ROM)
 *
 * ===========================================================================
 * Hardware and toolchain limits that shape this file
 * ===========================================================================
 *  - Mode 13h is a linear 320x200x8 frame buffer at 0xA0000 (segment 0xA000,
 *    offset 0).  One byte is one palette index, so the NES colour codes
 *    are stored verbatim and the DAC (0x3C8 for the index, 0x3C9 for the
 *    RGB triple) is loaded with the NES palette table.
 *  - A segment addresses only 64 KiB, and the frame buffer plus the
 *    background copy do not fit into one, so the background lives in its
 *    own DOS block and the blitter copies it with a hand written REP
 *    MOVSW.  Turbo C's movedata() and _fmemcpy() are broken in this
 *    install, and a copy must never run across a 64 KiB segment border,
 *    so rows are copied with an explicit segment:offset pair.
 *  - BC_CROP_VIEW shows the 256x200 crop of the original 256x240 NES
 *    screen; the score bar of the original (nametable rows 0-1) is drawn
 *    into the side panels instead.
 *  - The PPU has 64 sprite slots per frame; add_spr() drops what does not
 *    fit instead of corrupting the list.
 *  - The VGA mode has to be restored when the program exits, and the DAC
 *    writes must go to 0x3C8 (writing the index to 0x3C7 reads the DAC
 *    back and leaves a wrong colour behind).
 *  - The NES builds its compact terrain tiles into CHR-RAM at stage
 *    startup; a separate stage bank keeps the title and select artwork
 *    untouched while a stage is loaded.
 */
#include "bc.h"

unsigned char huge *fb = NULL;
static unsigned char huge *bg = NULL;
/* The NES builds its compact terrain tiles into CHR-RAM at stage startup.
 * Keep a separate stage bank so title/select artwork remains untouched. */
static unsigned char stage_chr[8192];
int vid_nes_x = 32;
static int mode13h;
static int out_h = 240;

#define MAX_DIRTY 80
typedef struct { int x, y, w, h; } DirtyRect;
static DirtyRect dirty[MAX_DIRTY];
static int dirty_n;

static unsigned long fb_bytes(void)
{
    return (out_h == 200) ? 64000UL : 76800UL;
}

/* Paint the spare strips left and right of the cropped playfield NES gray.
 * NES coordinates stop at the playfield edges, so only the F1 counter and
 * the console badge share the left strip; keeping both gray gives the
 * cropped view a deliberate panel instead of empty black. */
static void side_fill(unsigned char huge *buf)
{
    int y, x;

    if (vid_nes_x <= 0) return;
    for (y = 0; y < out_h; ++y) {
        unsigned char huge *row = buf + (unsigned long)y * SCR_W;
        for (x = 0; x < vid_nes_x; ++x)
            row[x] = NC_SIDE;
        for (x = vid_nes_x + 256; x < SCR_W; ++x)
            row[x] = NC_SIDE;
    }
}

/* ---------------- left-panel badges ---------------- */
/* Each artwork carries a 32-entry DAC palette (96 bytes) followed by an
 * index bitmap.  The FC console blends into the panel gray; the MS-DOS
 * wordmark is drawn as a small light card. */
#define ICON_PAL_BYTES (SIDE_ICON_COLORS * 3)
#define ICON_BYTES(w, h) (ICON_PAL_BYTES + (w) * (h))
static unsigned char fc_buf[ICON_BYTES(SIDE_ICON_W, SIDE_ICON_H)];
static unsigned char dos_buf[ICON_BYTES(SIDE_DOS_W, SIDE_DOS_H)];
static unsigned char fc_loaded, dos_loaded;

static void icon_dac(const unsigned char *buf, unsigned char code)
{
    int i;

    for (i = 0; i < SIDE_ICON_COLORS; ++i) {
        outportb(0x3C8, (unsigned char)(code + i));
        outportb(0x3C9, (unsigned char)(buf[i * 3] >> 2));
        outportb(0x3C9, (unsigned char)(buf[i * 3 + 1] >> 2));
        outportb(0x3C9, (unsigned char)(buf[i * 3 + 2] >> 2));
    }
}

static void icon_draw(const unsigned char *buf, int x, int y,
                      int w, int h, unsigned char code)
{
    int row, col;

    if (vid_nes_x <= 0) return;
    for (row = 0; row < h; ++row) {
        unsigned char huge *d = fb + (unsigned long)(y + row) * SCR_W + x;
        const unsigned char *s = buf + ICON_PAL_BYTES + row * w;
        for (col = 0; col < w; ++col)
            d[col] = (unsigned char)(code + s[col]);
    }
}

static void icons_load(void)
{
    fc_loaded = data_read(OFF_ICON, fc_buf, sizeof fc_buf) == 0;
    if (fc_loaded) icon_dac(fc_buf, SIDE_ICON_CODE);
    dos_loaded = data_read(OFF_DOS, dos_buf, sizeof dos_buf) == 0;
    if (dos_loaded) icon_dac(dos_buf, SIDE_DOS_CODE);
}

static void icons_draw(void)
{
    if (fc_loaded)
        icon_draw(fc_buf, SIDE_ICON_X, SIDE_ICON_Y,
                  SIDE_ICON_W, SIDE_ICON_H, SIDE_ICON_CODE);
    if (dos_loaded)
        icon_draw(dos_buf, SIDE_DOS_X, SIDE_DOS_Y,
                  SIDE_DOS_W, SIDE_DOS_H, SIDE_DOS_CODE);
}

static int map_y(int y)
{
#ifdef BC_CROP_VIEW
    return y - 20;
#else
    return (vid_nes_x == 0) ? (y * 5) / 6 : y;
#endif
}

#ifdef BC_CROP_VIEW
#define CROP_TOP    20
#define CROP_H      200
#define CROP_DX     32
static int crop_y(int y)
{
    if (y < CROP_TOP || y >= CROP_TOP + CROP_H) return -1;
    return y - CROP_TOP;
}
#endif

/* current background (BG palette) code table: 4 palettes x 4 color codes */
static const unsigned char pal_stage[16] = {
    0x0F, 0x17, 0x06, 0x00,   /* quad0 */
    0x0F, 0x3C, 0x12, 0x12,   /* quad1 */
    0x0F, 0x29, 0x09, 0x0B,   /* quad2 */
    0x0F, 0x00, 0x10, 0x20    /* quad3 */
};
static const unsigned char pal_title[16] = {
    0x0F, 0x16, 0x16, 0x30,
    0x0F, 0x3C, 0x10, 0x16,
    0x0F, 0x29, 0x09, 0x27,
    0x0F, 0x00, 0x10, 0x20
};
static const unsigned char pal_select[16] = {
    0x0F, 0x17, 0x06, 0x00,
    0x0F, 0x3C, 0x10, 0x00,
    0x0F, 0x29, 0x09, 0x00,
    0x0F, 0x00, 0x10, 0x00
};
static const unsigned char *bg_pal = pal_stage;

unsigned char nametab[1024];

/* This Turbo C 3.0's farmalloc is broken (returns 0x0000:0x0004 no matter
 * the size), so allocate through DOS function 48h instead. A single MCB is
 * linear, and huge pointers handle the 64K crossings. */
static unsigned char huge *dos_alloc(unsigned long n)
{
    union REGS r;
    r.h.ah = 0x48;
    r.x.bx = (unsigned int)((n + 15UL) >> 4);
    int86(0x21, &r, &r);
    if (r.x.cflag) return NULL;
    return (unsigned char huge *)MK_FP(r.x.ax, 0);
}

/* Turbo C's _fmemcpy/_fmemset hang on these >64K huge buffers; copy in
 * chunks that never wrap a 64K segment boundary (own rep movsb, see
 * moved(); the TC library movedata() is broken in this install). */
/* Turbo C's library movedata() corrupts these buffers, so copy with our
 * own segment-aware 8086 REP MOVSW/MOVSB implementation. */
static void moved(unsigned int srcseg, unsigned int srcoff,
                  unsigned int dstseg, unsigned int dstoff, unsigned int n)
{
    asm push ds
    asm push si
    asm push di
    asm push bx
    asm mov ax, srcseg
    asm mov ds, ax
    asm mov ax, dstseg
    asm mov es, ax
    asm mov si, srcoff
    asm mov di, dstoff
    asm mov bx, n
#ifdef BC386
    /* 386 build: REP MOVSD halves the loop overhead. The 386SX data path
     * is still 16 bits wide, but each iteration moves four bytes. */
    asm mov cx, bx
    asm shr cx, 2
    asm cld
    asm db 0xF3
    asm db 0x66
    asm db 0xA5            /* rep movsd */
    asm mov cx, bx
    asm and cx, 3
    asm jz moved_done
    asm db 0xF3
    asm db 0xA4            /* rep movsb */
#else
    asm mov cx, bx
    asm shr cx, 1
    asm cld
    asm rep movsw
    asm test bx, 1
    asm jz moved_done
    asm movsb
#endif
moved_done:
    asm pop bx
    asm pop di
    asm pop si
    asm pop ds
}

#ifdef BC_SELFTEST
/* Verify every length 0..48 so both the full-width loop and the byte tail
 * are exercised (the 386 build uses rep movsd plus a rep movsb tail). */
int vid_move_selftest(void)
{
    unsigned char a[64], b[64];
    int n, i;

    for (i = 0; i < 64; ++i) a[i] = (unsigned char)(i * 3 + 1);
    for (n = 0; n <= 48; ++n) {
        for (i = 0; i < 64; ++i) b[i] = 0xA5;
        moved(FP_SEG(a), FP_OFF(a), FP_SEG(b), FP_OFF(b), (unsigned int)n);
        for (i = 0; i < 64; ++i) {
            unsigned char want = (i < n) ? a[i] : 0xA5;
            if (b[i] != want) return 0;
        }
    }
    return 1;
}
#endif

static void xcopy(unsigned char far *dst, unsigned char far *src, unsigned long n)
{
    unsigned long dlin = ((unsigned long)FP_SEG(dst) << 4) + (unsigned long)FP_OFF(dst);
    unsigned long slin = ((unsigned long)FP_SEG(src) << 4) + (unsigned long)FP_OFF(src);

    while (n) {
        unsigned int doff = (unsigned int)(dlin & 0xF);
        unsigned int soff = (unsigned int)(slin & 0xF);
        unsigned int m = (doff > soff) ? doff : soff;
        unsigned long chunk;            /* 32-bit: 0x10000 - m does not fit
                                         * in a 16-bit unsigned int */
        chunk = 0x10000UL - (unsigned long)m;
        if (chunk > 0xFFF0UL) chunk = 0xFFF0UL;
        if (chunk > n) chunk = n;
        moved((unsigned int)(slin >> 4), soff,
              (unsigned int)(dlin >> 4), doff, (unsigned int)chunk);
        dlin += chunk;
        slin += chunk;
        n -= chunk;
    }
}

static void xfill(unsigned char far *dst, unsigned char val, unsigned long n)
{
    static unsigned char xfbuf[1024];
    unsigned long dlin = ((unsigned long)FP_SEG(dst) << 4) + (unsigned long)FP_OFF(dst);
    int i;

    for (i = 0; i < 1024; ++i) xfbuf[i] = val;
    while (n) {
        unsigned int doff = (unsigned int)(dlin & 0xF);
        unsigned int chunk = 1024U;
        if ((unsigned long)chunk > n) chunk = (unsigned int)n;
        moved(FP_SEG((unsigned char far *)xfbuf),
              FP_OFF((unsigned char far *)xfbuf),
              (unsigned int)(dlin >> 4), doff, chunk);
        dlin += chunk;
        n -= chunk;
    }
}

/* NES 2C02 palette: 64 codes, RGB 0..255 (approx; codes used by the game
 * are the verified ones: 00,04,06,09,0A,0B,0C,0F,10,12,16,17,18,1B,20,
 * 27,29,30,38,3B,3C) */
static const unsigned char nes_rgb[64][3] = {
    {117,117,117},{ 39, 27,143},{  0,  0,171},{ 71,  0,159},
    {142,  0,117},{171,  0, 19},{166,  0,  0},{127, 11,  0},
    { 67, 47,  0},{  0, 69,  0},{  0, 81,  0},{  0, 60, 20},
    { 24, 60, 93},{  0,  0,  0},{  0,  0,  0},{  0,  0,  0},
    {190,190,190},{  0,115,239},{ 32, 56,239},{131,  0,243},
    {191,  0,191},{231,  0, 91},{219, 40,  0},{203, 77, 12},
    {138,113,  0},{  0,135,  0},{  0,146, 56},{  0,146, 56},
    {  0, 79, 88},{  0,  0,  0},{  0,  0,  0},{  0,  0,  0},
    {255,255,255},{ 83,184,255},{112,112,255},{199, 89,255},
    {255, 91,255},{255, 85,111},{255,154, 56},{255,154, 56},
    {  0,  0,  0},{130,211, 16},{ 76,145,  0},{  0,138,  0},
    {  0, 91, 32},{  0,  0,  0},{  0,  0,  0},{  0,  0,  0},
    {255,255,255},{169,238,255},{143,158,255},{143,138,255},
    {255,138,255},{255,119,143},{255,231,162},{255,231,162},
    {  0,  0,  0},{178,255,207},{158,255,243},{158,255,243},
    {  0,  0,  0},{  0,  0,  0},{  0,  0,  0},{  0,  0,  0}
};

/* ---------------- runtime stage CHR-RAM ---------------- */
static unsigned char far *bg_pattern(unsigned char tile)
{
    return ((unsigned char far *)stage_chr) + 0x1000U + (unsigned int)tile * 16U;
}

static void stage_tile(int tile, const unsigned char *pat)
{
    int i;
    unsigned char far *p = ((unsigned char far *)stage_chr) + 0x1000U + (unsigned int)tile * 16U;
    for (i = 0; i < 16; ++i) p[i] = pat[i];
}

static void init_stage_chr(void)
{
    /* The ROM's BG pattern table already holds the final terrain graphics:
     * tile 0x01 = top-left brick quarter, 0x02 = top-right, 0x04 = bottom-left,
     * 0x08 = bottom-right, and each combination up to 0x0F equals the bitwise
     * OR of those four quarters.  The stage data stores exactly these mask
     * values, so the ROM graphics must be used unchanged - redrawing them
     * would map the mask bits to the wrong quadrants and leave destroyed
     * bricks looking intact while bullets already pass through them.
     *
     * Only the editor grid is added; the stage data never uses tile 0x23. */
    static const unsigned char grid[16] = {
        0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
        0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00
    };

    xcopy(stage_chr, data_at(0), 8192UL);
    /* The original 0x21 CHR tile is snow.  Keep the editor's water brush on
     * a private tile so it cannot change stage terrain collision semantics. */
    xcopy(bg_pattern(0x24), bg_pattern(0x12), 16);
    xcopy(bg_pattern(0x25), bg_pattern(0x10), 16); /* shovel silver steel */
    stage_tile(0x23, grid);    /* editor grid only */
}

/* ---------------- VBE plumbing ---------------- */
static unsigned char vbe_buf[512];
static unsigned char mi_buf[256];
static unsigned int  saved_mode = 0xFFFF;

static unsigned int rd16(unsigned char far *p)
{
    return (unsigned int)p[0] | ((unsigned int)p[1] << 8);
}

static int vbe_call(unsigned int ax, unsigned int bx, unsigned int cx,
                    unsigned int dx, unsigned char far *buf,
                    unsigned int *outax)
{
    union REGS r;
    struct SREGS s;
    r.x.ax = ax; r.x.bx = bx; r.x.cx = cx; r.x.dx = dx;
    segread(&s);
    if (buf != NULL) {
        s.es = FP_SEG(buf);
        r.x.di = FP_OFF(buf);
    }
    int86x(0x10, &r, &r, &s);
    if (outax != NULL) *outax = r.x.ax;
    return r.x.ax == 0x004F;
}

static void set_bank(unsigned int bank)
{
    union REGS r;
    r.x.ax = 0x4F05;
    r.x.bx = 0;
    r.x.cx = 0;
    r.x.dx = bank;
    int86(0x10, &r, &r);
}

static void set_dac(void)
{
    int i;
    outportb(0x3C8, 0);
    for (i = 0; i < 64; ++i) {
        outportb(0x3C9, (unsigned char)(nes_rgb[i][0] >> 2));
        outportb(0x3C9, (unsigned char)(nes_rgb[i][1] >> 2));
        outportb(0x3C9, (unsigned char)(nes_rgb[i][2] >> 2));
    }
    for (i = 64; i < 256; ++i) {
        outportb(0x3C9, 0);
        outportb(0x3C9, 0);
        outportb(0x3C9, 0);
    }
}

void vid_water_swap(int phase)
{
    /* swap codes 0x3C and 0x12 in the DAC for water shimmer */
    int c1 = 0x3C, c2 = 0x12, i;
    if (phase) { c1 = 0x12; c2 = 0x3C; }
    outportb(0x3C8, (unsigned char)c1);
    for (i = 0; i < 3; ++i) outportb(0x3C9, (unsigned char)(nes_rgb[c2][i] >> 2));
    outportb(0x3C8, (unsigned char)c2);
    for (i = 0; i < 3; ++i) outportb(0x3C9, (unsigned char)(nes_rgb[c1][i] >> 2));
}

int vid_init(void)
{
    unsigned char far *vb = (unsigned char far *)vbe_buf;
    unsigned char far *mi = (unsigned char far *)mi_buf;
    union REGS br;
    unsigned int ax;
    int chosen = -1, chosen_h = 240;

#ifdef BC_CROP_VIEW
    /* GL-5420-friendly test mode: force Mode 13h, keep the 256-pixel NES
     * width at 1:1, center it, and crop 20 lines from top and bottom. */
    mode13h = 1;
    out_h = 200;
    vid_nes_x = CROP_DX;
    br.x.ax = 0x0F00;
    int86(0x10, &br, &br);
    saved_mode = (unsigned int)br.h.al;
    br.x.ax = 0x0013;
    int86(0x10, &br, &br);
#else
    mode13h = 0;
    out_h = 240;
    vid_nes_x = 32;

    /* AH=0Fh works even on adapters with no VBE implementation. */
    br.x.ax = 0x0F00;
    int86(0x10, &br, &br);
    saved_mode = (unsigned int)br.h.al;

    memset(vbe_buf, 0, sizeof(vbe_buf));
    memcpy(vbe_buf, "VBE2", 4);
    if (vbe_call(0x4F00, 0, 0, 0, vb, &ax) && ax == 0x004F) {
        unsigned char far *p = (unsigned char far *)MK_FP(rd16(vb + 0x10), rd16(vb + 0x0E));
        int guard = 0;
        int alt240 = -1, alt200 = -1;
        while (guard++ < 512) {
            unsigned int m = rd16(p);
            unsigned int w, h;
            if (m == 0xFFFF) break;
            p += 2;
            if (!vbe_call(0x4F01, 0, m, 0, mi, &ax) || ax != 0x004F) continue;
            w = rd16(mi + 0x12);
            h = rd16(mi + 0x14);
            if (w == 320 && mi[0x19] == 8) {
                if (h == 240) {
                    if (m == 0x151) { alt240 = (int)m; break; }
                    if (alt240 < 0) alt240 = (int)m;
                } else if (h == 200 && alt200 < 0) {
                    alt200 = (int)m;
                }
            }
        }
        if (alt240 >= 0) { chosen = alt240; chosen_h = 240; }
        else if (alt200 >= 0) { chosen = alt200; chosen_h = 200; }
    }

    if (chosen >= 0) {
        if (vbe_call(0x4F02, (unsigned int)chosen, 0, 0, NULL, &ax) && ax == 0x004F) {
            out_h = chosen_h;
            vid_nes_x = (chosen_h == 240) ? 32 : 0;
        } else {
            chosen = -1;
        }
    }

    /* CL-GD5420 and other VBE 1.x adapters may expose no 320x240 mode.
     * Mode 13h is the baseline 320x200x8 fallback. */
    if (chosen < 0) {
        br.x.ax = 0x0013;
        int86(0x10, &br, &br);
        mode13h = 1;
        out_h = 200;
        vid_nes_x = 0;
    }
#endif

    fb = dos_alloc(76800UL);
    bg = dos_alloc(76800UL);
    if (fb == NULL || bg == NULL) return 1;

    set_dac();
    icons_load();
    init_stage_chr();
    vid_clear(NC_BLACK);
    vid_blit();
    return 0;
}

void vid_done(void)
{
    union REGS r;
    struct SREGS s;
    if (fb != NULL) {
        segread(&s); s.es = FP_SEG(fb);
        r.h.ah = 0x49;
        int86x(0x21, &r, &r, &s);
        fb = NULL;
    }
    if (bg != NULL) {
        segread(&s); s.es = FP_SEG(bg);
        r.h.ah = 0x49;
        int86x(0x21, &r, &r, &s);
        bg = NULL;
    }
    r.x.ax = (saved_mode == 0xFFFF) ? 0x0003 : saved_mode;
    int86(0x10, &r, &r);
}

void vid_clear(unsigned char code)
{
    xfill(fb, code, fb_bytes());
    side_fill(fb);
    icons_draw();
    dirty_n = 0;
}

void vid_copy_bg(void)
{
    xcopy(fb, bg, fb_bytes());
    dirty_n = 0;
}

/* ---------------------------------------------------------------------------
 * The blitter
 * ---------------------------------------------------------------------------
 * Everything that reaches the screen goes through here.  The background is
 * copied segment by segment with our own REP MOVSW because Turbo C's
 * movedata() and _fmemcpy() are broken in this install, and a copy must
 * never cross the 64 KiB segment border.
 */
void vid_blit(void)
{
    if (mode13h) {
        xcopy(MK_FP(0xA000, 0), fb, 64000UL);
        return;
    }
    set_bank(0);
    if (out_h == 240) {
        xcopy(MK_FP(0xA000, 0), fb, 0x10000UL);
        set_bank(1);
        xcopy(MK_FP(0xA000, 0), fb + 0x10000UL, 76800UL - 0x10000UL);
    } else {
        xcopy(MK_FP(0xA000, 0), fb, 64000UL);
    }
}

static int scale_x(int x)
{
    if (x >= 0) return (x * 5) >> 2;
    return -(((-x) * 5 + 3) >> 2);
}

/* Plot in the original 256x240 NES coordinate system. */
void vid_pixel(int x, int y, unsigned char code)
{
    int py;
    if (x < 0 || x >= 256 || y < 0 || y >= 240) return;
#ifdef BC_CROP_VIEW
    py = crop_y(y);
    if (py < 0) return;
    fb[(unsigned long)py * SCR_W + CROP_DX + x] = code;
#else
    py = map_y(y);
    if (vid_nes_x == 0) {
        int p0 = scale_x(x), p1 = scale_x(x + 1), px;
        for (px = p0; px < p1; ++px)
            fb[(unsigned long)py * SCR_W + px] = code;
    } else {
        fb[(unsigned long)py * SCR_W + vid_nes_x + x] = code;
    }
#endif
}

/* NES coordinates cannot reach the spare strip left of the cropped playfield.
 * The F1 frame counter lives there, in physical screen pixels. */
void vid_status_pixel(int x, int y, unsigned char code)
{
    if (x < 0 || x >= vid_nes_x || y < 0 || y >= out_h) return;
    fb[(unsigned long)y * SCR_W + x] = code;
}

/* Blit one 8x8 background CHR tile into the status strip.  The frame counter
 * reuses the HUD digit tiles (0x6E..0x77); every lit pixel is forced white so
 * the number stays legible on the gray panel. */
void vid_status_tile(int x, int y, unsigned char tile)
{
    unsigned char far *p = bg_pattern(tile);
    int r, c;

    for (r = 0; r < 8; ++r) {
        unsigned char lo, hi;
        unsigned long row;
        if (y + r < 0 || y + r >= out_h) continue;
        row = (unsigned long)(y + r) * SCR_W;
        lo = p[r];
        hi = p[8 + r];
        for (c = 0; c < 8; ++c) {
            int px = x + c;
            unsigned char idx;
            if (px < 0 || px >= vid_nes_x) continue;
            idx = (unsigned char)(((lo >> (7 - c)) & 1) |
                                  (((hi >> (7 - c)) & 1) << 1));
            fb[row + px] = idx ? 0x30 : NC_SIDE;
        }
    }
}

static void copy_phys_rect(int x, int y, int w, int h)
{
    int row;
    if (w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > SCR_W) w = SCR_W - x;
    if (y + h > out_h) h = out_h - y;
    if (w <= 0 || h <= 0) return;
    for (row = 0; row < h; ++row) {
        unsigned long slin = (unsigned long)FP_SEG(bg) * 16UL +
                             (unsigned long)FP_OFF(bg) +
#ifdef BC_CROP_VIEW
                             (unsigned long)(y + row) * SCR_W + x;
#else
                             (unsigned long)map_y(y + row) * SCR_W + x;
#endif
        unsigned long dlin = (unsigned long)FP_SEG(fb) * 16UL +
                             (unsigned long)FP_OFF(fb) +
#ifdef BC_CROP_VIEW
                             (unsigned long)(y + row) * SCR_W + x;
#else
                             (unsigned long)map_y(y + row) * SCR_W + x;
#endif
        moved((unsigned int)(slin >> 4), (unsigned int)(slin & 15),
              (unsigned int)(dlin >> 4), (unsigned int)(dlin & 15),
              (unsigned int)w);
    }
}

/* Record a rectangle in NES coordinates for restoration next frame. */
void vid_dirty_rect(int x, int y, int w, int h)
{
    DirtyRect *r;
#ifndef BC_CROP_VIEW
    int p0, p1;
#endif
    if (dirty_n >= MAX_DIRTY || w <= 0 || h <= 0) return;
    r = &dirty[dirty_n++];
#ifdef BC_CROP_VIEW
    r->x = CROP_DX + x;
    r->y = y - CROP_TOP;
    r->w = w;
    r->h = h;
#else
    if (vid_nes_x == 0) {
        p0 = scale_x(x);
        p1 = scale_x(x + w);
    } else {
        p0 = vid_nes_x + x;
        p1 = vid_nes_x + x + w;
    }
    r->x = p0; r->y = y; r->w = p1 - p0; r->h = h;
#endif
}

void vid_begin_frame(void)
{
    int i;
    for (i = 0; i < dirty_n; ++i)
        copy_phys_rect(dirty[i].x, dirty[i].y, dirty[i].w, dirty[i].h);
    dirty_n = 0;
}

void vid_pal_stage(void)  { bg_pal = pal_stage; init_stage_chr(); }
void vid_pal_title(void)  { bg_pal = pal_title; xcopy(stage_chr, data_at(0), 8192UL); }
void vid_pal_select(void) { bg_pal = pal_select; xcopy(stage_chr, data_at(0), 8192UL); }
void vid_pal_credits(void) { bg_pal = pal_stage; xcopy(stage_chr, data_at(0), 8192UL); }

#ifdef BC_SELFTEST
unsigned char far *vid_test_stage_chr(void) { return stage_chr; }
const unsigned char *vid_test_palette(void) { return bg_pal; }
#endif

/* ---------------- background ---------------- */
static void compose_tile(int tx, int ty)
{
    unsigned char t = nametab[ty * 32 + tx];
    unsigned char a = nametab[960 + (ty >> 2) * 8 + (tx >> 2)];
    /* NES attribute byte: bits 0-1 top-left, 2-3 top-right,
     * 4-5 bottom-left, 6-7 bottom-right of the 32x32 pixel block. */
    unsigned char shift = (unsigned char)(((ty & 2) << 1) + (tx & 2));
    unsigned char pal = (unsigned char)((a >> shift) & 3);
    const unsigned char *pl = (t == 0x25) ? (pal_stage + 12) :
                             (bg_pal + pal * 4);
    unsigned char huge *o = bg;
    unsigned char far *p = bg_pattern(t);
    int r, c;

    for (r = 0; r < 8; ++r) {
        unsigned char lo = p[r];
        unsigned char hi = p[8 + r];
        unsigned char huge *orow;
#ifdef BC_CROP_VIEW
        int py = crop_y(ty * 8 + r);
        if (py < 0) continue;
        orow = o + (unsigned long)py * SCR_W;
#else
        orow = o + (unsigned long)map_y(ty * 8 + r) * SCR_W;
#endif
        for (c = 0; c < 8; ++c) {
            unsigned char idx = (unsigned char)(((lo >> (7 - c)) & 1) |
                                (((hi >> (7 - c)) & 1) << 1));
            unsigned char code = idx ? pl[idx] : NC_BLACK;
#ifdef BC_CROP_VIEW
            orow[CROP_DX + tx * 8 + c] = code;
#else
            if (vid_nes_x == 0) {
                int d0 = scale_x(tx * 8 + c);
                int d1 = scale_x(tx * 8 + c + 1);
                int dx;
                for (dx = d0; dx < d1; ++dx) orow[dx] = code;
            } else {
                orow[vid_nes_x + tx * 8 + c] = code;
            }
#endif
        }
    }
}

void bg_compose(void)
{
    int ty, tx;
    xfill(bg, NC_BLACK, fb_bytes());
    side_fill(bg);
    for (ty = 0; ty < 30; ++ty)
        for (tx = 0; tx < 32; ++tx)
            compose_tile(tx, ty);
    vid_copy_bg();
    icons_draw();
}

void bg_load_off(unsigned long off)
{
    if (data_read(off, nametab, 1024) != 0) return;
    bg_compose();
}

void bg_tile(int col, int row)
{
    int x, w;
    if (col < 0 || col > 31 || row < 0 || row > 29) return;
    compose_tile(col, row);
#ifdef BC_CROP_VIEW
    x = CROP_DX + col * 8;
    w = 8;
    copy_phys_rect(x, row * 8 - CROP_TOP, w, 8);
#else
    if (vid_nes_x == 0) {
        x = scale_x(col * 8);
        w = scale_x(col * 8 + 8) - x;
    } else {
        x = vid_nes_x + col * 8;
        w = 8;
    }
    copy_phys_rect(x, row * 8, w, 8);
#endif
}

/* ---------------- sprites ---------------- */
static const unsigned char spr_pal[8][4] = {
    {0x0F, 0x38, 0x18, 0x27},   /* 1P: pale body, dark barrel, green outline */
    {0x0F, 0x0A, 0x1B, 0x3B},
    {0x0F, 0x0C, 0x10, 0x20},
    {0x0F, 0x04, 0x16, 0x20},
    {0x0F, 0x29, 0x09, 0x1B},   /* 2P green */
    {0x0F, 0x00, 0x10, 0x20},
    {0x0F, 0x00, 0x10, 0x20},
    {0x0F, 0x00, 0x10, 0x20}
};

#ifdef BC_SELFTEST
const unsigned char *vid_test_sprite_palette(unsigned char attr)
{
    return spr_pal[attr & 7];
}
#endif

void spr_draw(int x, int y, unsigned char tile, unsigned char attr)
{
    unsigned char table = (tile & 1) ? 0x10 : 0x00;
    unsigned char t0 = (unsigned char)(tile & 0xFE);
    const unsigned char *pl = spr_pal[attr & 7];
    int v, h;

    for (v = 0; v < 16; ++v) {
        int sy = y + v;
        int dy;
        int srcrow = (attr & 0x80) ? (15 - v) : v;
        unsigned char far *chr = data_at(OFF_CHR + (unsigned long)table * 0x100UL +
                                 (unsigned long)(t0 + (srcrow >= 8 ? 1 : 0)) * 16UL);
        unsigned char lo, hi;

        if (sy < 0 || sy >= SCR_H) continue;
        dy = map_y(sy);
#ifdef BC_CROP_VIEW
        if (crop_y(sy) < 0) continue;
#endif
        lo = chr[srcrow & 7];
        hi = chr[8 + (srcrow & 7)];
        for (h = 0; h < 8; ++h) {
            int bit = (attr & 0x40) ? h : (7 - h);
            unsigned char idx = (unsigned char)(((lo >> bit) & 1) |
                                (((hi >> bit) & 1) << 1));
            int p0, p1, px;
            if (idx == 0) continue;
#ifdef BC_CROP_VIEW
            p0 = CROP_DX + x + h;
            p1 = p0 + 1;
#else
            if (vid_nes_x == 0) {
                p0 = scale_x(x + h);
                p1 = scale_x(x + h + 1);
            } else {
                p0 = vid_nes_x + x + h;
                p1 = p0 + 1;
            }
#endif
            for (px = p0; px < p1; ++px) {
                if (px < 0 || px >= SCR_W) continue;
                if ((attr & 0x20) && bg[(unsigned long)dy * SCR_W + px] != NC_BLACK)
                    continue;
                fb[(unsigned long)dy * SCR_W + px] = pl[idx];
            }
        }
    }
}

void spr_render(OAMSpr *oam, int n)
{
    int i;
    for (i = n - 1; i >= 0; --i) {
        vid_dirty_rect(oam[i].x, oam[i].y, 8, 16);
        spr_draw(oam[i].x, oam[i].y, oam[i].tile, oam[i].attr);
    }
}

/* draw one 8x8 CHR table-1 tile with up to 3 colors (palette[0] unused) */
void tile8(int x, int y, unsigned char tile, const unsigned char *palette)
{
    const unsigned char far *p = bg_pattern(tile);
    int r, c;
    for (r = 0; r < 8; ++r) {
        unsigned char lo = p[r];
        unsigned char hi = p[8 + r];
        int sy = y + r;
        int dy;
        if (sy < 0 || sy >= SCR_H) continue;
        dy = map_y(sy);
#ifdef BC_CROP_VIEW
        if (crop_y(sy) < 0) continue;
#endif
        for (c = 0; c < 8; ++c) {
            unsigned char idx = (unsigned char)(((lo >> (7 - c)) & 1) |
                                (((hi >> (7 - c)) & 1) << 1));
            unsigned char code = idx ? palette[idx] : NC_BLACK;
#ifdef BC_CROP_VIEW
            {
                int px = CROP_DX + x + c;
                if (px >= 0 && px < SCR_W)
                    fb[(unsigned long)dy * SCR_W + px] = code;
            }
#else
            if (vid_nes_x == 0) {
                int p0 = scale_x(x + c), p1 = scale_x(x + c + 1), px;
                for (px = p0; px < p1; ++px)
                    if (px >= 0 && px < SCR_W)
                        fb[(unsigned long)dy * SCR_W + px] = code;
            } else {
                int px = vid_nes_x + x + c;
                if (px >= 0 && px < SCR_W)
                    fb[(unsigned long)dy * SCR_W + px] = code;
            }
#endif
        }
    }
}