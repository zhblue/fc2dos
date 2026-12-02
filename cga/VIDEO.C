/* VIDEO.C - CGA 320x200 four-colour backend (mode 4) for the Battle City port
 *
 * A plain CGA card exposes 16 KB of video memory at B800:0000 in mode 4:
 * 320x200 pixels, four colours, four pixels per byte, even scanlines in the
 * first 8 KB and odd scanlines in the second 8 KB.  The game still renders
 * into an 8-bit-per-pixel shadow buffer in conventional memory; vid_blit()
 * packs the four colour indices and copies the result to the card.
 *
 * The shadow buffer keeps the drawing code identical to the VGA build; only
 * the colour tables differ.  CGA colours are fixed, so every NES palette
 * entry is mapped onto one of four indices:
 *
 *   index 0  black            (ground, backdrop)
 *   index 1  green  / cyan    (foliage, water, shadows)
 *   index 2  red    / magenta  (bricks, enemies, red text)
 *   index 3  yellow / white   (highlights, steel, snow, HUD)
 *
 * The hardware palette is switched per screen: palette 0 (green/red/yellow)
 * for the ordinary brick stages, palette 1 (cyan/magenta/white) for the
 * menus, the editor and every stage that contains water or snow.
 */
#include "bc.h"

unsigned char huge *fb = NULL;
static unsigned char huge *bg = NULL;
/* The NES builds its compact terrain tiles into CHR-RAM at stage startup.
 * Keep a separate stage bank so title/select artwork remains untouched. */
static unsigned char stage_chr[8192];
int vid_nes_x = 32;
static int out_h = 200;

/* ---------------- CGA hardware ---------------- */
#define CGA_BASE 0xB800
#define CGA_ROW  80        /* bytes per scanline: 320 pixels / 4 per byte */
#define CGA_ODD  0x2000    /* odd scanlines live in the second 8 KB */
#define CGA_PAL0 0x10      /* green / red / yellow, high intensity */
#define CGA_PAL1 0x30      /* cyan / magenta / white, high intensity */

static unsigned char cga_pal_sel = CGA_PAL1;
static int cga_palette = 1;

/* Screen roles decide the hardware palette. */
#define SCREEN_STAGE  0
#define SCREEN_MENU   1
#define SCREEN_EDITOR 2
static int screen_kind = SCREEN_MENU;

#define MAX_DIRTY 80
typedef struct { int x, y, w, h; } DirtyRect;
static DirtyRect dirty[MAX_DIRTY];
static int dirty_n;

/* Repacking the whole 16 KB screen every frame costs more than the rest of
 * the game on an 8088, so the card is kept in sync byte by byte: every row
 * remembers the range of packed bytes that changed since the last blit. */
#define DIRTY_NONE 0xFF
static unsigned char dirty_lo[200], dirty_hi[200];

static void dirty_mark(int y, int lo, int hi)
{
    if (y < 0 || y >= 200) return;
    if (lo < 0) lo = 0;
    if (hi > 79) hi = 79;
    if (lo > hi) return;
    if (dirty_lo[y] == DIRTY_NONE) {
        dirty_lo[y] = (unsigned char)lo;
        dirty_hi[y] = (unsigned char)hi;
    } else {
        if (lo < dirty_lo[y]) dirty_lo[y] = (unsigned char)lo;
        if (hi > dirty_hi[y]) dirty_hi[y] = (unsigned char)hi;
    }
}

static void dirty_all(void)
{
    int y;
    for (y = 0; y < 200; ++y) {
        dirty_lo[y] = 0;
        dirty_hi[y] = 79;
    }
}

static unsigned long fb_bytes(void)
{
    return 64000UL;
}

/* Select the CGA palette and program the colour select register.  Bit 4
 * raises the intensity, bit 5 picks the palette, bits 0-3 keep the border
 * and the colour 0 background black. */
static void cga_set_palette(int which)
{
    cga_palette = which ? 1 : 0;
    cga_pal_sel = (unsigned char)(cga_palette ? CGA_PAL1 : CGA_PAL0);
    outportb(0x3D9, cga_pal_sel);
}

/* Start the copy close to the vertical retrace so the card is not written
 * while it is scanning out.  The wait is deliberately short: reading the
 * status port is expensive on an emulated card, and a full frame of 16 KB
 * cannot be written inside the retrace window anyway, so the goal is only to
 * avoid the worst of the snow on a real CGA card. */
static void cga_wait_retrace(void)
{
    int guard = 32;
    while (guard-- > 0) {
        if (inportb(0x3DA) & 1) break;
    }
}

/* ---------------- colour helpers ---------------- */
/* NES colours that the game code passes to vid_pixel() for interface text.
 * Everything else is drawn through the palette tables below. */
static unsigned char cga_ui(unsigned char code)
{
    switch (code) {
    case 0x0F:                 /* NES black */
    case 0x00:                 /* CGA backdrop index 0 */
        return 0;
    case 0x16:                 /* red */
    case 0x17:
    case 0x06:
    case 0x27:
    case 0x26:
    case 0x04:
        return 2;
    default:                   /* white and light greys */
        return 3;
    }
}

/* ---------------- left-panel badges ---------------- */
/* Each artwork carries a 32-entry RGB palette followed by an index bitmap.
 * CGA has four colours, so every badge colour is folded onto the closest
 * role: black, foliage, red or white. */
#define ICON_PAL_BYTES (SIDE_ICON_COLORS * 3)
#define ICON_BYTES(w, h) (ICON_PAL_BYTES + (w) * (h))
static unsigned char fc_buf[ICON_BYTES(SIDE_ICON_W, SIDE_ICON_H)];
static unsigned char dos_buf[ICON_BYTES(SIDE_DOS_W, SIDE_DOS_H)];
static unsigned char fc_map[SIDE_ICON_COLORS];
static unsigned char dos_map[SIDE_ICON_COLORS];
static unsigned char fc_loaded, dos_loaded;

/* Fold the 32 badge colours onto the four CGA roles.  The tables are
 * explicit: the console badge keeps its light body with red accents, and the
 * MS-DOS wordmark keeps a white card with black lettering, a red D and a
 * cyan O. */
static const unsigned char fc_roles[32] = {
    3, 3, 3, 3, 3, 3, 2, 2, 3, 2, 3, 3, 2, 2, 3, 3,
    0, 2, 2, 2, 2, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0
};
static const unsigned char dos_roles[32] = {
    3, 3, 3, 3, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 1, 2, 2, 2, 2, 0, 0, 0, 0, 0, 1, 2, 1, 0
};

static void icon_build_map(unsigned char *map, const unsigned char *roles)
{
    int i;
    for (i = 0; i < SIDE_ICON_COLORS; ++i)
        map[i] = roles[i];
}

static void icon_draw(const unsigned char *buf, const unsigned char *map,
                      int x, int y, int w, int h)
{
    int row, col;

    if (vid_nes_x <= 0) return;
    for (row = 0; row < h; ++row) {
        unsigned char huge *d = fb + (unsigned long)(y + row) * SCR_W + x;
        const unsigned char *s = buf + ICON_PAL_BYTES + row * w;
        for (col = 0; col < w; ++col)
            d[col] = map[s[col]];
        dirty_mark(y + row, x >> 2, (x + w - 1) >> 2);
    }
}

static void icons_load(void)
{
    fc_loaded = data_read(OFF_ICON, fc_buf, sizeof fc_buf) == 0;
    if (fc_loaded) icon_build_map(fc_map, fc_roles);
    dos_loaded = data_read(OFF_DOS, dos_buf, sizeof dos_buf) == 0;
    if (dos_loaded) icon_build_map(dos_map, dos_roles);
}

static void icons_draw(void)
{
    if (fc_loaded)
        icon_draw(fc_buf, fc_map, SIDE_ICON_X, SIDE_ICON_Y,
                  SIDE_ICON_W, SIDE_ICON_H);
    if (dos_loaded)
        icon_draw(dos_buf, dos_map, SIDE_DOS_X, SIDE_DOS_Y,
                  SIDE_DOS_W, SIDE_DOS_H);
}

static int crop_y(int y)
{
    if (y < 20 || y >= 220) return -1;
    return y - 20;
}

/* Current background palette tables, four palettes x four colour indices.
 * The values are CGA colour indices, not NES palette codes.
 *
 *   quad 0  brick walls      body, edge and mortar
 *   quad 1  water            bright wave crest over the water body
 *   quad 2  trees            foliage body with bright speckles
 *   quad 3  steel and snow   bright body with a shadowed corner
 */
static const unsigned char pal_stage[16] = {
    0, 2, 2, 3,   /* quad0: red brick body, red edge, bright mortar */
    0, 3, 1, 1,   /* quad1: white wave crest, water body */
    0, 1, 3, 1,   /* quad2: foliage */
    0, 0, 3, 3    /* quad3: steel and snow with a black shadow */
};
static const unsigned char pal_title[16] = {
    0, 2, 2, 3,   /* quad0: red logo, white lettering */
    0, 3, 3, 2,
    0, 1, 1, 2,
    0, 3, 3, 3
};
static const unsigned char pal_select[16] = {
    0, 2, 2, 3,   /* quad0: brick decoration */
    0, 3, 1, 1,
    0, 1, 1, 1,
    0, 0, 3, 3
};
/* The field border tile is a solid block of the mortar colour; on a CGA
 * card it stays black so it frames the playfield. */
static const unsigned char pal_border[4] = {0, 0, 0, 0};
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
    asm mov cx, bx
    asm shr cx, 1
    asm cld
    asm rep movsw
    asm test bx, 1
    asm jz moved_done
    asm movsb
moved_done:
    asm pop bx
    asm pop di
    asm pop si
    asm pop ds
}

#ifdef BC_SELFTEST
/* Verify every length 0..48 so both the full-width loop and the byte tail
 * are exercised. */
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
        unsigned long chunk;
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
     * values, so the ROM graphics must be used unchanged.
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

/* ---------------- mode handling ---------------- */
static unsigned int saved_mode = 0xFFFF;

int vid_init(void)
{
    union REGS br;

    br.x.ax = 0x0F00;
    int86(0x10, &br, &br);
    saved_mode = (unsigned int)br.h.al;
    /* Mode 4: 320x200, four colours, colour burst enabled. */
    br.x.ax = 0x0004;
    int86(0x10, &br, &br);

    fb = dos_alloc(64000UL);
    bg = dos_alloc(64000UL);
    if (fb == NULL || bg == NULL) return 1;

    cga_set_palette(1);
    icons_load();
    init_stage_chr();
    dirty_all();
    vid_clear(0);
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
    unsigned char c = cga_ui(code);
    xfill(fb, c, fb_bytes());
    icons_draw();
    dirty_all();
    dirty_n = 0;
}

void vid_copy_bg(void)
{
    xcopy(fb, bg, fb_bytes());
    icons_draw();
    dirty_all();
    dirty_n = 0;
}

/* Pack the shadow buffer into the interleaved CGA layout and copy it to the
 * card.  Every byte holds four pixels, the leftmost pixel in bits 7-6.
 *
 * The rows are addressed through far pointers: the shadow buffer is one
 * 64 KB segment, so a row never crosses a segment boundary and the inner
 * loop can stay in 16-bit arithmetic. */
void vid_blit(void)
{
    unsigned char far *vram = (unsigned char far *)MK_FP(CGA_BASE, 0);
    int y, j;

    cga_wait_retrace();
    for (y = 0; y < 200; ++y) {
        int lo = dirty_lo[y];
        int hi = dirty_hi[y];
        unsigned char far *s, *d;
        if (lo == DIRTY_NONE) continue;
        s = (unsigned char far *)(fb + (unsigned long)y * SCR_W +
                                  (unsigned long)lo * 4);
        d = vram + ((y & 1) ? CGA_ODD : 0) + (unsigned long)(y >> 1) * CGA_ROW;
        for (j = lo; j <= hi; ++j) {
            unsigned char b = (unsigned char)(((s[0] & 3) << 6) |
                                              ((s[1] & 3) << 4) |
                                              ((s[2] & 3) << 2) |
                                               (s[3] & 3));
            d[j] = b;
            s += 4;
        }
        dirty_lo[y] = DIRTY_NONE;
    }
}

/* Plot in the original 256x240 NES coordinate system. */
void vid_pixel(int x, int y, unsigned char code)
{
    int py;
    if (x < 0 || x >= 256 || y < 0 || y >= 240) return;
    py = crop_y(y);
    if (py < 0) return;
    fb[(unsigned long)py * SCR_W + 32 + x] = cga_ui(code);
    dirty_mark(py, (32 + x) >> 2, (32 + x) >> 2);
}

/* NES coordinates cannot reach the spare strip left of the cropped playfield.
 * The F1 frame counter lives there, in physical screen pixels. */
void vid_status_pixel(int x, int y, unsigned char code)
{
    if (x < 0 || x >= vid_nes_x || y < 0 || y >= out_h) return;
    fb[(unsigned long)y * SCR_W + x] = code;
    dirty_mark(y, x >> 2, x >> 2);
}

/* Blit one 8x8 background CHR tile into the status strip.  The frame counter
 * reuses the HUD digit tiles (0x6E..0x77); every lit pixel uses the
 * brightest CGA colour so the number stays legible. */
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
            fb[row + px] = idx ? 3 : 0;
        }
        dirty_mark(y + r, x >> 2, (x + 7) >> 2);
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
                             (unsigned long)(y + row) * SCR_W + x;
        unsigned long dlin = (unsigned long)FP_SEG(fb) * 16UL +
                             (unsigned long)FP_OFF(fb) +
                             (unsigned long)(y + row) * SCR_W + x;
        moved((unsigned int)(slin >> 4), (unsigned int)(slin & 15),
              (unsigned int)(dlin >> 4), (unsigned int)(dlin & 15),
              (unsigned int)w);
        dirty_mark(y + row, x >> 2, (x + w - 1) >> 2);
    }
}

/* Record a rectangle in NES coordinates for restoration next frame. */
void vid_dirty_rect(int x, int y, int w, int h)
{
    DirtyRect *r;
    if (dirty_n >= MAX_DIRTY || w <= 0 || h <= 0) return;
    r = &dirty[dirty_n++];
    r->x = 32 + x;
    r->y = y - 20;
    r->w = w;
    r->h = h;
}

void vid_begin_frame(void)
{
    int i;
    for (i = 0; i < dirty_n; ++i)
        copy_phys_rect(dirty[i].x, dirty[i].y, dirty[i].w, dirty[i].h);
    dirty_n = 0;
}

/* Water shimmer needs a palette swap, which CGA cannot do per pixel.  The
 * stage palette already separates the wave crest from the water body, so
 * the effect is dropped in this build. */
void vid_water_swap(int phase)
{
    (void)phase;
}

/* Pick the hardware palette for the loaded stage.  Water and snow need the
 * cyan/magenta/white palette; the ordinary brick stages look better with
 * green/red/yellow. */
static void stage_palette(void)
{
    int i;
    int cold = 0;

    if (screen_kind != SCREEN_STAGE) {
        cga_set_palette(1);
        return;
    }
    for (i = 0; i < 960 && !cold; ++i) {
        unsigned char t = nametab[i];
        if (t == 0x12 || t == 0x24 || t == 0x21 || t == 0x22) cold = 1;
    }
    cga_set_palette(cold ? 1 : 0);
}

void vid_pal_stage(void)
{
    bg_pal = pal_stage;
    screen_kind = SCREEN_STAGE;
    init_stage_chr();
}

void vid_pal_title(void)
{
    bg_pal = pal_title;
    screen_kind = SCREEN_MENU;
    cga_set_palette(1);
    xcopy(stage_chr, data_at(0), 8192UL);
}

void vid_pal_select(void)
{
    bg_pal = pal_select;
    screen_kind = SCREEN_MENU;
    cga_set_palette(1);
    xcopy(stage_chr, data_at(0), 8192UL);
}

void vid_pal_credits(void)
{
    bg_pal = pal_stage;
    screen_kind = SCREEN_MENU;
    cga_set_palette(1);
    xcopy(stage_chr, data_at(0), 8192UL);
}

/* The editor shows every terrain type at once, so it always uses the
 * cyan/magenta/white palette where water is blue and snow is white. */
void vid_pal_editor(void)
{
    bg_pal = pal_stage;
    screen_kind = SCREEN_EDITOR;
    cga_set_palette(1);
}

#ifdef BC_SELFTEST
unsigned char far *vid_test_stage_chr(void) { return stage_chr; }
const unsigned char *vid_test_palette(void) { return bg_pal; }
int vid_test_cga_palette(void) { return cga_palette; }
/* RGB values of the four colours currently shown on the card. */
void vid_test_cga_rgb(unsigned char *rgb)
{
    static const unsigned char pal0[12] = {
        0, 0, 0,      85, 255, 85,   255, 85, 85,   255, 255, 85
    };
    static const unsigned char pal1[12] = {
        0, 0, 0,      85, 255, 255,  255, 85, 255,  255, 255, 255
    };
    const unsigned char *src = cga_palette ? pal1 : pal0;
    int i;
    for (i = 0; i < 12; ++i) rgb[i] = src[i];
}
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
    const unsigned char *pl = (t == 0x11) ? pal_border :
                             (t == 0x25) ? (pal_stage + 12) :
                             (bg_pal + pal * 4);
    unsigned char huge *o = bg;
    unsigned char far *p = bg_pattern(t);
    int r, c;

    for (r = 0; r < 8; ++r) {
        unsigned char lo = p[r];
        unsigned char hi = p[8 + r];
        unsigned char huge *orow;
        int py = crop_y(ty * 8 + r);
        if (py < 0) continue;
        orow = o + (unsigned long)py * SCR_W;
        for (c = 0; c < 8; ++c) {
            unsigned char idx = (unsigned char)(((lo >> (7 - c)) & 1) |
                                (((hi >> (7 - c)) & 1) << 1));
            unsigned char code = idx ? pl[idx] : 0;
            orow[32 + tx * 8 + c] = code;
        }
    }
}

void bg_compose(void)
{
    int ty, tx;
    stage_palette();
    xfill(bg, 0, fb_bytes());
    for (ty = 0; ty < 30; ++ty)
        for (tx = 0; tx < 32; ++tx)
            compose_tile(tx, ty);
    vid_copy_bg();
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
    x = 32 + col * 8;
    w = 8;
    copy_phys_rect(x, row * 8 - 20, w, 8);
}

/* ---------------- sprites ---------------- */
/* Sprite palettes in CGA colour indices:
 *   0  1P player      bright body, red barrel, contrasting outline
 *   1  spare
 *   2  enemy         red body with bright trim
 *   3  enemy flash   bright body with red trim
 *   4  2P player     foliage body, bright barrel, red outline
 *   5  items         bright silhouette
 */
static const unsigned char spr_pal[8][4] = {
    {0, 3, 2, 1},   /* 1P: bright body, dark barrel, contrast outline */
    {0, 1, 3, 2},
    {0, 2, 3, 3},   /* enemy */
    {0, 3, 2, 3},   /* enemy flashing */
    {0, 1, 3, 2},   /* 2P green */
    {0, 3, 3, 3},   /* items */
    {0, 3, 2, 1},
    {0, 3, 2, 1}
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

        if (sy < 0 || sy >= 240) continue;
        dy = crop_y(sy);
        if (dy < 0) continue;
        lo = chr[srcrow & 7];
        hi = chr[8 + (srcrow & 7)];
        for (h = 0; h < 8; ++h) {
            int bit = (attr & 0x40) ? h : (7 - h);
            unsigned char idx = (unsigned char)(((lo >> bit) & 1) |
                                (((hi >> bit) & 1) << 1));
            int px;
            if (idx == 0) continue;
            px = 32 + x + h;
            if (px < 0 || px >= SCR_W) continue;
            if ((attr & 0x20) && bg[(unsigned long)dy * SCR_W + px] != 0)
                continue;
            fb[(unsigned long)dy * SCR_W + px] = pl[idx];
        }
        dirty_mark(dy, (32 + x) >> 2, (32 + x + 7) >> 2);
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

/* Draw one 8x8 CHR table-1 tile with up to three colours.  The palette
 * entries are CGA colour indices supplied by the caller. */
void tile8(int x, int y, unsigned char tile, const unsigned char *palette)
{
    const unsigned char far *p = bg_pattern(tile);
    int r, c;
    for (r = 0; r < 8; ++r) {
        unsigned char lo = p[r];
        unsigned char hi = p[8 + r];
        int sy = y + r;
        int dy;
        if (sy < 0 || sy >= 240) continue;
        dy = crop_y(sy);
        if (dy < 0) continue;
        for (c = 0; c < 8; ++c) {
            unsigned char idx = (unsigned char)(((lo >> (7 - c)) & 1) |
                                (((hi >> (7 - c)) & 1) << 1));
            unsigned char code = idx ? palette[idx] : 0;
            {
                int px = 32 + x + c;
                if (px >= 0 && px < SCR_W)
                    fb[(unsigned long)dy * SCR_W + px] = code;
            }
        }
        dirty_mark(dy, (32 + x) >> 2, (32 + x + 7) >> 2);
    }
}
