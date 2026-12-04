/* BC.H - shared declarations, NES constants and the hardware limits
 *
 * ===========================================================================
 * The numbers in here are the original ones, and they are the reason the
 * code looks the way it does
 * ===========================================================================
 *  - The NES playfield is 26x26 tiles of 8 px = 208 px inside a 256x240
 *    screen; the score bar sits in nametable rows 0-1.  PF_X/PF_Y/PF_W
 *    place the field in our VGA view and BC_CROP_VIEW selects the 256x200
 *    crop that the DOS screen shows.
 *  - The PPU allows 64 sprites per frame.  Every sprite list in this
 *    program is bounded by that number.
 *  - The tile codes are the ROM's: 0x00 empty, 0x01..0x0F brick, 0x10 and
 *    0x11 steel, 0x12 water, 0x21 snow, 0x24/0x22 the editor's water and
 *    snow.  brick_mask() and steel_tile() classify them.
 *  - The audio ports are the OPL2's 0x388/0x389; the video port is the
 *    VGA DAC at 0x3C8/0x3C9 and the frame buffer is the 320x200 mode 13h
 *    memory at 0xA0000.
 *  - The key codes are PC set-1 scancodes, which is what INT 9 delivers.
 *  - Turbo C 3.0 is used in the large model: far pointers, 64 KiB per
 *    segment, 16 bit int.  See the header of BCITY.C for the full list of
 *    toolchain limits.
 */
#ifndef BC_H
#define BC_H

#include <dos.h>
#include <conio.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <mem.h>

#define SCR_W 320
#define SCR_H 240
/* Formal view: 256x200 NES pixels, centered in Mode 13h, crop 20 top/bottom. */
#define BC_CROP_VIEW 1
#define NC_BLACK 0x0F
/* The cropped playfield leaves a 32-pixel strip on each side.  Both are
 * painted NES gray so they read as a panel rather than empty black. */
#define NC_SIDE  0x00
/* Audio output label in the side panel: "FX" over "OPL" or "SPK". */
#define FX_LABEL_X 4
#define FX_LABEL_Y 44
#define FX_LABEL_COLOR 0x30
/* FC console badge in the left panel, directly under the F1 counter.
 * The 30x27 bitmap plus its 32-colour DAC palette live at OFF_ICON. */
#define SIDE_ICON_X     1
#define SIDE_ICON_Y     14
#define SIDE_ICON_W     30
#define SIDE_ICON_H     27
#define SIDE_ICON_CODE  0x40
#define SIDE_ICON_COLORS 32
/* MS-DOS wordmark badge in the bottom-left corner of the same panel.
 * It sits flush against the playfield edge so monitors that crop the
 * outer few pixels do not clip it.  Palette codes 0x60..0x7F. */
#define SIDE_DOS_X     6
#define SIDE_DOS_Y     168
#define SIDE_DOS_W     26
#define SIDE_DOS_H     30
#define SIDE_DOS_CODE  0x60
extern int vid_nes_x;
void vid_pixel(int x, int y, unsigned char code);
void vid_status_pixel(int x, int y, unsigned char code);
void vid_status_tile(int x, int y, unsigned char tile);
#ifdef BC_SELFTEST
int vid_move_selftest(void);
#endif

/* scancodes (set 1) */
#define SC_ESC   0x01
#define SC_ENTER 0x1C
#define SC_SPACE 0x39
#define SC_F1    0x3B
#define SC_W     0x11
#define SC_A     0x1E
#define SC_S     0x1F
#define SC_D     0x20
#define SC_J     0x24
#define SC_K     0x25
#define SC_M     0x32
#define SC_U     0x16
#define SC_I     0x17
#define SC_UP    0x48
#define SC_DOWN  0x50
#define SC_LEFT  0x4B
#define SC_RIGHT 0x4D
#define SC_HOME  0x47
#define SC_END   0x4F

typedef struct { unsigned char y, tile, attr, x; } OAMSpr;

/* ---------------- video ---------------- */
extern unsigned char huge *fb;
int  vid_init(void);
void vid_done(void);
void vid_blit(void);
void vid_clear(unsigned char code);
void vid_copy_bg(void);
void vid_begin_frame(void);
void vid_dirty_rect(int x, int y, int w, int h);
void vid_pal_stage(void);
void vid_pal_title(void);
void vid_pal_select(void);
void vid_pal_credits(void);
void vid_water_swap(int phase);
#ifdef BC_SELFTEST
unsigned char far *vid_test_stage_chr(void);
const unsigned char *vid_test_palette(void);
#endif

/* ---------------- data ---------------- */
#define OFF_CHR     0x0000UL
#define OFF_STAGES  0x2000UL
#define OFF_TITLE   0xAC00UL
#define OFF_SELECT  0xB000UL
#define OFF_CREDITS 0xB400UL
/* 32 RGB triples (codes 0x40..0x5F) followed by 30x27 pixel indices. */
#define OFF_ICON    0xB800UL
/* 32 RGB triples (codes 0x60..0x7F) followed by 26x30 pixel indices. */
#define OFF_DOS     0xBB8AUL
unsigned char far *data_at(unsigned long off);
int  data_read(unsigned long off, void far *dst, unsigned int n);
int  data_load(void);
void data_free(void);

/* ---------------- background ---------------- */
extern unsigned char nametab[1024];
void bg_load_off(unsigned long off);
void bg_compose(void);
void bg_tile(int col, int row);

/* ---------------- sprites ---------------- */
void spr_render(OAMSpr *oam, int n);
void spr_draw(int x, int y, unsigned char tile, unsigned char attr);
void tile8(int x, int y, unsigned char tile, const unsigned char *palette);
#ifdef BC_SELFTEST
const unsigned char *vid_test_sprite_palette(unsigned char attr);
#endif

/* ---------------- input ---------------- */
extern volatile unsigned char kb_held[128], kb_prev[128];
void kb_init(void);
void kb_done(void);
void kb_update(void);
int key_pressed(unsigned char sc);
int key_held(unsigned char sc);
int raw_key_pressed(unsigned char sc);
int raw_key_held(unsigned char sc);
#ifdef BC_SELFTEST
void kb_test_key(unsigned char sc, int down);
void kb_test_extended(unsigned char sc);
#endif
/* kb_prev[] holds keys whose make code was seen since the last
 * kb_update(), so short taps are never lost between frames */
#define KB_PRESSED(sc) key_pressed((sc))
#define KB_HELD(sc) key_held((sc))
/* Raw access is used in two-player mode so arrows cannot alias 1P's WASD. */
#define KB_RAW_PRESSED(sc) raw_key_pressed((sc))
#define KB_RAW_HELD(sc) raw_key_held((sc))

/* ---------------- timer ---------------- */
extern volatile unsigned long timer_ticks;
void timer_init(void);
void timer_done(void);
void wait_frame(void);

/* ---------------- sound ---------------- */
void snd_init(void);
void snd_done(void);
void snd_tick(void);
/* Called from the 60 Hz PIT interrupt.  It advances the audio sequencers and
 * drains a bounded number of queued register writes to the OPL chip. */
void snd_isr_tick(void);
void snd_fx(int id);
enum {
    SFX_NONE, SFX_FIRE, SFX_BRICK, SFX_STEEL, SFX_BOOM, SFX_DEATH,
    SFX_ITEMSPAWN, SFX_GRAB, SFX_LIFE, SFX_GAMEOVER, SFX_PAUSE,
    SFX_START, SFX_CLEAR, SFX_BLIP
};
/* Where the effects are played.  Machines without a sound card keep the
 * PC speaker, so the M key only switches between the two on a machine
 * that has an OPL card. */
#define FXB_OPL 0
#define FXB_SPK 1
int  snd_fx_backend(void);
void snd_fx_backend_toggle(void);

/* ---------------- music ---------------- */
void opl_music_write(unsigned char reg, unsigned char val);
int  snd_music_init(void);
void snd_music_done(void);
void snd_music_play(int track);
void snd_music_follow(int track);
void snd_music_stop(void);
void snd_music_tick(void);
#ifdef BC_SELFTEST
void snd_test_trace(int on);
int snd_test_present(void);
int snd_test_opl3(void);
int snd_test_fx_backend(void);
int snd_test_spk_active(void);
unsigned int snd_test_spk_freq(void);
unsigned char snd_test_spk_port(void);
void snd_test_force_no_opl(int on);
int snd_test_fx_active(void);
int snd_test_music_active(void);
unsigned int snd_test_music_frame(void);
int snd_test_music_track(void);
int snd_test_music_count(void);
unsigned long snd_test_music_size(void);
unsigned long snd_test_music_track_size(int track);
int snd_test_music_io_error(void);
int snd_test_music_loaded(int slot);
int snd_test_music_init_count(void);
int snd_test_music_drums(void);
int snd_test_music_drums_dropped(void);
int snd_test_music_loops(void);
unsigned char snd_test_native_reg(unsigned char reg);
unsigned char snd_test_music_value(unsigned char reg, unsigned char val);
unsigned int snd_test_opl_pending(void);
unsigned long snd_test_opl_dropped(void);
void snd_test_opl_flush(void);
#endif

#endif /* BC_H */