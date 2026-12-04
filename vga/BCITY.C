/* BCITY.C - Battle City (NES 1985) MS-DOS port: game core, English ROM
 *
 * ===========================================================================
 * Target machine and toolchain
 * ===========================================================================
 * The build targets a real 8088/8086 in real mode under MS-DOS 6.22 with a
 * VGA card (mode 13h).  Turbo C 3.0 is the only compiler available, and its
 * limits shape the whole file:
 *
 *  - Code generation.  Turbo C 3.0 emits 8086 code by default.  The -1 and
 *    -2 switches would emit 186/286 instructions: they still run on a 386
 *    but break on a real 8088, so they are never used (BUILD86.BAT).
 *  - Data model.  The large model makes every pointer a 16:16 far pointer and
 *    a segment addresses only 64 KiB.  The 208x208 playfield map, the CHR
 *    banks and the frame buffer therefore live in separate segments, and
 *    every copy between them is done by hand - Turbo C's movedata() and
 *    _fmemcpy() are broken in this install (VIDEO.C owns the REP MOVSW
 *    routine, and the copy is split so it never crosses a segment border).
 *  - int is 16 bit.  Everything that can pass 32767 (the score, the sprite
 *    counters, the A* distances) is an unsigned long or an unsigned int.
 *    A 16 bit overflow in a test counter once made a probe report a
 *    negative number, so the counters are widened on purpose.
 *  - No heap in the game loop.  The map, the palettes and the sprite lists
 *    are static; a stage load is the only place that touches the disk.
 *  - stdio is not usable for the stage data: once the frame buffer is
 *    resident the stdio heap cannot hand out its own buffers, so DATA.C
 *    talks to XMS / INT 21h directly.
 *  - The VESA/VGA blitter and the DOS interrupts are all inline assembly
 *    or int86() calls; there is no runtime library dependency beyond the
 *    BIOS.
 *
 * ===========================================================================
 * What the original hardware does, and what this port keeps
 * ===========================================================================
 *  - The NES playfield is 26x26 tiles of 8 px = 208 px (PF_X, PF_Y, PF_W)
 *    inside a 256x240 screen; the score bar lives in nametable rows 0-1.
 *    Our VGA view shows the 256x200 crop of that field (BC_CROP_VIEW) and
 *    moves the status into the side panels.
 *  - The PPU has 64 sprite slots per frame.  The renderer never queues
 *    more than 64 sprites, and the HUD is drawn with sprites exactly the
 *    way the original does it.
 *  - Terrain keeps the original rules: brick (0x01..0x0F) can be shot
 *    away, steel (0x10, 0x11 and the shovel steel 0x25) only by the level
 *    3 upgrade, water (0x12) blocks tanks but not bullets, snow (0x21)
 *    gives the tank momentum, and the editor-only tiles 0x22/0x24 are
 *    treated like their in-game counterparts.
 *  - The eagle sits in the brick ring at cell (12, 24).  That ring is the
 *    only thing between the enemy and our base, which is why the shovel
 *    and the enemy AI care so much about it.
 *
 * ===========================================================================
 * Timing
 * ===========================================================================
 * The PIT interrupt (TIMER.C) ticks at 60 Hz and drives the OPL music
 * stream.  The game logic runs at GAME_LOGIC_PERCENT = 180 steps per
 * second (AI_TICKS_PER_SECOND).  On a slow machine the renderer drops
 * frames instead of letting the logic run away (fps_low), which also caps
 * the number of enemy tanks that stay alive.
 *
 * ===========================================================================
 * The A* planner and the hell mode
 * ===========================================================================
 * The planner works on a 13x13 grid of 16 px cells (ASTAR_GRID) while the
 * map tiles are 8 px, so every cell is tested as a 16 px footprint.  Brick
 * is traversable at a higher cost because the AI can dig, steel and water
 * are impassable, and the ring around our own base is protected.  The hell
 * mode ("BCITY.EXE hell") hands the planner to exactly one enemy tank: it
 * hunts our base with a five shell belt, digs through brick, and walks
 * around steel and water instead of grinding into them.
 */
#include "bc.h"
#include <time.h>
#ifdef BC_SELFTEST
#include <fcntl.h>
#include <io.h>
#include <errno.h>
#endif

#define PF_X 16
#define PF_Y 16
#define PF_W 208
#define PLAYER_MAX 2
#define PLAYER_LIVES 30
/* Five concurrent bullets per tank, two tanks. */
#define PBULLET_MAX 10
#define MAX_TANK_POWER 4     /* pickups above this do not add more bullets */
#define PLAYER_ATTR_P2 4
#define TITLE_IDLE_SECONDS 15
/* Gameplay advances 1.8 times per 60 Hz display/PIT tick.  Audio remains
 * exclusively tied to the unchanged 60 Hz PIT interrupt in TIMER.C. */
#define GAME_LOGIC_PERCENT 180
/* AI safety net: ten real seconds without movement, then ten seconds of
 * random walking before A* is allowed again.  Logic runs at 1.8x video, so
 * 10 seconds is 60 * 180 / 100 = 108 player updates. */
#define AI_TICKS_PER_SECOND (60 * GAME_LOGIC_PERCENT / 100)
#define AI_STALL_TICKS (AI_TICKS_PER_SECOND * 10)
/* A round that runs half a minute without a clear starts losing its brick
 * walls from the top: one 8-pixel field row per second, until all 26 rows
 * have been swept.  A hell round starts after 15 seconds instead.  At 108
 * logic ticks per second the normal sweep starts at 3240 ticks and ends 26
 * seconds later; the counter stops there, well inside a signed 16-bit int. */
#define BRICK_WIPE_TICKS      (30 * AI_TICKS_PER_SECOND)
#define BRICK_WIPE_HELL_TICKS (15 * AI_TICKS_PER_SECOND)
#define BRICK_WIPE_ROWS  26
#define AI_WANDER_TICKS (AI_TICKS_PER_SECOND * 10)
#define ICE_MOMENTUM_MAX 24
#define ICE_MOMENTUM_GAIN 2
#define ICE_SLIDE_STEP 4
/* The route runs on the 16 pixel lattice: every node of the search is an
 * aligned position, so the tank never has to squeeze past a half brick.
 * One node covers a 2x2 block of the 8 pixel cells. */
#define ASTAR_GRID 13
#define ASTAR_CELLS (ASTAR_GRID * ASTAR_GRID)
/* Twice the node count: a route can only visit each node once, so the
 * stored paths always have room to spare. */
#define ASTAR_PATH_MAX (ASTAR_CELLS * 2)
/* Without decrease-key a cell can be queued again after a better path is
 * found.  At most four successful edge relaxations per closed cell occur. */
#define ASTAR_OPEN_MAX (ASTAR_CELLS * 4 + 1)
/* Objective commitment.  An AI tank keeps the objective it already has for
 * at least AI_TARGET_LOCK_FRAMES frames and runs a new objective scan at most
 * every AI_SCAN_FRAMES frames.  One AI frame is one logic update and the
 * logic runs 108 times per second, so 50 frames is about half a second. */
#define AI_TARGET_LOCK_FRAMES 50
#define AI_SCAN_FRAMES 50
#define ASTAR_REPLAN_TICKS 50
#define BASE_THREAT_DIST 64
#define PATH_TARGET_NONE 0
#define PATH_TARGET_ITEM 1
#define PATH_TARGET_ENEMY 2

/* game states */
#define ST_TITLE    0
#define ST_SELECT   1
#define ST_INTRO    2
#define ST_PLAY     3
#define ST_CLEAR    4
#define ST_GAMEOVER 5
#define ST_EDITOR   6

/* ---- ROM tables (extracted from the NES ROM) ---- */
/* enemy composition per stage: basic, fast, power, armor (sum = 20) */
static const unsigned char comp_tab[35][4] = {
    {0x12,0x02,0x00,0x00}, {0x02,0x04,0x00,0x0E}, {0x0E,0x04,0x00,0x02},
    {0x0A,0x05,0x02,0x03}, {0x05,0x02,0x08,0x05}, {0x07,0x02,0x09,0x02},
    {0x03,0x04,0x06,0x07}, {0x07,0x02,0x04,0x07}, {0x06,0x04,0x07,0x03},
    {0x0C,0x02,0x04,0x02}, {0x05,0x06,0x04,0x05}, {0x08,0x06,0x00,0x06},
    {0x08,0x08,0x00,0x04}, {0x0A,0x04,0x00,0x06}, {0x02,0x00,0x0A,0x08},
    {0x10,0x00,0x02,0x02}, {0x02,0x02,0x08,0x08}, {0x04,0x02,0x06,0x08},
    {0x04,0x08,0x04,0x04}, {0x08,0x02,0x02,0x08}, {0x08,0x02,0x06,0x04},
    {0x08,0x06,0x02,0x04}, {0x06,0x00,0x04,0x0A}, {0x04,0x02,0x04,0x0A},
    {0x02,0x08,0x00,0x0A}, {0x06,0x06,0x04,0x04}, {0x02,0x08,0x08,0x02},
    {0x02,0x01,0x0F,0x02}, {0x0A,0x04,0x00,0x06}, {0x04,0x08,0x04,0x04},
    {0x03,0x08,0x06,0x03}, {0x08,0x06,0x02,0x04}, {0x04,0x08,0x04,0x04},
    {0x04,0x0A,0x00,0x06}, {0x04,0x06,0x00,0x0A}
};
/* enemy tank art block per stage/type (0x80/0xA0/0xC0/0xE0) */
static const unsigned char art_tab[35][4] = {
    {0x80,0xA0,0xC0,0xE0}, {0xE0,0xA0,0xC0,0x80}, {0x80,0xA0,0xC0,0xE0},
    {0xC0,0xA0,0x80,0xE0}, {0xC0,0xE0,0x80,0xA0}, {0xC0,0xA0,0x80,0xE0},
    {0x80,0xA0,0xC0,0x80}, {0xC0,0xE0,0xA0,0x80}, {0x80,0xA0,0xC0,0xE0},
    {0x80,0xA0,0xC0,0xE0}, {0xA0,0xE0,0xC0,0xA0}, {0xC0,0xA0,0x80,0xE0},
    {0xC0,0xA0,0x80,0xE0}, {0xC0,0xA0,0x80,0xE0}, {0x80,0xC0,0xA0,0xE0},
    {0x80,0xC0,0xA0,0xE0}, {0xE0,0xA0,0xC0,0x80}, {0xE0,0x80,0xC0,0xA0},
    {0xA0,0xE0,0x80,0xC0}, {0xA0,0x80,0xC0,0xE0}, {0xC0,0xA0,0x80,0xE0},
    {0xA0,0x80,0xC0,0xE0}, {0xE0,0x80,0xC0,0xA0}, {0xC0,0xE0,0xA0,0x80},
    {0xC0,0xA0,0x80,0xE0}, {0xA0,0xE0,0x80,0xC0}, {0xC0,0xE0,0xA0,0x80},
    {0xA0,0xE0,0x80,0xC0}, {0xC0,0xA0,0x80,0xE0}, {0x80,0xA0,0xC0,0xE0},
    {0xC0,0xA0,0xE0,0xC0}, {0xE0,0x80,0xC0,0xA0}, {0xA0,0xE0,0xC0,0xA0},
    {0xC0,0xA0,0x80,0xE0}, {0xC0,0xA0,0x80,0xE0}
};

/* ---- entities ---- */
typedef struct {
    unsigned char dir, anim, animt, moving;
    unsigned char ai_hold;   /* demo: keep heading while a shot opens a lane */
    unsigned char ai_stuck;  /* demo: frames spent blocked while holding */
    unsigned char ai_run;    /* random heading: qpx left of one-cell trial */
    unsigned char ai_detour; /* leave a futile firing lane before replanning */
    unsigned int ai_idle;    /* logic updates since the AI last moved */
    unsigned int ai_random;  /* >0: random-only mode, updates remaining */
    unsigned char ice_dir;   /* snow momentum direction */
    unsigned char ice_q;     /* snow momentum remaining in qpx */
    unsigned char path_target; /* 0 none, 1 item, 2 enemy */
    unsigned char path_enemy;  /* enemy index for PATH_TARGET_ENEMY */
    unsigned char path_tx, path_ty; /* target cell at last replan */
    unsigned int path_len, path_pos, path_age;
    unsigned char target_lock;  /* frames before another objective may be picked */
    unsigned char scan_cool;    /* frames before another objective scan may run */
    unsigned char lock_kind;    /* PATH_TARGET_* of the committed objective */
    unsigned char lock_enemy;   /* enemy index of the committed objective */
    unsigned int path[ASTAR_PATH_MAX];
    unsigned char star;     /* spawn star frames */
    unsigned char respawn;  /* >0: hidden, counts down */
    unsigned char used;     /* still has a tank in this two-player game */
    unsigned int shield;    /* shield frames (helmet lasts 600 frames) */
    unsigned char solid;    /* 0 while the tank still overlaps another one */
    int x, y;               /* quarter pixels, top-left of 16x16 */
} PlayerT;

typedef struct {
    unsigned char used;
    unsigned char type;     /* 0 basic, 1 fast, 2 power, 3 armor */
    unsigned char art;
    unsigned char hp;
    unsigned char carrier;
    unsigned char dir, anim, animt, moving;
    unsigned char star;
    unsigned char ai_t, fire_cd;
    unsigned char ice_dir, ice_q;
    unsigned char hunting;  /* hell mode: this tank owns the base hunt */
    unsigned char solid;    /* 0 while the tank still overlaps another one */
    unsigned char power;    /* items grabbed in hell mode: shell level 0..2 */
    unsigned int shield;    /* helmet grabbed in hell mode: frames */
    unsigned int path_len, path_pos;  /* route slots, up to ASTAR_PATH_MAX */
    unsigned char path_dirty;  /* the route needs a fresh plan */
    unsigned char ai_path[ASTAR_PATH_MAX];
    int x, y;
} EnemyT;

typedef struct { unsigned char used, owner, dir, fast; int x, y; } Bullet;
typedef struct { unsigned char used, kind, t, frame; int x, y; } BoomT;
typedef struct { unsigned char used, type; int x, y; } ItemT;
typedef struct { unsigned char used, ttl, val, tick; int x, y; } PopT;

static PlayerT players[PLAYER_MAX];
static EnemyT en[4];
static Bullet pbul[PBULLET_MAX], ebul[4];
static BoomT booms[8];
static ItemT item;
static PopT pops[4];

/* A* scratch is shared by both AI players; searches are synchronous and each
 * result is copied into the owning player's path before another search. */
static unsigned int astar_g[ASTAR_CELLS];
static unsigned int astar_came[ASTAR_CELLS];
static unsigned int astar_open[ASTAR_OPEN_MAX];
static unsigned int astar_path[ASTAR_CELLS];
static unsigned char astar_closed[ASTAR_CELLS];
/* Steel plates never break under enemy shells: only the star-level-3
 * player may plan a route through them.  The enemy planner clears this. */
static int astar_steel_ok;

static int state, state_t, go_phase;

/* ---- hell mode ---- */
/* "BCITY.EXE hell" gives the A* planner to exactly one enemy tank: the
 * first tank that spawns owns the hunt for the player base and keeps it
 * until it explodes.  The other tanks use the classic AI, so the planner
 * never moves to another tank while the hunter lives. */
#define HELL_NO_HUNTER (-1)
static int hell_mode;
/* "BCITY.EXE hell [stage]" forces the hell mode for any stage; without
 * it every fifth stage is a hell stage on its own. */
static int hell_forced;
static int hell_base_hunter = HELL_NO_HUNTER;
/* The hunter owns a belt of its own: the classic tanks are limited to a
 * single shell in ebul[idx], which would throttle the tank that has to
 * dig through a wall.  Five shells on screen at most, and the repeat is
 * the one our own autofire uses, so a brick row in front of the base
 * goes as fast as it would for a player tank. */
#define HELL_BUL_MAX 5
#define HELL_FIRE_CD 10
/* Self-test only: shells that appeared while hunting. */
static Bullet hbul[HELL_BUL_MAX];
/* Self-test only: how many shells the hunter actually fired. */
static int hbul_count;
static int intro_wait;       /* first stage screen waits for Enter */
static unsigned int game_speed_accum;
static int stage, sel_row, sel_stage = 1;
static unsigned int score, next_life;
static int lives, level;
/* Per-tank pickup upgrades: concurrent bullets = 1 + tank_power.
 * Any item raises it by one (max MAX_TANK_POWER); dying clears it. */
static unsigned char tank_power[PLAYER_MAX];
static int spawn_left, spawned, spawn_timer;
static int comp_left[4];
static int freeze_t, shovel_t;
static int shovel_enemy;      /* hell: the enemy ripped the base ring out */
static int p_frozen_t;        /* hell: an enemy grabbed the clock */
static int base_alive;
static int base_wait;        /* base explosion still playing; defer ending */
static int stage_ticks;      /* logic ticks since the round began */
static int wipe_row;         /* next field row the brick sweep will clear */
static int paused, quit, two_player, p2_active;
static int demo_mode;
static unsigned long title_idle_start;
static unsigned int rng_state = 0x5A5A;
static int gframe;           /* global frame counter */
static int saved_ok;
/* The base occupies (12..13,24..25); its visible enclosure is the top and
 * two side rows.  The bottom edge is the edge of the 26-row playfield. */
static const signed char base_ring[8][2] = {
    {11,23},{12,23},{13,23},{14,23},
    {11,24},{14,24},{11,25},{14,25}
};
static int edit_x, edit_y, edit_brush, edit_repeat, edit_dir;
static int edit_test;
static unsigned char edit_map[1024];
static const unsigned char edit_brushes[24] = {
    0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,0x08,
    0x09,0x0A,0x0B,0x0C,0x0D,0x0E,0x0F,0x10,0x13,
    0x24,0x22,0xC8,0xC9,0xCA,0xCB
};
#define EDIT_GRID 0x23
/* Private shovel tile: normal steel art with the silver palette regardless
 * of the surrounding brick attribute quadrant. */
#define SHOVEL_STEEL 0x25

/* ---- small helpers ---- */
/* Re-seed every game from the DOS calendar clock plus the BIOS tick count.
 * The tick component also distinguishes games started in the same second. */
static void rng_seed_clock(void)
{
    unsigned long now = (unsigned long)time(NULL);
    rng_state = (unsigned int)(now ^ (now >> 16) ^ timer_ticks);
}

static unsigned int rnd(void)
{
    rng_state = rng_state * 31421UL + 6927UL;
    return (unsigned int)((rng_state >> 8) & 0x7FFF);
}

/* ---- frame-rate statistics ---- */
/* The 60 Hz PIT interrupt is the only wall clock available in the game loop,
 * so count completed display frames per 60 ticks.  A rate below ten frames
 * per second makes the demo AI drop A* and every planning tier; the rate
 * must recover above the hysteresis limit before the advanced AI returns. */
#define FPS_WINDOW_TICKS 60U
#define FPS_LOW_LIMIT 10U
#define FPS_RESUME_LIMIT 12U

static unsigned long fps_window_start;
static unsigned int fps_window_frames;
static unsigned int fps_value = 60;
static unsigned char fps_low;
static unsigned char fps_show;        /* F1 overlay */
static unsigned char fps_skip_phase;

static void fps_reset(void)
{
    fps_window_start = timer_ticks;
    fps_window_frames = 0;
    fps_value = 60;
    fps_low = 0;
    fps_skip_phase = 0;
}

/* Called once per completed display loop.  Frames are scaled to a 60-tick
 * second so a slow frame that overshoots the window still yields a usable
 * rate.  Hysteresis (below 10 to degrade, above 12 to resume) stops the AI
 * from flapping when the machine sits near the threshold. */
static void fps_note_frame(void)
{
    unsigned long now = timer_ticks;
    unsigned long elapsed;

    ++fps_window_frames;
    elapsed = now - fps_window_start;
    if (elapsed < FPS_WINDOW_TICKS) return;
    fps_value = (unsigned int)((unsigned long)fps_window_frames * 60UL /
                               elapsed);
    if (fps_value < FPS_LOW_LIMIT) fps_low = 1;
    else if (fps_value >= FPS_RESUME_LIMIT) fps_low = 0;
    fps_window_start = now;
    fps_window_frames = 0;
}

static int any_key_pressed(void)
{
    int i;
    /* F1 toggles the frame counter and M switches the audio output; neither
     * should count as "the player wants to leave the demo". */
    for (i = 1; i < 128; ++i)
        if (i != SC_F1 && i != SC_M && kb_prev[i]) return 1;
    return 0;
}

static void demo_next_stage(void);

static unsigned char brick_mask(unsigned char v)
{
    return (v >= 0x01 && v <= 0x0F) ? v : 0;
}

static int steel_tile(unsigned char v)
{
    return v == 0x10 || v == 0x11 || v == SHOVEL_STEEL;
}

static int water_tile(unsigned char v)
{
    /* Original stage maps use 0x12; 0x24 is the editor-only water brush. */
    return v == 0x12 || v == 0x24;
}

static int snow_tile(unsigned char v)
{
    /* Original stage maps use 0x21; 0x22 is the editor-only snow brush. */
    return v == 0x21 || v == 0x22;
}

static unsigned char tile_at(int tx, int ty)
{
    if (tx < 0 || tx > 25 || ty < 0 || ty > 25) return 0x10;
    return nametab[(ty + 2) * 32 + (tx + 2)];
}

static void set_tile(int tx, int ty, unsigned char v)
{
    nametab[(ty + 2) * 32 + (tx + 2)] = v;
    bg_tile(tx + 2, ty + 2);
}

/* Clear every brick in one 8-pixel field row.  Steel, water, snow and
 * trees keep their original rules; the sweep runs from the top down. */
static void wipe_brick_row(int ty)
{
    int tx;
    for (tx = 0; tx < 26; ++tx)
        if (brick_mask(tile_at(tx, ty)))
            set_tile(tx, ty, 0x00);
}

/* Snow is based on the tile under the tank's center.  Water remains a hard
 * obstacle for tanks, while bullets retain the original pass-through rule. */
static int tank_on_snow(int qx, int qy)
{
    int x = ((qx >> 2) + 8 - PF_X) >> 3;
    int y = ((qy >> 2) + 8 - PF_Y) >> 3;
    return snow_tile(tile_at(x, y));
}

/* ---- HUD ---- */
static void hud_set(int col, int row, unsigned char t)
{
    nametab[row * 32 + col] = t;
    bg_tile(col, row);
}

static void hud_lives(void)
{
    int n = lives < 0 ? 0 : lives;
    hud_set(29, 18, n >= 10 ? (unsigned char)(0x6E + n / 10) : 0x11);
    hud_set(30, 18, (unsigned char)(0x6E + n % 10));
}

static void hud_stage(void)
{
    if (stage < 10) {
        hud_set(29, 25, 0x11);
        hud_set(30, 25, (unsigned char)(0x6E + stage));
    } else {
        hud_set(29, 25, (unsigned char)(0x6E + stage / 10));
        hud_set(30, 25, (unsigned char)(0x6E + stage % 10));
    }
}

static void hud_icons_reset(void)
{
    int k;
    for (k = 0; k < 20; ++k)
        hud_set(29 + (k & 1), 3 + (k >> 1), 0x6A);
}

static void hud_icon_erase(int k)
{
    if (k < 0 || k > 19) return;
    hud_set(29 + (k & 1), 3 + (k >> 1), 0x11);
}

/* ---- collisions ---- */
static int tanks_overlap(int ax, int ay, int bx, int by)
{
    return ax < bx + 64 && bx < ax + 64 && ay < by + 64 && by < ay + 64;
}

static int tank_wall(int qx, int qy)
{
    int px0 = qx >> 2, py0 = qy >> 2;
    int px1 = (qx + 63) >> 2, py1 = (qy + 63) >> 2;
    int tx0, tx1, ty0, ty1, tx, ty;

    if (px0 < PF_X || py0 < PF_Y) return 1;
    if (px1 >= PF_X + PF_W || py1 >= PF_Y + PF_W) return 1;
    tx0 = (px0 - PF_X) >> 3; tx1 = (px1 - PF_X) >> 3;
    ty0 = (py0 - PF_Y) >> 3; ty1 = (py1 - PF_Y) >> 3;
    for (ty = ty0; ty <= ty1; ++ty)
        for (tx = tx0; tx <= tx1; ++tx) {
            unsigned char v = tile_at(tx, ty);
            unsigned char bm = brick_mask(v);
            if (bm || steel_tile(v) || water_tile(v) ||
                (v >= 0xC8 && v <= 0xCB))
                return 1;
        }
    return 0;
}

static int player_active(int idx)
{
    return players[idx].used && players[idx].respawn == 0 &&
           players[idx].star == 0;
}

/* Does the tank at (qx,qy) stand on top of another tank?  Only the tanks
 * that are already on their own count: a tank that is still appearing may
 * overlap everybody. */
static int tank_overlaps_any(int qx, int qy, int is_player, int idx)
{
    int i;
    if (is_player) {
        for (i = 0; i < 4; ++i)
            if (en[i].used && en[i].star == 0 && en[i].solid &&
                tanks_overlap(qx, qy, en[i].x, en[i].y)) return 1;
        for (i = 0; i < PLAYER_MAX; ++i)
            if (i != idx && player_active(i) && players[i].solid &&
                tanks_overlap(qx, qy, players[i].x, players[i].y)) return 1;
    } else {
        for (i = 0; i < PLAYER_MAX; ++i)
            if (player_active(i) && players[i].solid &&
                tanks_overlap(qx, qy, players[i].x, players[i].y)) return 1;
    }
    return 0;
}

/* The spawn rule: a tank that is still appearing ignores the other tanks,
 * and the collision rules start again as soon as it stands on its own. */
/* While the tank is appearing it may stand on any other tank, even on one
 * that is appearing itself, so this check counts every tank on the field.
 */
static int tank_overlaps_spawn(int qx, int qy, int is_player, int idx)
{
    int i;
    if (is_player) {
        for (i = 0; i < 4; ++i)
            if (en[i].used && tanks_overlap(qx, qy, en[i].x, en[i].y))
                return 1;
        for (i = 0; i < PLAYER_MAX; ++i)
            if (i != idx && players[i].used && players[i].respawn == 0 &&
                tanks_overlap(qx, qy, players[i].x, players[i].y)) return 1;
    } else {
        for (i = 0; i < PLAYER_MAX; ++i)
            if (players[i].used && players[i].respawn == 0 &&
                tanks_overlap(qx, qy, players[i].x, players[i].y)) return 1;
        for (i = 0; i < 4; ++i)
            if (i != idx && en[i].used &&
                tanks_overlap(qx, qy, en[i].x, en[i].y)) return 1;
    }
    return 0;
}

/* The spawn rule: a tank that is still appearing does not collide with
 * the other tanks at all, and the collision rules start again as soon as
 * it stands on its own. */
static void tank_update_solid(int is_player, int idx)
{
    if (is_player) {
        PlayerT *p = &players[idx];
        if (p->star) {
            p->solid = tank_overlaps_spawn(p->x, p->y, 1, idx) ? 0 : 1;
        } else {
            p->solid = tank_overlaps_any(p->x, p->y, 1, idx) ? 0 : 1;
        }
    } else {
        EnemyT *e = &en[idx];
        if (e->star) {
            e->solid = tank_overlaps_spawn(e->x, e->y, 0, idx) ? 0 : 1;
        } else {
            e->solid = tank_overlaps_any(e->x, e->y, 0, idx) ? 0 : 1;
        }
    }
}

static int enemy_block_tanks(int qx, int qy, int self, int player_self)
{
    int i;
    /* self is an enemy index, or -1 for a player.  Moving enemies ignore other
     * enemies (same faction may overlap), but no faction may overlap a player.
     * self == -2 is a spawn check and still avoids every tank. */
    if (self >= 0 || self == -2) {
        for (i = 0; i < PLAYER_MAX; ++i)
            if (player_active(i) && players[i].solid &&
                tanks_overlap(qx, qy, players[i].x, players[i].y)) return 1;
    } else if (player_self >= 0) {
        for (i = 0; i < PLAYER_MAX; ++i)
            if (i != player_self && player_active(i) && players[i].solid &&
                tanks_overlap(qx, qy, players[i].x, players[i].y)) return 1;
    }
    for (i = 0; i < 4; ++i) {
        if (i == self || self >= 0) continue;
        /* a tank that is still appearing, or that has not left the overlap
         * yet, is a ghost and does not block anybody */
        if (en[i].used && en[i].star == 0 && en[i].solid &&
            tanks_overlap(qx, qy, en[i].x, en[i].y)) return 1;
    }
    return 0;
}

/* Move a sliding tank without steering it.  A collision cancels momentum,
 * preventing a tank from pushing forever against water, steel or a base. */
static int tank_ice_slide(int *qx, int *qy, int dir, int self, int player_self,
                          unsigned char *ice_q)
{
    int step = ICE_SLIDE_STEP;
    if (step > *ice_q) step = *ice_q;
    while (step-- > 0) {
        int nx = *qx, ny = *qy;
        switch (dir) {
        case 0: --ny; break;
        case 1: --nx; break;
        case 2: ++ny; break;
        default: ++nx; break;
        }
        if (tank_wall(nx, ny) ||
            enemy_block_tanks(nx, ny, self, player_self)) {
            *ice_q = 0;
            return 0;
        }
        *qx = nx; *qy = ny;
        if (*ice_q) --*ice_q;
    }
    return 1;
}

static void tank_ice_gain(unsigned char *ice_dir, unsigned char *ice_q,
                          int dir, int on_snow)
{
    if (!on_snow) {
        *ice_dir = 0;
        *ice_q = 0;
    } else {
        if (*ice_dir != dir) {
            *ice_dir = (unsigned char)dir;
            *ice_q = 0;
        }
        if (*ice_q < ICE_MOMENTUM_MAX) {
            *ice_q = (unsigned char)(*ice_q + ICE_MOMENTUM_GAIN);
        }
    }
}

static int dir_free(int qx, int qy, int dir, int step, int self)
{
    int nx = qx, ny = qy;
    switch (dir) {
    case 0: ny -= step; break;
    case 1: nx -= step; break;
    case 2: ny += step; break;
    default: nx += step; break;
    }
    if (tank_wall(nx, ny)) return 0;
    if (enemy_block_tanks(nx, ny, self, -1)) return 0;
    return 1;
}

/* ---- bullet box helpers (bullet is a 4x4 pixel box stored in qpx) ---- */
static int box_overlap(int ax, int ay, int bx, int by, int extent)
{
    return ax < bx + extent && bx < ax + extent &&
           ay < by + extent && by < ay + extent;
}

/* A bullet is 4x4 pixels (16 qpx), not another 16x16-pixel tank (64 qpx). */
static int bullet_tank_overlap(const Bullet *b, int tx, int ty)
{
    return b->x < tx + 64 && tx < b->x + 16 &&
           b->y < ty + 64 && ty < b->y + 16;
}

/* ---- effects ---- */
static void boom_spawn(int px, int py, int kind)
{
    int i;
    for (i = 0; i < 8; ++i)
        if (!booms[i].used) {
            booms[i].used = 1;
            booms[i].kind = (unsigned char)kind;
            booms[i].t = 0;
            booms[i].frame = 0;
            booms[i].x = px;
            booms[i].y = py;
            return;
        }
}

static void popup_spawn(int px, int py, int val)
{
    int i;
    for (i = 0; i < 4; ++i)
        if (!pops[i].used) {
            pops[i].used = 1;
            pops[i].ttl = 36;
            pops[i].val = (unsigned char)val;
            pops[i].tick = 0;
            pops[i].x = px;
            pops[i].y = py;
            return;
        }
}

/* Explosions and impact sparks are the events that must stay visible.  While
 * one is playing, no display frame is skipped and stage changes wait. */
static int fx_busy(void)
{
    int i;
    for (i = 0; i < 8; ++i)
        if (booms[i].used) return 1;
    for (i = 0; i < 4; ++i)
        if (pops[i].used) return 1;
    return 0;
}

static void update_effects(void)
{
    int i;
    for (i = 0; i < 8; ++i)
        if (booms[i].used) {
            int maxf = booms[i].kind ? 11 : 2;
            ++booms[i].t;
            if (booms[i].t >= maxf * 3) booms[i].used = 0;
            else booms[i].frame = (unsigned char)(booms[i].t / 3);
        }
    for (i = 0; i < 4; ++i)
        if (pops[i].used) {
            if (--pops[i].ttl == 0) pops[i].used = 0;
            else if (++pops[i].tick >= 4) { pops[i].tick = 0; --pops[i].y; }
        }
}

/* Below ten frames per second alternate display frames are skipped so the
 * simulation keeps its speed.  A collision or explosion always renders. */
static int frame_should_skip(void)
{
    if (!fps_low) return 0;
    if (fx_busy()) return 0;
    fps_skip_phase = (unsigned char)!fps_skip_phase;
    return fps_skip_phase;
}

static void add_score(unsigned int v)
{
    score += v;
    if (score >= next_life) {
        next_life += 20000UL;
        if (lives < PLAYER_LIVES) {
            ++lives;
            hud_lives();
            snd_fx(SFX_LIFE);
        }
    }
}

/* ---- player ---- */
static int any_player_used(void)
{
    int i;
    for (i = 0; i < PLAYER_MAX; ++i)
        if (players[i].used) return 1;
    return 0;
}

static void player_respawn_now(int idx)
{
    PlayerT *p = &players[idx];
    p->x = (idx == 0 ? 80 : 144) << 2;
    p->y = 208 << 2;
    p->dir = 0;
    p->anim = 0;
    p->animt = 0;
    p->moving = 0;
    p->ai_hold = 0;
    p->ai_stuck = 0;
    p->ai_run = 0;
    p->ai_detour = 0;
    p->ai_idle = 0;
    p->ai_random = 0;
    p->ice_dir = 0;
    p->ice_q = 0;
    p->path_target = PATH_TARGET_NONE;
    p->path_enemy = 0;
    p->path_tx = p->path_ty = 0;
    p->path_len = p->path_pos = p->path_age = 0;
    p->target_lock = 0;
    p->scan_cool = 0;
    p->lock_kind = PATH_TARGET_NONE;
    p->lock_enemy = 0;
    p->shield = 180;
    p->star = 60;
    p->solid = 0;
    p->respawn = 0;
    p->used = 1;
}

static void player_die(int idx)
{
    PlayerT *p = &players[idx];
    int i;

    boom_spawn(p->x >> 2, p->y >> 2, 1);
    snd_fx(SFX_DEATH);
    p->shield = 0;
    p->star = 0;
    p->respawn = 0;
    level = 0;
    tank_power[idx] = 0;      /* the pickup upgrades die with the tank */
    for (i = 0; i < PBULLET_MAX; ++i)
        if (pbul[i].used && pbul[i].owner == (unsigned char)idx)
            pbul[i].used = 0;
    --lives;
    hud_lives();
    if (lives < 0) {
        p->used = 0;
        if (!any_player_used()) {
            if (demo_mode) {
                demo_next_stage();
            } else {
                state = ST_GAMEOVER;
                go_phase = 1;
                state_t = 110;
                snd_music_play(1);    /* original "Game Over" theme */
            }
        }
    } else {
        p->respawn = 90;
    }
}

static int pbullets_used(int owner)
{
    int i, n = 0;
    for (i = 0; i < PBULLET_MAX; ++i)
        if (pbul[i].used && pbul[i].owner == (unsigned char)owner) ++n;
    return n;
}

static void player_fire(int idx)
{
    PlayerT *p = &players[idx];
    int i, maxb = 1 + tank_power[idx];

    if (pbullets_used(idx) >= maxb) return;
    for (i = 0; i < PBULLET_MAX; ++i)
        if (!pbul[i].used) {
            pbul[i].used = 1;
            pbul[i].owner = (unsigned char)idx;
            pbul[i].dir = p->dir;
            pbul[i].fast = (unsigned char)(level >= 1);
            pbul[i].x = p->x + 24;
            pbul[i].y = p->y + 24;
            snd_fx(SFX_FIRE);
            return;
        }
}

/* Snap at most one pixel onto the 8-pixel lane grid, but only when the whole
 * tank fits and no opposing tank occupies the destination.  Returns nonzero
 * only when it actually moved the tank sideways. */
static int player_align_lane(int idx, int dir)
{
    PlayerT *p = &players[idx];
    int vertical = (dir == 0 || dir == 2);
    int coord = vertical ? p->x : p->y;
    int t = ((coord + 16) >> 5) << 5;
    int qx, qy;

    if (t == coord || abs(t - coord) > 4) return 0;
    qx = vertical ? t : p->x;
    qy = vertical ? p->y : t;
    if (tank_wall(qx, qy) || enemy_block_tanks(qx, qy, -1, idx)) return 0;
    if (vertical) p->x = t;
    else p->y = t;
    return 1;
}

static int enemy_align_lane(EnemyT *e, int self)
{
    int vertical = (e->dir == 0 || e->dir == 2);
    int coord = vertical ? e->x : e->y;
    int t = ((coord + 16) >> 5) << 5;
    int qx, qy;

    if (t == coord || abs(t - coord) > 4) return 0;
    qx = vertical ? t : e->x;
    qy = vertical ? e->y : t;
    if (tank_wall(qx, qy) || enemy_block_tanks(qx, qy, self, -1)) return 0;
    if (vertical) e->x = t;
    else e->y = t;
    return 1;
}

static int enemy_dir_free(const EnemyT *e, int dir, int self)
{
    int vertical = (dir == 0 || dir == 2);
    int coord = vertical ? e->x : e->y;
    int t = ((coord + 16) >> 5) << 5;
    int nx = e->x, ny = e->y;
    int qx, qy;

    switch (dir) {
    case 0: ny -= 8; break;
    case 1: nx -= 8; break;
    case 2: ny += 8; break;
    default: nx += 8; break;
    }
    if (t != coord && abs(t - coord) <= 4) {
        if (vertical) nx = t;
        else ny = t;
    }
    qx = nx; qy = ny;
    return !tank_wall(qx, qy) && !enemy_block_tanks(qx, qy, self, -1);
}

/* Demo navigation uses the same collision rules as player movement, including
 * the other player, so the two AI tanks do not choose the same blocked lane. */
static int demo_dir_free_idx(int idx, int dir, int step)
{
    int nx = players[idx].x, ny = players[idx].y;
    switch (dir) {
    case 0: ny -= step; break;
    case 1: nx -= step; break;
    case 2: ny += step; break;
    default: nx += step; break;
    }
    return !tank_wall(nx, ny) &&
           !(players[idx].solid && enemy_block_tanks(nx, ny, -1, idx));
}

/* The teammate is not terrain.  Check the very next quarter pixel so actual
 * contact is recognized before the movement loop pushes into the other tank. */
static int demo_friendly_dir(int idx, int dir)
{
    int nx = players[idx].x, ny = players[idx].y;
    int other = idx ^ 1;

    switch (dir) {
    case 0: --ny; break;
    case 1: --nx; break;
    case 2: ++ny; break;
    default: ++nx; break;
    }
    return player_active(other) &&
           tanks_overlap(nx, ny, players[other].x, players[other].y);
}

/* Ray stepping uses the same terrain types that stop a bullet, so an enemy
 * behind bricks/steel/base is never mistaken for a visible target. */
static int demo_visible_enemy_dir(const PlayerT *p, int dir)
{
    int x = (p->x >> 2) + 8, y = (p->y >> 2) + 8;
    int distance;

    for (distance = 2; distance < PF_W; distance += 2) {
        unsigned char v;
        int i;
        switch (dir) {
        case 0: --y; break;
        case 1: --x; break;
        case 2: ++y; break;
        default: ++x; break;
        }
        if (x < PF_X || y < PF_Y ||
            x >= PF_X + PF_W || y >= PF_Y + PF_W) return 0;
        v = tile_at((x - PF_X) >> 3, (y - PF_Y) >> 3);
        if (brick_mask(v) || steel_tile(v) || (v >= 0xC8 && v <= 0xCB))
            return 0;
        for (i = 0; i < 4; ++i) {
            int ex, ey;
            if (!en[i].used || en[i].star) continue;
            ex = en[i].x >> 2; ey = en[i].y >> 2;
            if (x >= ex && x < ex + 16 && y >= ey && y < ey + 16)
                return 1;
        }
    }
    return 0;
}

static int demo_visible_enemy(const PlayerT *p)
{
    return demo_visible_enemy_dir(p, p->dir);
}

static int demo_find_enemy_dir(const PlayerT *p)
{
    int i;
    for (i = 0; i < 4; ++i) {
        int dir = (p->dir + i) & 3;
        if (demo_visible_enemy_dir(p, dir)) return dir;
    }
    return -1;
}

/* Return the distance to the first bullet-stopping terrain and its kind:
 * 1 brick, 2 steel, 3 base/other solid. */
static int demo_wall_ahead(const PlayerT *p, int dir, int maxdist, int *kind)
{
    int px = p->x >> 2, py = p->y >> 2;
    int distance;

    *kind = 0;
    for (distance = 2; distance <= maxdist; distance += 2) {
        int x0 = px, x1 = px + 15, y0 = py, y1 = py + 15;
        int tx0, tx1, ty0, ty1, tx, ty;
        switch (dir) {
        case 0: y0 = y1 = py - distance; break;
        case 1: x0 = x1 = px - distance; break;
        case 2: y0 = y1 = py + 15 + distance; break;
        default: x0 = x1 = px + 15 + distance; break;
        }
        if (x0 < PF_X || y0 < PF_Y ||
            x1 >= PF_X + PF_W || y1 >= PF_Y + PF_W) {
            *kind = 2;
            return distance;
        }
        tx0 = (x0 - PF_X) >> 3; tx1 = (x1 - PF_X) >> 3;
        ty0 = (y0 - PF_Y) >> 3; ty1 = (y1 - PF_Y) >> 3;
        for (ty = ty0; ty <= ty1; ++ty) {
            for (tx = tx0; tx <= tx1; ++tx) {
                unsigned char v = tile_at(tx, ty);
                if (brick_mask(v)) { *kind = 1; return distance; }
                if (steel_tile(v)) { *kind = 2; return distance; }
                if ((v >= 0xC8 && v <= 0xCB) || water_tile(v)) {
                    *kind = 3;
                    return distance;
                }
            }
        }
    }
    return -1;
}

static int demo_wall_destructible(int kind)
{
    return kind == 1 || (kind == 2 && level >= 3);
}

/* Only bricks within two 8-pixel cells of the base are protected.  This is a
 * geometric distance check, not a line-of-sight or same-lane check: bricks
 * farther away on the same row/column are still shot. */
static int demo_brick_near_base(const PlayerT *p, int dir, int distance)
{
    int px = p->x >> 2, py = p->y >> 2;
    int x0 = px, x1 = px + 15, y0 = py, y1 = py + 15;
    int tx0, tx1, ty0, ty1, tx, ty;

    if (!base_alive) return 0;
    switch (dir) {
    case 0: y0 = y1 = py - distance; break;
    case 1: x0 = x1 = px - distance; break;
    case 2: y0 = y1 = py + 15 + distance; break;
    default: x0 = x1 = px + 15 + distance; break;
    }
    if (x0 < PF_X || y0 < PF_Y ||
        x1 >= PF_X + PF_W || y1 >= PF_Y + PF_W) return 0;
    tx0 = (x0 - PF_X) >> 3; tx1 = (x1 - PF_X) >> 3;
    ty0 = (y0 - PF_Y) >> 3; ty1 = (y1 - PF_Y) >> 3;
    for (ty = ty0; ty <= ty1; ++ty) {
        for (tx = tx0; tx <= tx1; ++tx) {
            int bx0, by0, bx1, by1, dx, dy;
            if (!brick_mask(tile_at(tx, ty))) continue;
            bx0 = PF_X + tx * 8; bx1 = bx0 + 7;
            by0 = PF_Y + ty * 8; by1 = by0 + 7;
            dx = bx1 < 112 ? 112 - bx1 : (bx0 > 127 ? bx0 - 127 : 0);
            dy = by1 < 208 ? 208 - by1 : (by0 > 223 ? by0 - 223 : 0);
            if (dx * dx + dy * dy < 16 * 16) return 1;
        }
    }
    return 0;
}

static int demo_wall_safe_to_shoot(const PlayerT *p, int dir, int distance,
                                   int kind)
{
    return kind != 1 || !demo_brick_near_base(p, dir, distance);
}

/* ---- A* demo navigation ---- */
static void demo_path_clear(PlayerT *p)
{
    p->path_target = PATH_TARGET_NONE;
    p->path_enemy = 0;
    p->path_tx = p->path_ty = 0;
    p->path_len = p->path_pos = p->path_age = 0;
}

/* A target belongs to the first AI that locks a valid route to it.  The other
 * tank skips that enemy/item and either finds another route or walks randomly. */
static int demo_target_claimed(int idx, int kind, int enemy_idx, int tx, int ty)
{
    int other = idx ^ 1;
    PlayerT *q = &players[other];

    if (!p2_active && !two_player) return 0;
    if (!q->used || q->star || q->respawn || !q->path_len) return 0;
    if (q->path_target != kind) return 0;
    if (kind == PATH_TARGET_ENEMY) return q->path_enemy == enemy_idx;
    if (kind == PATH_TARGET_ITEM) return q->path_tx == tx && q->path_ty == ty;
    return 0;
}

static int demo_random_free_dir(int idx, int avoid)
{
    int start = (int)(rnd() & 3), i;
    for (i = 0; i < 4; ++i) {
        int d = (start + i) & 3;
        if (d != avoid && demo_dir_free_idx(idx, d, 5)) return d;
    }
    return -1;
}

/* Leave a failed firing lane immediately and commit to another heading for a
 * short detour, so the next A* replan cannot turn straight back into the wall. */
static int demo_escape_stuck(int idx)
{
    PlayerT *p = &players[idx];
    int dir;

    demo_path_clear(p);
    p->ai_hold = 0;
    p->ai_stuck = 0;
    dir = demo_random_free_dir(idx, p->dir);
    if (dir < 0) return -1;
    p->ai_detour = 24;
    p->dir = (unsigned char)dir;
    p->ai_run = 32;
    return dir;
}

/* Bumping the teammate cancels the route at once: take a random open heading
 * and commit to it, instead of pressing into the other tank until a timer
 * expires.  The short detour gives the pair time to separate. */
static int demo_flee_friendly(int idx, int *fire)
{
    PlayerT *p = &players[idx];
    int dir;

    *fire = 0;
    demo_path_clear(p);
    p->ai_hold = 0;
    p->ai_stuck = 0;
    p->ai_run = 0;
    dir = demo_random_free_dir(idx, -1);
    if (dir < 0) return -1;
    p->ai_detour = 24;
    p->dir = (unsigned char)dir;
    p->ai_run = 32;
    return dir;
}

/* ---------------------------------------------------------------------------
 * The cost table of the planner
 * ---------------------------------------------------------------------------
 * The map tiles are 8 px, but a tank is 16 px wide, so every cell of the
 * 13x13 grid is tested as a 16 px footprint (two by two tiles).  The cost
 * rules follow the original game:
 *   brick   passable, but with a higher cost: the AI opens the way with a
 *           shell instead of walking around, which is what the enemy tanks
 *           do in the original.
 *   steel   impassable for everybody but the level 3 player.  Enemy shells
 *           cannot break steel, so the enemy planner must never route
 *           through it - otherwise the tank drives into the plate and
 *           fires at it forever.  astar_steel_ok carries that distinction.
 *   water   impassable for tanks, and bullets pass over it.
 *   base    the ring around our own base is protected: no planner routes
 *           through it, the hunter has to come in from the open side.
 * --------------------------------------------------------------------------- */
/* A* uses 8x8 cells but every move is checked as a 16x16 tank footprint.
 * Bricks are traversable at a higher cost so the AI can open a route; steel
 * becomes traversable only with the original star-level-3 upgrade. */
static int demo_protected_brick_tile(int tx, int ty)
{
    int x0 = PF_X + tx * 8, y0 = PF_Y + ty * 8;
    int dx, dy;

    if (!base_alive) return 0;
    dx = x0 + 7 < 112 ? 112 - (x0 + 7) : (x0 > 127 ? x0 - 127 : 0);
    dy = y0 + 7 < 208 ? 208 - (y0 + 7) : (y0 > 223 ? y0 - 223 : 0);
    return dx * dx + dy * dy < 16 * 16;
}

static int astar_tile_cost(int tx, int ty)
{
    int x, y, cost = 1;

    if (tx < 0 || tx >= 26 || ty < 0 || ty >= 26) return 0;
    for (y = 0; y < 2; ++y) {
        for (x = 0; x < 2; ++x) {
            unsigned char v = tile_at(tx + x, ty + y);
            if (brick_mask(v)) {
                if (demo_protected_brick_tile(tx + x, ty + y)) return 0;
                if (cost < 8) cost = 8;
            } else if (steel_tile(v)) {
                if (demo_protected_brick_tile(tx + x, ty + y)) return 0;
                if (!astar_steel_ok) return 0;
                if (cost < 12) cost = 12;
            } else if (water_tile(v) || (v >= 0xC8 && v <= 0xCB)) {
                return 0;
            }
        }
    }
    return cost;
}

static unsigned int astar_heuristic(unsigned int cell, int tx, int ty)
{
    int x = (int)(cell % ASTAR_GRID), y = (int)(cell / ASTAR_GRID);
    unsigned int dx = (unsigned int)(x > tx ? x - tx : tx - x);
    unsigned int dy = (unsigned int)(y > ty ? y - ty : ty - y);
    return dx + dy;
}

static int astar_less(unsigned int a, unsigned int b, int tx, int ty)
{
    unsigned int fa = astar_g[a] + astar_heuristic(a, tx, ty);
    unsigned int fb = astar_g[b] + astar_heuristic(b, tx, ty);
    return fa < fb || (fa == fb && astar_heuristic(a, tx, ty) <
                                  astar_heuristic(b, tx, ty));
}

static int astar_push(unsigned int *heap, int *count, unsigned int cell,
                      int tx, int ty)
{
    int i;
    if (*count >= ASTAR_OPEN_MAX) return 0;
    i = (*count)++;
    while (i > 0) {
        int parent = (i - 1) >> 1;
        if (!astar_less(cell, heap[parent], tx, ty)) break;
        heap[i] = heap[parent];
        i = parent;
    }
    heap[i] = cell;
    return 1;
}

static unsigned int astar_pop(unsigned int *heap, int *count, int tx, int ty)
{
    unsigned int top = heap[0], last;
    int i = 0;

    --*count;
    if (*count == 0) return top;
    last = heap[*count];
    while (1) {
        int child = i * 2 + 1;
        if (child >= *count) break;
        if (child + 1 < *count &&
            astar_less(heap[child + 1], heap[child], tx, ty)) ++child;
        if (!astar_less(heap[child], last, tx, ty)) break;
        heap[i] = heap[child];
        i = child;
    }
    heap[i] = last;
    return top;
}

/* Return one shortest path including its start cell.  All storage is static
 * and bounded; no DOS allocation or disk access occurs in the game loop. */
static int pathfind_xy(int px, int py, int tx, int ty, unsigned int *out,
                       unsigned int *out_len, unsigned int *out_cost)
{
    unsigned int start, goal, cur, best_cost = 0;
    int sx = ((px >> 2) - PF_X) >> 3;
    int sy = ((py >> 2) - PF_Y) >> 3;
    int gx, gy;
    int open_n = 1, steps = 0, found = 0, n, i;

    if (sx < 0) sx = 0;
    if (sy < 0) sy = 0;
    if (sx > 25) sx = 25;
    if (sy > 25) sy = 25;
    if (tx < 0 || tx >= 26 || ty < 0 || ty >= 26) return 0;
    /* Start and goal are rounded onto the 16 pixel lattice: the aligned cell
     * that covers them is the position the tank can actually reach. */
    gx = tx >> 1;
    gy = ty >> 1;
    sx >>= 1;
    sy >>= 1;
    if (!astar_tile_cost(gx * 2, gy * 2)) return 0;
    start = (unsigned int)(sy * ASTAR_GRID + sx);
    goal = (unsigned int)(gy * ASTAR_GRID + gx);

    memset(astar_came, 0xFF, sizeof(astar_came));
    memset(astar_closed, 0, sizeof(astar_closed));
    astar_came[start] = start;
    astar_g[start] = 0;
    astar_open[0] = start;

    while (open_n > 0 && steps++ < ASTAR_CELLS * 4) {
        int cx, cy, d;
        cur = astar_pop(astar_open, &open_n, gx, gy);
        if (astar_closed[cur]) continue;
        if (cur == goal) {
            found = 1;
            best_cost = astar_g[cur];
            break;
        }
        astar_closed[cur] = 1;
        cx = (int)(cur % ASTAR_GRID);
        cy = (int)(cur / ASTAR_GRID);
        for (d = 0; d < 4; ++d) {
            int nx = cx, ny = cy, move_cost;
            unsigned int next, ng;
            switch (d) {
            case 0: --ny; break;
            case 1: --nx; break;
            case 2: ++ny; break;
            default: ++nx; break;
            }
            if (nx < 0 || nx >= ASTAR_GRID ||
                ny < 0 || ny >= ASTAR_GRID) continue;
            move_cost = astar_tile_cost(nx * 2, ny * 2);
            if (!move_cost) continue;
            next = (unsigned int)(ny * ASTAR_GRID + nx);
            if (astar_closed[next]) continue;
            ng = astar_g[cur] + (unsigned int)move_cost;
            if (astar_came[next] == 0xFFFFU || ng < astar_g[next]) {
                astar_came[next] = cur;
                astar_g[next] = ng;
                if (!astar_push(astar_open, &open_n, next, gx, gy)) return 0;
            }
        }
    }
    if (!found) return 0;

    n = 0;
    cur = goal;
    while (cur != start && n < ASTAR_PATH_MAX) {
        astar_path[n++] = cur;
        cur = astar_came[cur];
    }
    if (cur != start) return 0;
    astar_path[n++] = start;
    for (i = 0; i < n / 2; ++i) {
        unsigned int tmp = astar_path[i];
        astar_path[i] = astar_path[n - 1 - i];
        astar_path[n - 1 - i] = tmp;
    }
    for (i = 0; i < n; ++i) out[i] = astar_path[i];
    *out_len = (unsigned int)n;
    *out_cost = best_cost;
    return 1;
}

static int demo_pathfind(int idx, int tx, int ty, unsigned int *out,
                         unsigned int *out_len, unsigned int *out_cost)
{
    PlayerT *p = &players[idx];
    /* only the level 3 upgrade breaks steel; everyone else goes around */
    astar_steel_ok = (level >= 3);
    return pathfind_xy(p->x, p->y, tx, ty, out, out_len, out_cost);
}

static int demo_visible_enemy_index_dir(const PlayerT *p, int dir, int target)
{
    int x = (p->x >> 2) + 8, y = (p->y >> 2) + 8;
    int distance;

    for (distance = 2; distance < PF_W; distance += 2) {
        unsigned char v;
        int i;
        switch (dir) {
        case 0: --y; break;
        case 1: --x; break;
        case 2: ++y; break;
        default: ++x; break;
        }
        if (x < PF_X || y < PF_Y ||
            x >= PF_X + PF_W || y >= PF_Y + PF_W) return 0;
        v = tile_at((x - PF_X) >> 3, (y - PF_Y) >> 3);
        if (brick_mask(v) || steel_tile(v) || (v >= 0xC8 && v <= 0xCB))
            return 0;
        for (i = 0; i < 4; ++i) {
            int ex, ey;
            if (!en[i].used || en[i].star || (target >= 0 && i != target))
                continue;
            ex = en[i].x >> 2;
            ey = en[i].y >> 2;
            if (x >= ex && x < ex + 16 && y >= ey && y < ey + 16)
                return 1;
        }
    }
    return 0;
}

static int demo_enemy_visible_dir(const PlayerT *p, int enemy_idx)
{
    int i;
    for (i = 0; i < 4; ++i)
        if (demo_visible_enemy_index_dir(p, i, enemy_idx)) return i;
    return -1;
}

static int demo_base_threat(int idx)
{
    int i, best = -1;
    unsigned int best_dist = 0xFFFFU;

    if (!base_alive) return -1;
    for (i = 0; i < 4; ++i) {
        int ex, ey, dx, dy;
        unsigned int dist;
        if (!en[i].used || en[i].star) continue;
        if (demo_target_claimed(idx, PATH_TARGET_ENEMY, i, 0, 0)) continue;
        ex = (en[i].x >> 2) + 8;
        ey = (en[i].y >> 2) + 8;
        dx = ex > 120 ? ex - 120 : 120 - ex;
        dy = ey > 216 ? ey - 216 : 216 - ey;
        if (dx + dy > BASE_THREAT_DIST) continue;
        dist = (unsigned int)(dx * dx + dy * dy);
        if (best < 0 || dist < best_dist) {
            best = i;
            best_dist = dist;
        }
    }
    return best;
}

static void demo_enemy_cell(int idx, int *tx, int *ty)
{
    *tx = ((en[idx].x >> 2) - PF_X) >> 3;
    *ty = ((en[idx].y >> 2) - PF_Y) >> 3;
}

static int demo_plan_target(int idx, int kind, int enemy_idx, int tx, int ty)
{
    PlayerT *p = &players[idx];
    unsigned int len, cost;
    int replan = 0;

    if (demo_target_claimed(idx, kind, enemy_idx, tx, ty)) {
        demo_path_clear(p);
        return 0;
    }
    if (p->path_target != kind ||
        (kind == PATH_TARGET_ENEMY && p->path_enemy != enemy_idx) ||
        (kind == PATH_TARGET_ITEM &&
         (p->path_tx != tx || p->path_ty != ty)) || p->path_len == 0)
        replan = 1;
    if (kind == PATH_TARGET_ENEMY && !replan) {
        int cx, cy;
        demo_enemy_cell(enemy_idx, &cx, &cy);
        /* The route is rebuilt only every AI_SCAN_FRAMES frames, so a moving
         * enemy cannot make the tank replan on every single update. */
        if ((cx != p->path_tx || cy != p->path_ty) &&
            p->path_age >= AI_SCAN_FRAMES) replan = 1;
    }
    if (p->path_age >= AI_SCAN_FRAMES) replan = 1;
    if (!replan) {
        ++p->path_age;
        return p->path_pos < p->path_len;
    }

    demo_path_clear(p);
    p->ai_stuck = 0;
    if (!demo_pathfind(idx, tx, ty, p->path, &p->path_len, &cost)) return 0;
    p->path_target = (unsigned char)kind;
    p->path_enemy = (unsigned char)enemy_idx;
    p->path_tx = (unsigned char)tx;
    p->path_ty = (unsigned char)ty;
    p->path_age = 1;
    p->lock_kind = (unsigned char)kind;
    p->lock_enemy = (unsigned char)enemy_idx;
    p->target_lock = AI_TARGET_LOCK_FRAMES;
    return 1;
}

static int demo_plan_nearest_enemy(int idx)
{
    PlayerT *p = &players[idx];
    unsigned int best_cost = 0xFFFFU, len, cost;
    int i, best = -1;

    /* A scan compares every reachable enemy, so it runs at most once every
     * AI_SCAN_FRAMES frames.  Between two scans the tank keeps the objective
     * it committed to instead of switching between candidates. */
    if (p->scan_cool) return 0;

    for (i = 0; i < 4; ++i) {
        int tx, ty;
        if (!en[i].used || en[i].star) continue;
        if (demo_target_claimed(idx, PATH_TARGET_ENEMY, i, 0, 0)) continue;
        demo_enemy_cell(i, &tx, &ty);
        if (demo_pathfind(idx, tx, ty, astar_path, &len, &cost) &&
            (best < 0 || cost < best_cost)) {
            best = i;
            best_cost = cost;
            p->path_len = len;
            memcpy(p->path, astar_path, len * sizeof(*astar_path));
        }
    }
    if (best < 0) {
        demo_path_clear(p);
        return 0;
    }
    {
        int tx, ty;
        demo_enemy_cell(best, &tx, &ty);
        p->path_tx = (unsigned char)tx;
        p->path_ty = (unsigned char)ty;
    }
    p->path_target = PATH_TARGET_ENEMY;
    p->path_enemy = (unsigned char)best;
    p->path_pos = 0;
    p->path_age = 1;
    p->ai_stuck = 0;
    p->lock_kind = PATH_TARGET_ENEMY;
    p->lock_enemy = (unsigned char)best;
    p->target_lock = AI_TARGET_LOCK_FRAMES;
    p->scan_cool = AI_SCAN_FRAMES;
    return 1;
}

static int demo_path_direction(int idx, int *fire)
{
    PlayerT *p = &players[idx];
    unsigned int cell;
    int tx, ty, qx, qy, dx, dy, dir, kind, wall;

    *fire = 0;
    if (!p->path_len || p->path_pos >= p->path_len) {
        demo_path_clear(p);
        return -1;
    }
    /* The first node is only the tank's current cell. */
    if (p->path_pos == 0 && p->path_len > 1) p->path_pos = 1;
    while (p->path_pos < p->path_len) {
        cell = p->path[p->path_pos];
        tx = (int)(cell % ASTAR_GRID);
        ty = (int)(cell / ASTAR_GRID);
        qx = (PF_X + tx * 16) << 2;
        qy = (PF_Y + ty * 16) << 2;
        if (abs(p->x - qx) <= 4 && abs(p->y - qy) <= 4) {
            ++p->path_pos;
            continue;
        }
        if (p->ai_stuck >= 18) {
            demo_path_clear(p);
            p->ai_stuck = 0;
            return -1;
        }
        dx = qx - p->x;
        dy = qy - p->y;
        if (abs(dx) >= abs(dy) && dx != 0) dir = dx > 0 ? 3 : 1;
        else if (dy != 0) dir = dy > 0 ? 2 : 0;
        else dir = p->dir;

        wall = demo_wall_ahead(p, dir, 16, &kind);
        if (wall >= 0) {
            if (demo_wall_destructible(kind) &&
                demo_wall_safe_to_shoot(p, dir, wall, kind)) {
                if (!p->moving && p->ai_stuck < 255) ++p->ai_stuck;
                if (p->ai_stuck >= 18)
                    return demo_escape_stuck(idx);
                p->ai_hold = 12;
                *fire = 1;
            } else {
                demo_path_clear(p);
                return -1;
            }
        }
        return dir;
    }
    demo_path_clear(p);
    return -1;
}

static int demo_item_direction(int idx, int *fire)
{
    int tx, ty;
    if (!item.used) return -1;
    tx = (item.x - PF_X) >> 3;
    ty = (item.y - PF_Y) >> 3;
    if (!demo_plan_target(idx, PATH_TARGET_ITEM, 0, tx, ty)) return -1;
    return demo_path_direction(idx, fire);
}

static int demo_nearest_enemy_direction(int idx, int *fire)
{
    PlayerT *p = &players[idx];
    int tx, ty, dir;

    if (p->path_target == PATH_TARGET_ENEMY && p->path_enemy < 4 &&
        en[p->path_enemy].used && !en[p->path_enemy].star) {
        demo_enemy_cell(p->path_enemy, &tx, &ty);
        if (demo_target_claimed(idx, PATH_TARGET_ENEMY, p->path_enemy, tx, ty)) {
            demo_path_clear(p);
        } else if ((tx != p->path_tx || ty != p->path_ty) &&
                   p->path_age >= AI_SCAN_FRAMES) {
            /* Fall through and compare all reachable enemies again. */
        } else if (p->path_age < ASTAR_REPLAN_TICKS) {
            ++p->path_age;
            dir = demo_path_direction(idx, fire);
            if (dir >= 0) return dir;
            return -1;
        }
    }
    if (!demo_plan_nearest_enemy(idx)) return -1;
    return demo_path_direction(idx, fire);
}

/* Random walking is shared by the normal no-path fallback and the ten-second
 * recovery mode.  It never creates or follows an A* path. */
static int demo_random_direction(int idx, int *fire)
{
    PlayerT *p = &players[idx];
    int dir, kind, wall, forced_turn = 0;

    *fire = 0;
    /* A random heading is committed for one full cell (8 pixels / 32 qpx).
     * Re-evaluate only when it is blocked. */
    if (p->ai_run) {
        if (demo_dir_free_idx(idx, p->dir, 1)) {
            if (demo_visible_enemy(p)) *fire = 1;
            return p->dir;
        }
        p->ai_run = 0;
        forced_turn = 1;
    }
    if (p->ai_hold) {
        if (!p->moving && ++p->ai_stuck >= 18) {
            p->ai_hold = 0;
            p->ai_stuck = 0;
            forced_turn = 1;
        } else if (--p->ai_hold == 0) {
            p->ai_stuck = 0;
            forced_turn = 1;
        } else {
            if (demo_visible_enemy(p)) *fire = 1;
            else {
                wall = demo_wall_ahead(p, p->dir, 24, &kind);
                if (wall >= 0 && demo_wall_destructible(kind) &&
                    demo_wall_safe_to_shoot(p, p->dir, wall, kind)) *fire = 1;
            }
            return p->dir;
        }
    }

    if (!forced_turn) {
        if (!demo_dir_free_idx(idx, p->dir, 5)) {
            wall = demo_wall_ahead(p, p->dir, 16, &kind);
            if (wall >= 0 && demo_wall_destructible(kind) &&
                demo_wall_safe_to_shoot(p, p->dir, wall, kind)) {
                p->ai_hold = 45;
                *fire = 1;
                return p->dir;
            }
        }
    }

    if (forced_turn || !demo_dir_free_idx(idx, p->dir, 5) ||
        (rnd() & 15) == 0) {
        int start = (int)(rnd() & 3);
        int i;
        dir = -1;
        for (i = 0; i < 4; ++i) {
            int d = (start + i) & 3;
            if (demo_dir_free_idx(idx, d, 5)) {
                dir = d;
                break;
            }
        }
        if (dir >= 0) {
            p->ai_run = 32;
            return dir;
        }
    }
    return p->dir;
}

/* Follow the objective the tank committed to.  The objective is kept even
 * when another candidate looks closer, so the route is not rebuilt for every
 * enemy that comes into view.  Returns -1 when the objective is gone. */
static int demo_follow_target(int idx, int *fire)
{
    PlayerT *p = &players[idx];
    int tx, ty, dir;

    if (p->lock_kind == PATH_TARGET_ENEMY) {
        if (p->lock_enemy >= 4 || !en[p->lock_enemy].used ||
            en[p->lock_enemy].star)
            return -1;
        demo_enemy_cell(p->lock_enemy, &tx, &ty);
        if (p->path_target != PATH_TARGET_ENEMY ||
            p->path_enemy != p->lock_enemy || p->path_len == 0) {
            if (!demo_plan_target(idx, PATH_TARGET_ENEMY, p->lock_enemy,
                                   tx, ty))
                return -1;
        }
        dir = demo_path_direction(idx, fire);
        return dir;
    }
    if (p->lock_kind == PATH_TARGET_ITEM) {
        if (!item.used) return -1;
        tx = (item.x - PF_X) >> 3;
        ty = (item.y - PF_Y) >> 3;
        if (p->path_target != PATH_TARGET_ITEM || p->path_len == 0 ||
            (tx != p->path_tx || ty != p->path_ty)) {
            if (!demo_plan_target(idx, PATH_TARGET_ITEM, 0, tx, ty))
                return -1;
        }
        dir = demo_path_direction(idx, fire);
        return dir;
    }
    return -1;
}

static int demo_choose_direction(int idx, int *fire)
{
    PlayerT *p = &players[idx];
    int dir, threat;

    *fire = 0;

    /* The commitment and the scan cooldown run in AI frames. */
    if (p->target_lock) --p->target_lock;
    if (p->scan_cool) --p->scan_cool;

    /* Fewer than ten display frames per second: A* and every planning tier
     * cost more than the machine can afford.  Drop the route and reservations
     * and roam randomly until the measured rate recovers. */
    if (fps_low) {
        demo_path_clear(p);
        p->target_lock = 0;
        p->lock_kind = PATH_TARGET_NONE;
        p->ai_hold = 0;
        p->ai_stuck = 0;
        p->ai_detour = 0;
        p->ai_random = 0;
        p->ai_idle = 0;
        return demo_random_direction(idx, fire);
    }

    /* A stalled tank leaves A* for a fixed random-walking window.  Clearing
     * the path also releases any enemy/item reservation held by this tank. */
    if (p->ai_random) {
        if (--p->ai_random == 0) {
            demo_path_clear(p);
            p->ai_hold = 0;
            p->ai_stuck = 0;
            p->ai_run = 0;
            p->ai_detour = 0;
        } else {
            p->ai_idle = 0;
            return demo_random_direction(idx, fire);
        }
    }
    if (p->ai_idle >= AI_STALL_TICKS) {
        demo_path_clear(p);
        p->ai_hold = 0;
        p->ai_stuck = 0;
        p->ai_run = 0;
        p->ai_detour = 0;
        p->ai_idle = 0;
        p->ai_random = AI_WANDER_TICKS;
        return demo_random_direction(idx, fire);
    }

    if (p->moving) p->ai_stuck = 0;

    /* Commit to a short escape before objectives can plan the same wall again. */
    if (p->ai_detour) {
        --p->ai_detour;
        if (p->ai_run && demo_dir_free_idx(idx, p->dir, 1)) {
            if (demo_visible_enemy(p)) *fire = 1;
            return p->dir;
        }
        p->ai_run = 0;
        dir = demo_random_free_dir(idx, p->dir);
        if (dir >= 0) {
            p->dir = (unsigned char)dir;
            p->ai_run = 32;
            return dir;
        }
        p->ai_detour = 0;
    }

    /* Base defense outranks every other objective.  If several enemies are
     * inside the threat radius, chase the one closest to the base. */
    threat = demo_base_threat(idx);
    if (threat >= 0) {
        int tx, ty;
        dir = demo_enemy_visible_dir(p, threat);
        if (dir >= 0) {
            if (!p->moving && p->ai_stuck < 255) ++p->ai_stuck;
            if (p->ai_stuck >= 18) return demo_escape_stuck(idx);
            p->ai_hold = 12;
            *fire = 1;
            return dir;
        }
        demo_enemy_cell(threat, &tx, &ty);
        if (demo_plan_target(idx, PATH_TARGET_ENEMY, threat, tx, ty))
            return demo_path_direction(idx, fire);
    }

    /* Visible targets are handled immediately; hidden targets use A*. */
    dir = demo_find_enemy_dir(p);
    if (dir >= 0) {
        if (!p->moving && p->ai_stuck < 255) ++p->ai_stuck;
        if (p->ai_stuck >= 18) return demo_escape_stuck(idx);
        p->ai_hold = 12;
        *fire = 1;
        return dir;
    }

    /* Objective commitment.  While the commitment lasts the tank keeps the
     * objective it already has instead of scanning for a better one, so it
     * cannot flip between the item and the enemies every few frames. */
    if (p->target_lock) {
        dir = demo_follow_target(idx, fire);
        if (dir >= 0) return dir;
        p->target_lock = 0;
        p->lock_kind = PATH_TARGET_NONE;
    }

    if (item.used) {
        dir = demo_item_direction(idx, fire);
        if (dir >= 0) return dir;
    }

    dir = demo_nearest_enemy_direction(idx, fire);
    if (dir >= 0) return dir;

    return demo_random_direction(idx, fire);
}

static int player_update(int idx)
{
    static const unsigned char move_keys[PLAYER_MAX][4] = {
        {SC_W, SC_A, SC_S, SC_D},
        {SC_UP, SC_LEFT, SC_DOWN, SC_RIGHT}
    };
    static const unsigned char fire_keys[PLAYER_MAX][2] = {
        {SC_J, SC_K},
        {SC_END, SC_HOME}
    };
    PlayerT *p = &players[idx];
    int raw = two_player;
    int demo_ai = demo_mode || (idx == 1 && p2_active && !two_player);
    int want = -1, ai_fire = 0, i;
    int old_x, old_y;

    if (!p->used) return 0;
    if (p->respawn) {
        if (--p->respawn == 0) player_respawn_now(idx);
        return 0;
    }
    if (p->star) {
        tank_update_solid(1, idx);
        if (--p->star == 0) { /* tank appears */ }
        return 0;
    }
    if (p_frozen_t) return 0;         /* enemy clock: we cannot move */
    if (p->shield) --p->shield;
    tank_update_solid(1, idx);

    old_x = p->x;
    old_y = p->y;

    if (!demo_ai) {
        for (i = 0; i < 4; ++i) {
            int down = raw ? KB_RAW_PRESSED(move_keys[idx][i]) :
                             KB_PRESSED(move_keys[idx][i]);
            if (down) want = i;
        }
    }
    if (want < 0 && !demo_ai) {
        int held = raw ? KB_RAW_HELD(move_keys[idx][p->dir]) :
                         KB_HELD(move_keys[idx][p->dir]);
        if (held) want = p->dir;
        else for (i = 0; i < 4; ++i) {
            int down = raw ? KB_RAW_HELD(move_keys[idx][i]) :
                             KB_HELD(move_keys[idx][i]);
            if (down) { want = i; break; }
        }
    }
    if (demo_ai) {
        want = demo_choose_direction(idx, &ai_fire);
        /* Touching the teammate overrides the chosen heading, even one that
         * just found a visible enemy: flee in a random free direction now. */
        if (want >= 0 && demo_friendly_dir(idx, want))
            want = demo_flee_friendly(idx, &ai_fire);
    }
    if (want >= 0) {
        int on_snow = tank_on_snow(p->x, p->y);
        if (on_snow && p->ice_q && want != p->ice_dir) {
            unsigned char old_q = p->ice_q;
            /* A turn does not instantly erase momentum: slide at most two
             * quarter-pixels in the old heading before steering. */
            if (old_q > 2) {
                unsigned char turn_q = 2;
                if (tank_ice_slide(&p->x, &p->y, p->ice_dir, -1, idx,
                                   &turn_q)) p->ice_q = (unsigned char)(old_q - 2);
            } else {
                tank_ice_slide(&p->x, &p->y, p->ice_dir, -1, idx, &p->ice_q);
            }
        }
        if (want != p->dir) {
            player_align_lane(idx, want);
            p->dir = (unsigned char)want;
        }
        {
            int steps = 4 + ((gframe + idx) & 1); /* 4.5 qpx = +50% */
            int s = 0, moved = 0, aligned = 0;
            while (s < steps) {
                int nx = p->x, ny = p->y;
                switch (p->dir) {
                case 0: --ny; break;
                case 1: --nx; break;
                case 2: ++ny; break;
                default: ++nx; break;
                }
                if (tank_wall(nx, ny) ||
                    (p->solid && enemy_block_tanks(nx, ny, -1, idx))) {
                    if (!aligned && player_align_lane(idx, p->dir)) {
                        aligned = 1;
                        moved = 1;
                        continue;
                    }
                    break;
                }
                p->x = nx; p->y = ny;
                moved = 1;
                ++s;
            }
            p->moving = (unsigned char)moved;
            if (on_snow) {
                if (!moved) p->ice_q = 0;
                else tank_ice_gain(&p->ice_dir, &p->ice_q, p->dir, 1);
            } else {
                p->ice_dir = 0;
                p->ice_q = 0;
            }
            if (demo_ai && p->ai_run) {
                if ((unsigned int)p->ai_run < (unsigned int)s) p->ai_run = 0;
                else p->ai_run = (unsigned char)(p->ai_run - s);
            }
            if (moved) {
                if (++p->animt >= 6) { p->animt = 0; p->anim ^= 1; }
            }
        }
    } else {
        p->moving = 0;
        if (tank_on_snow(p->x, p->y) && p->ice_q) {
            p->moving = (unsigned char)tank_ice_slide(&p->x, &p->y, p->ice_dir,
                                                     -1, idx, &p->ice_q);
        } else {
            p->ice_dir = 0;
            p->ice_q = 0;
        }
    }

    /* Only actual displacement cancels the stall timer.  During random
     * recovery keep it cleared so A* always gets a fresh full trial afterward. */
    if (demo_ai) {
        if (p->ai_random || p->x != old_x || p->y != old_y) p->ai_idle = 0;
        else if (p->ai_idle < AI_STALL_TICKS) ++p->ai_idle;
    }

    /* Demo fires at visible enemies and at destructible walls on its route. */
    if (demo_ai) {
        if (ai_fire || demo_visible_enemy(p)) player_fire(idx);
    } else {
        int a = raw ? KB_RAW_PRESSED(fire_keys[idx][0]) :
                      KB_PRESSED(fire_keys[idx][0]);
        int b = raw ? KB_RAW_PRESSED(fire_keys[idx][1]) :
                      KB_PRESSED(fire_keys[idx][1]);
        if (a || b)
            player_fire(idx);
        else if (idx == 0 && (KB_HELD(SC_U) || KB_HELD(SC_I))) {
            static int autofire_cd;
            if (autofire_cd > 0) --autofire_cd;
            else if (pbullets_used(0) < 1 + tank_power[0]) {
                player_fire(0);
                autofire_cd = 10;
            }
        }
    }
    return 1;
}

/* ---- enemies ---- */
#define ENEMY_MAX_ALIVE 4
#define ENEMY_MAX_ALIVE_LOW 1

/* The base sits in the cells (12..13,24..25) and its brick ring is one row
 * above it, so a tank that wants to hit the base has to stand on the row
 * above the ring. */
#define HELL_BASE_CELL_X 12
#define HELL_BASE_CELL_Y 21
/* Route nodes live on the 16 pixel lattice, so a base cell has to be
 * halved before it is a pixel position. */
#define HELL_GOAL_QX ((PF_X + (HELL_BASE_CELL_X >> 1) * 16) << 2)
#define HELL_GOAL_QY ((PF_Y + (HELL_BASE_CELL_Y >> 1) * 16) << 2)
/* The eagle sits in cells 12..13 by 24..25, so its centre is a fixed
 * pixel point.  Inside this radius the hunter stops routing. */
#define HELL_EAGLE_CX (PF_X + 12 * 8 + 8)
#define HELL_EAGLE_CY (PF_Y + 24 * 8 + 8)
#define HELL_ASSAULT_R 40

static void enemy_path_clear(EnemyT *e)
{
    e->path_len = 0;
    e->path_pos = 0;
    e->path_dirty = 0;
}

/* ---------------------------------------------------------------------------
 * Enemy routing
 * ---------------------------------------------------------------------------
 * The route lives in the enemy struct, not in a scratch buffer: several
 * enemies may plan at the same time and the result has to survive until
 * the tank reaches the node.  The node list is 16 px cells, and the tank
 * counts a node as reached only when its top left pixel sits exactly on
 * the cell - the hull is 16 px wide, so being one pixel early still
 * overlaps the previous column and the tank grinds against a wall it was
 * supposed to pass.
/* Plan a route for one enemy.  Returns 1 when a route was found. */
static int enemy_path_plan(int idx, int tx, int ty)
{
    EnemyT *e = &en[idx];
    unsigned int len = 0, cost = 0, i;

    astar_steel_ok = 0;              /* enemy shells cannot break steel */
    if (!pathfind_xy(e->x, e->y, tx, ty, astar_path, &len, &cost)) {
        enemy_path_clear(e);
        return 0;
    }
    if (len > ASTAR_PATH_MAX) len = ASTAR_PATH_MAX;
    for (i = 0; i < len; ++i) e->ai_path[i] = (unsigned char)astar_path[i];
    e->path_len = (unsigned char)len;
    e->path_pos = 0;
    e->path_dirty = 0;
    return 1;
}

/* Direction towards the next node of the route, or -1 when the route is
 * used up.  A tank is 16 pixels wide and a node is the 16 pixel lattice cell
 * it has to sit on, so a node only counts as reached on its own pixel: one
 * pixel early and the hull still overlaps the previous tile column, and the
 * tank then grinds against a wall it was supposed to pass while its muzzle
 * fires past the brick beside it.  The movement loop advances one pixel in
 * four steps, so the exact pixel is always hit. */
static int enemy_path_direction(int idx)
{
    EnemyT *e = &en[idx];
    unsigned char cell;
    int tx, ty, gx, gy, px, py, dx, dy, dir;

    if (!e->path_len || e->path_pos >= e->path_len) return -1;
    if (e->path_pos == 0 && e->path_len > 1) e->path_pos = 1;
    px = e->x >> 2;
    py = e->y >> 2;
    while (e->path_pos < e->path_len) {
        cell = e->ai_path[e->path_pos];
        tx = (int)(cell % ASTAR_GRID);
        ty = (int)(cell / ASTAR_GRID);
        gx = PF_X + tx * 16;
        gy = PF_Y + ty * 16;
        if (px == gx && py == gy) {
            ++e->path_pos;
            continue;
        }
        dx = gx - px;
        dy = gy - py;
        if (abs(dx) >= abs(dy) && dx != 0) dir = dx > 0 ? 3 : 1;
        else if (dy != 0) dir = dy > 0 ? 2 : 0;
        else dir = e->dir;
        return dir;
    }
    return -1;
}

static int alive_enemies(void)
{
    int i, n = 0;
    for (i = 0; i < 4; ++i) if (en[i].used) ++n;
    return n;
}

static void enemy_choose(EnemyT *e, int self)
{
    unsigned char cand[4];
    int nc = 0, i, best = -1;
    long bestv = -1000000L;
    int ex = (e->x >> 2) + 8, ey = (e->y >> 2) + 8;
    int tx, ty, r = (int)(rnd() % 100);

    if (r < 45) { tx = 120; ty = 216; }
    else if (r < 80) {
        int target = 0;
        if (p2_active && player_active(1) &&
            (!player_active(0) || (rnd() & 1))) target = 1;
        if (player_active(target)) {
            tx = (players[target].x >> 2) + 8;
            ty = (players[target].y >> 2) + 8;
        } else { tx = 120; ty = 216; }
    } else { tx = ex; ty = ey; }

    for (i = 0; i < 4; ++i)
        if (enemy_dir_free(e, i, self)) cand[nc++] = (unsigned char)i;
    if (nc == 0) { e->ai_t = 12; return; }

    for (i = 0; i < nc; ++i) {
        int d = cand[i];
        int nx = ex, ny = ey;
        long v;
        switch (d) {
        case 0: ny -= 8; break;
        case 1: nx -= 8; break;
        case 2: ny += 8; break;
        default: nx += 8; break;
        }
        v = -(long)abs(tx - nx) - (long)abs(ty - ny) + (long)(rnd() % 24);
        if (v > bestv) { bestv = v; best = d; }
    }
    if (best >= 0) e->dir = (unsigned char)best;
    e->ai_t = (unsigned char)(20 + rnd() % 40);
}

/* The hunt belongs to one tank at a time and a living tank can never hand
 * it over: it is claimed by the first tank that spawns and released when
 * that tank explodes, so the planner never moves to another tank while the
 * hunter lives. */
static int hell_claim_base(int idx)
{
    int i;

    if (hell_base_hunter != HELL_NO_HUNTER) return 0;
    for (i = 0; i < 4; ++i) if (en[i].hunting) return 0;
    hell_base_hunter = idx;
    en[idx].hunting = 1;
    return 1;
}

static void hell_bullets_clear(void)
{
    int i;

    for (i = 0; i < HELL_BUL_MAX; ++i) hbul[i].used = 0;
}

static void hell_release_base(int idx)
{
    hell_bullets_clear();
    if (hell_base_hunter == idx) hell_base_hunter = HELL_NO_HUNTER;
    en[idx].hunting = 0;
    enemy_path_clear(&en[idx]);
}

/* Drive the tank that owns the hunt.  Every decision here is an event, not
 * a countdown, so the tank presses straight at the base whatever the frame
 * rate is: it follows its route until the route runs out and re-plans only
 * when it could not move.  Inside the assault radius the route is dropped
 * for good - a plan that ends where the tank already stands only makes it
 * wander - and it lines up on the eagle column and keeps firing. */
/* Can the hull take one more pixel in this direction? */
static int hunter_pixel_free(int idx, int dir)
{
    int nx = en[idx].x, ny = en[idx].y;
    switch (dir) {
    case 0: --ny; break;
    case 1: --nx; break;
    case 2: ++ny; break;
    default: ++nx; break;
    }
    return !tank_wall(nx, ny) && !enemy_block_tanks(nx, ny, idx, -1);
}

/* Distance from a direction probe to the eagle, roughly. */
static int hunter_probe_cost(int idx, int dir)
{
    int nx = en[idx].x, ny = en[idx].y;
    switch (dir) {
    case 0: ny -= 16; break;
    case 1: nx -= 16; break;
    case 2: ny += 16; break;
    default: nx += 16; break;
    }
    return abs((nx >> 2) + 8 - HELL_EAGLE_CX) +
           abs((ny >> 2) + 8 - HELL_EAGLE_CY);
}

/* ---------------------------------------------------------------------------
 * The hell mode hunter
 * ---------------------------------------------------------------------------
 * "BCITY.EXE hell" gives the planner to exactly one enemy tank.  It ignores
 * the classic AI completely: the route towards the base is the only
 * objective, the route is the only steering input and the autofire clock
 * decides when a shell leaves the barrel (the same ten step cadence the
 * player autofire uses, so a brick row in front of the base goes as fast
 * as it would for a player tank).
 *
 * Three hardware facts shape this function:
 *   - Enemy shells cannot break steel, and water blocks tanks, so a route
 *     that needs either is useless.  The planner treats both as walls.
 *   - The map can change under the tank: the shovel turns the ring into
 *     steel, shells turn brick into empty.  A route that was valid a
 *     moment ago can be blocked now, so the driver re-plans whenever the
 *     next pixel is not free.
 *   - The tank may end up with no route at all (steel or water cutting
 *     the field).  It must not grind against the obstacle: it slides
 *     sideways, and if even that is impossible it creeps towards the
 *     base through whatever is free and plans again a few steps later.
 * --------------------------------------------------------------------------- */
static void hell_hunter_drive(int idx)
{
    EnemyT *e = &en[idx];
    int d, cx = (e->x >> 2) + 8, cy = (e->y >> 2) + 8;
    int dx = HELL_EAGLE_CX - cx, dy = HELL_EAGLE_CY - cy;

    if (abs(dx) <= HELL_ASSAULT_R && abs(dy) <= HELL_ASSAULT_R) {
        e->path_dirty = 0;
        if (abs(dx) <= 8) e->dir = (unsigned char)(dy >= 0 ? 2 : 0);
        else e->dir = (unsigned char)(dx > 0 ? 3 : 1);
        return;
    }
    /* A side-step or a short replan cooldown is running: keep the heading
     * that was chosen, and give up the slide when it hits a wall. */
    if (e->ai_t) {
        --e->ai_t;
        if (!hunter_pixel_free(idx, e->dir)) e->ai_t = 0;
        else return;
    }
    if (e->path_len) {
        d = enemy_path_direction(idx);
    } else {
        d = -1;
    }
    if (!e->ai_t && (e->path_dirty || d < 0)) {
        e->path_dirty = 0;
        if (enemy_path_plan(idx, HELL_BASE_CELL_X, HELL_BASE_CELL_Y))
            d = enemy_path_direction(idx);
        else
            d = -1;
    }
    if (d >= 0) {
        if (hunter_pixel_free(idx, d)) {
            e->dir = (unsigned char)d;
            return;
        }
        /* The route crosses steel or water at this pixel: slide along the
         * obstacle for a moment and plan again from the new spot. */
        {
            int l = (d == 0 || d == 2) ? 1 : 0;
            int r = (d == 0 || d == 2) ? 3 : 2;
            if (hunter_pixel_free(idx, l)) e->dir = (unsigned char)l;
            else if (hunter_pixel_free(idx, r)) e->dir = (unsigned char)r;
            else e->dir = (unsigned char)d;
        }
        e->ai_t = 24;
        e->path_dirty = 1;
        return;
    }
    /* No route at all (steel or water cut the field): creep towards the
     * eagle through whatever is free, then plan again soon. */
    {
        int k, best = -1, bestd = 0x7FFF;
        for (k = 0; k < 4; ++k) {
            int c;
            if (!hunter_pixel_free(idx, k)) continue;
            c = hunter_probe_cost(idx, k);
            if (c < bestd) { bestd = c; best = k; }
        }
        if (best >= 0) e->dir = (unsigned char)best;
        else e->dir = 2;
        e->ai_t = 8;
        e->path_dirty = 1;
    }
}

/* ---------------------------------------------------------------------------
 * Who may shoot how much
 * ---------------------------------------------------------------------------
 * A classic tank owns exactly one shell slot (ebul[idx]); the NES gives
 * every tank one bullet at a time as well.  The hell hunter needs more
 * than that to dig through a brick ring, so it owns a separate five shell
 * belt (hbul) - five is the most the renderer can show without fighting
 * the 64 sprite limit of the PPU.
 */
static void enemy_fire(int idx)
{
    EnemyT *e = &en[idx];
    if (e->star) return;
    if (hell_mode && e->hunting) {
        int k;
        for (k = 0; k < HELL_BUL_MAX; ++k) {
            if (hbul[k].used) continue;
            hbul[k].used = 1;
            hbul[k].owner = (unsigned char)(idx + PLAYER_MAX);
            hbul[k].dir = e->dir;
            hbul[k].fast = (unsigned char)(e->type == 2 || e->power);
            hbul[k].x = e->x + 24;
            hbul[k].y = e->y + 24;
            ++hbul_count;
            snd_fx(SFX_FIRE);
            return;
        }
        return;
    }
    if (ebul[idx].used) return;
    ebul[idx].used = 1;
    ebul[idx].owner = (unsigned char)(idx + PLAYER_MAX);
    ebul[idx].dir = e->dir;
    ebul[idx].fast = (unsigned char)(e->type == 2 || e->power);
    ebul[idx].x = e->x + 24;
    ebul[idx].y = e->y + 24;
    snd_fx(SFX_FIRE);
}

/* The classic tank needs its own shell to leave the screen first; the
 * hunter needs a free belt slot. */
static int enemy_can_fire(int idx)
{
    int k;

    if (hell_mode && en[idx].hunting) {
        for (k = 0; k < HELL_BUL_MAX; ++k) if (!hbul[k].used) return 1;
        return 0;
    }
    return !ebul[idx].used;
}

static void enemy_update(int idx)
{
    EnemyT *e = &en[idx];
    int speed;

    if (e->star) {
        tank_update_solid(0, idx);
        if (--e->star == 0) { /* appears */ }
        return;
    }
    if (freeze_t) return;
    tank_update_solid(0, idx);

    if (hell_mode && e->hunting) {
        /* The hunter is driven by its route alone: no classic AI and no
         * random re-roll of the objective. */
        hell_hunter_drive(idx);
    } else {
        if (e->ai_t) --e->ai_t;
        else enemy_choose(e, idx);
    }

    speed = (e->type == 1) ? 6 : 3; /* both normal and fast tanks +50% */
    {
        int s = 0, moved = 0, aligned = 0;
        int on_snow = tank_on_snow(e->x, e->y);
        if (on_snow && e->ice_q && e->dir != e->ice_dir) {
            if (e->ice_q > 2) {
                unsigned char turn_q = 2;
                if (tank_ice_slide(&e->x, &e->y, e->ice_dir, idx, -1,
                                   &turn_q)) e->ice_q -= 2;
            } else {
                tank_ice_slide(&e->x, &e->y, e->ice_dir, idx, -1, &e->ice_q);
            }
        }
        while (s < speed) {
            int nx = e->x, ny = e->y;
            switch (e->dir) {
            case 0: --ny; break;
            case 1: --nx; break;
            case 2: ++ny; break;
            default: ++nx; break;
            }
            if (tank_wall(nx, ny) ||
                (e->solid && enemy_block_tanks(nx, ny, idx, -1))) {
                if (!aligned && enemy_align_lane(e, idx)) {
                    aligned = 1;
                    moved = 1;
                    continue;
                }
                e->ai_t = 0;
                e->path_dirty = 1;  /* hell: the event that re-plans */
                break;
            }
            e->x = nx; e->y = ny;
            moved = 1;
            ++s;
        }
        e->moving = (unsigned char)moved;
        if (on_snow) {
            if (!moved) e->ice_q = 0;
            else tank_ice_gain(&e->ice_dir, &e->ice_q, e->dir, 1);
        } else {
            e->ice_dir = 0;
            e->ice_q = 0;
        }
        if (moved) {
            if (++e->animt >= 6) { e->animt = 0; e->anim ^= 1; }
        }
    }

    /* shooting */
    if (e->fire_cd) --e->fire_cd;
    if (enemy_can_fire(idx) && e->fire_cd == 0) {
        int aligned = 0;
        /* The hunter is locked onto the base only: it does not scan the
         * players for a firing line.  Its route gives the heading and
         * its autofire clock gives the shot. */
        if (hell_mode && e->hunting) aligned = 1;
        else {
            int ex = (e->x >> 2) + 8, ey = (e->y >> 2) + 8;
            int who;
            for (who = 0; who < PLAYER_MAX; ++who) {
                if (!player_active(who)) continue;
                {
                    int px = (players[who].x >> 2) + 8;
                    int py = (players[who].y >> 2) + 8;
                    if (abs(px - ex) < 8 || abs(py - ey) < 8)
                        aligned = 1;
                }
            }
        }
        if (aligned || (rnd() & 63) == 0) {
            enemy_fire(idx);
            if (hell_mode && e->hunting) {
                int cd = HELL_FIRE_CD - 2 * (int)e->power;
                if (cd < 2) cd = 2;
                e->fire_cd = (unsigned char)cd;
            } else {
                e->fire_cd = (unsigned char)((30 + rnd() % 90) /
                                             (1 + (int)e->power));
            }
        }
    }
}

static void kill_enemy(int idx, int give_score)
{
    EnemyT *e = &en[idx];
    int t = e->type;

    boom_spawn(e->x >> 2, e->y >> 2, 1);
    snd_fx(SFX_BOOM);
    if (give_score) {
        add_score((unsigned int)(100 * (t + 1)));
        popup_spawn(e->x >> 2, e->y >> 2, t + 1);
    }
    if (e->carrier) {
        int r = (int)(rnd() & 7);
        static const unsigned char itab[8] = {0,1,2,3,4,5,4,3};
        item.used = 1;
        item.type = itab[r];
        item.x = 48 * (int)(rnd() & 3) + 48;
        item.y = 48 * (int)(rnd() & 3) + 48;
        snd_fx(SFX_ITEMSPAWN);
    }
    e->used = 0;
    ebul[idx].used = 0;
    if (e->hunting) hell_bullets_clear();
    spawn_timer = 0;
    /* The explosion is the only thing that frees the base hunt. */
    hell_release_base(idx);
}

static void hit_enemy(int idx)
{
    EnemyT *e = &en[idx];
    if (e->shield) {                 /* a helmet grabbed in hell mode */
        --e->shield;
        snd_fx(SFX_STEEL);
        return;
    }
    if (e->hp > 1) {
        --e->hp;
        snd_fx(SFX_STEEL);
        return;
    }
    kill_enemy(idx, 1);
}

/* ---------------------------------------------------------------------------
 * The spawner
 * ---------------------------------------------------------------------------
 * Only a few tanks may be alive at the same time (ENEMY_MAX_ALIVE, and a
 * single one on a slow machine), otherwise the AI and the renderer cannot
 * keep up with the logic rate.  The carrier tanks (every seventh one)
 * drop an item when they explode.
 */
static void try_spawn(void)
{
    int t, slot = -1, pos, px, py, i, k;

    if (spawn_left <= 0) return;
    /* Below ten frames per second hold the battlefield to a single live
     * enemy so the AI and rendering can keep up; the cap never drops to
     * zero, one enemy always remains. */
    if (alive_enemies() >= (fps_low ? ENEMY_MAX_ALIVE_LOW : ENEMY_MAX_ALIVE))
        return;
    if (spawn_timer > 0) { --spawn_timer; return; }

    for (t = 0; t < 4; ++t) if (comp_left[t] > 0) break;
    if (t > 3) {
        /* The wave composition is used up, so nothing can be sent out any
         * more.  A counter left over from an extra tank would keep the
         * stage from ever ending: drop it. */
        spawn_left = 0;
        return;
    }

    /* The three corners rotate.  A corner that is walled in or occupied is
     * skipped instead of stalling the whole wave. */
    for (k = 0; k < 3; ++k) {
        pos = (spawned + k) % 3;
        px = (pos == 0) ? 16 : (pos == 1) ? 112 : 208;
        py = 16;
        if (!tank_wall(px << 2, py << 2) &&
            !enemy_block_tanks(px << 2, py << 2, -2, -1)) break;
    }
    if (k > 2) {
        spawn_timer = 10;
        return;
    }

    for (i = 0; i < 4; ++i) if (!en[i].used) { slot = i; break; }
    if (slot < 0) return;

    --comp_left[t];
    --spawn_left;
    en[slot].used = 1;
    en[slot].type = (unsigned char)t;
    en[slot].art = art_tab[stage - 1][t];
    en[slot].hp = (unsigned char)((t == 3) ? 4 : 1);
    en[slot].carrier = (unsigned char)(spawned == 3 || spawned == 10 || spawned == 17);
    en[slot].dir = 2;
    en[slot].anim = 0;
    en[slot].animt = 0;
    en[slot].moving = 0;
    en[slot].ice_dir = 0;
    en[slot].ice_q = 0;
    en[slot].hunting = 0;
    en[slot].solid = 0;
    en[slot].power = 0;
    en[slot].shield = 0;
    en[slot].path_len = 0;
    en[slot].path_pos = 0;
    en[slot].path_dirty = 1;
    /* Hell mode: the first tank that appears claims the A* hunt. */
    if (hell_mode) hell_claim_base(slot);
    en[slot].star = 60;
    en[slot].ai_t = 10;
    en[slot].fire_cd = (unsigned char)(60 + rnd() % 60);
    en[slot].x = px << 2;
    en[slot].y = py << 2;
    ++spawned;
    spawn_timer = 150;
    hud_icon_erase(20 - spawned);
}

/* ---- items ---- */
static void shovel_on(void)
{
    int i;
    for (i = 0; i < 8; ++i)
        set_tile(base_ring[i][0], base_ring[i][1], SHOVEL_STEEL);
    saved_ok = 1;
    shovel_t = 900;
}

static void shovel_off(void)
{
    int i;
    if (!saved_ok) return;
    /* The original base enclosure is a complete one-tile brick ring. */
    for (i = 0; i < 8; ++i)
        set_tile(base_ring[i][0], base_ring[i][1], 0x0F);
    saved_ok = 0;
    shovel_t = 0;
    shovel_enemy = 0;
}

/* Hell mode: an enemy that grabs the shovel tears the whole protection of
 * our base down.  The brick ring comes back when the timer runs out, just
 * like the player's steel version does. */
static void shovel_rip(void)
{
    int i;
    for (i = 0; i < 8; ++i)
        set_tile(base_ring[i][0], base_ring[i][1], 0x00);
    saved_ok = 1;
    shovel_enemy = 1;
    shovel_t = 900;
}

/* ---------------------------------------------------------------------------
 * What a pickup does to a player tank
 * ---------------------------------------------------------------------------
 * Every pickup raises the tank one step (tank_power): one more shell may
 * be in flight at the same time, up to MAX_TANK_POWER.  The upgrade dies
 * with the tank.  The five item types are the original ones:
 *   0 helmet  a shield that absorbs one hit
 *   1 clock   freezes the enemies
 *   2 shovel  turns our base ring into steel for a while
 *   3 star    the classic upgrade, one more bullet per level
 *   4 grenade destroys every plain enemy tank
 *   5 tank    one extra life
 * --------------------------------------------------------------------------- */
static void item_pickup(int who)
{
    int t = item.type;

    item.used = 0;
    snd_fx(SFX_GRAB);
    add_score(500);
    /* Every pickup upgrades the grabbing tank: one more concurrent bullet,
     * capped at five.  The upgrade is lost when that tank dies. */
    if (tank_power[who] < MAX_TANK_POWER) ++tank_power[who];
    switch (t) {
    case 0: players[who].shield = 600; break;     /* helmet */
    case 1: freeze_t = 480; break;               /* clock */
    case 2: shovel_on(); break;                  /* shovel */
    case 3: if (level < 3) ++level; break;       /* star */
    case 4: {                                    /* grenade */
        int i;
        for (i = 0; i < 4; ++i)
            if (en[i].used && en[i].star == 0) kill_enemy(i, 1);
        break;
    }
    case 5:                                      /* tank: +1 shared life */
        if (lives < PLAYER_LIVES) {
            int i;
            ++lives;
            hud_lives();
            for (i = 0; i < PLAYER_MAX; ++i)
                if (!players[i].used) {
                    player_respawn_now(i);
                    break;
                }
        }
        break;
    }
}

/* Hell mode: the enemy tanks grab the items as well and get their own,
 * nastier version of every power up. */
/* ---------------------------------------------------------------------------
 * What a pickup does to an enemy tank (hell mode only)
 * ---------------------------------------------------------------------------
 * The enemy version is the nastier twin of the player version: the tank
 * itself grows (one more shell level, faster shells and a quicker
 * autofire), and the item is turned against us.
 *   0 helmet  the tank gets a shield and survives one hit
 *   1 clock   our tanks freeze
 *   2 shovel  our base loses its whole protection, the bricks come back
 *             when the timer runs out
 *   3 star    a faster, harder tank
 *   4 grenade both of our tanks explode on the spot
 *   5 tank    one more enemy in the wave
 * --------------------------------------------------------------------------- */
static void item_pickup_enemy(int idx)
{
    EnemyT *e = &en[idx];
    int t = item.type;

    item.used = 0;
    snd_fx(SFX_GRAB);
    if (e->power < 2) ++e->power;     /* one more shell level */
    switch (t) {
    case 0:                           /* helmet: armoured tank */
        e->shield = 600;
        break;
    case 1:                           /* clock: it freezes us instead */
        p_frozen_t = 480;
        break;
    case 2:                           /* shovel: base protection torn down */
        shovel_rip();
        break;
    case 3:                           /* star: faster, harder tank */
        if (e->power < 2) ++e->power;
        else ++e->hp;
        break;
    case 4: {                         /* grenade: both of us explode */
        int i;
        for (i = 0; i < PLAYER_MAX; ++i)
            if (players[i].used && !players[i].respawn && !players[i].star)
                player_die(i);
        break;
    }
    case 5:                           /* tank: one more enemy in the wave */
        ++spawn_left;
        /* The extra tank needs a composition slot as well, otherwise the
         * wave can never be sent out completely and the stage never ends. */
        ++comp_left[0];
        break;
    }
}

static void item_update(void)
{
    int who;
    if (!item.used) return;
    for (who = 0; who < PLAYER_MAX; ++who) {
        if (!player_active(who)) continue;
        {
            int px = players[who].x >> 2, py = players[who].y >> 2;
            if (px < item.x + 16 && item.x < px + 16 &&
                py < item.y + 16 && item.y < py + 16) {
                item_pickup(who);
                return;
            }
        }
    }
    if (hell_mode) {
        for (who = 0; who < 4; ++who) {
            int ex, ey;
            if (!en[who].used) continue;
            ex = en[who].x >> 2;
            ey = en[who].y >> 2;
            if (ex < item.x + 16 && item.x < ex + 16 &&
                ey < item.y + 16 && item.y < ey + 16) {
                item_pickup_enemy(who);
                return;
            }
        }
    }
}

/* ---- base ---- */
static void base_die(void)
{
    if (!base_alive) return;
    base_alive = 0;
    boom_spawn(112, 208, 1);
    snd_fx(SFX_DEATH);
    set_tile(12, 24, 0); set_tile(13, 24, 0);
    set_tile(12, 25, 0); set_tile(13, 25, 0);
    /* Keep the play state until the base explosion has played out;
     * update_play then shows game over or the next demo map. */
    base_wait = 1;
}

/* ---- bullets ---- */
static void spark_at(int px, int py)
{
    boom_spawn(px - 6, py - 6, 0);
}

static void bullet_impact_sfx(int steel)
{
    snd_fx(steel ? SFX_STEEL : SFX_BRICK);
}

static unsigned char brick_quadrants(int bl, int br, int bt, int bb,
                                     int tlx, int tly)
{
    unsigned char q = 0;
    if (bl <= tlx + 3 && br >= tlx) {
        if (bt <= tly + 3 && bb >= tly) q |= 0x01;
        if (bb >= tly + 4 && bt <= tly + 7) q |= 0x04;
    }
    if (br >= tlx + 4 && bl <= tlx + 7) {
        if (bt <= tly + 3 && bb >= tly) q |= 0x02;
        if (bb >= tly + 4 && bt <= tly + 7) q |= 0x08;
    }
    return q;
}

/* A brick hit opens a 16-pixel lane, matching the tank's cross-section.
 * Only bricks in the perpendicular band are removed; steel/base are handled
 * by the ordinary impact path below. */
static void brick_clear_band(const Bullet *b, int px0, int py0,
                             int px1, int py1)
{
    int cx = px0 + 2, cy = py0 + 2;
    int bl = px0, br = px1, bt = py0, bb = py1;
    int tx0, tx1, ty0, ty1, tx, ty;

    if (b->dir == 0 || b->dir == 2) {
        bl = cx - 8; br = cx + 7;
    } else {
        bt = cy - 8; bb = cy + 7;
    }
    if (bl < PF_X) bl = PF_X;
    if (bt < PF_Y) bt = PF_Y;
    if (br >= PF_X + PF_W) br = PF_X + PF_W - 1;
    if (bb >= PF_Y + PF_W) bb = PF_Y + PF_W - 1;
    tx0 = (bl - PF_X) >> 3; tx1 = (br - PF_X) >> 3;
    ty0 = (bt - PF_Y) >> 3; ty1 = (bb - PF_Y) >> 3;
    for (ty = ty0; ty <= ty1; ++ty)
        for (tx = tx0; tx <= tx1; ++tx) {
            unsigned char bm = brick_mask(tile_at(tx, ty));
            unsigned char q;
            if (!bm) continue;
            q = brick_quadrants(bl, br, bt, bb,
                                PF_X + tx * 8, PF_Y + ty * 8);
            if (q) set_tile(tx, ty, (unsigned char)(bm & ~q));
        }
}

static int bullet_tiles(Bullet *b)
{
    int px0 = b->x >> 2, py0 = b->y >> 2;
    int px1 = (b->x + 15) >> 2, py1 = (b->y + 15) >> 2;
    int tx0, tx1, ty0, ty1, tx, ty;
    int hit = 0, steel = 0, brick = 0;

    if (px0 < PF_X || py0 < PF_Y || px1 >= PF_X + PF_W || py1 >= PF_Y + PF_W)
        return 1;
    tx0 = (px0 - PF_X) >> 3; tx1 = (px1 - PF_X) >> 3;
    ty0 = (py0 - PF_Y) >> 3; ty1 = (py1 - PF_Y) >> 3;
    for (ty = ty0; ty <= ty1; ++ty)
        for (tx = tx0; tx <= tx1; ++tx) {
            unsigned char v = tile_at(tx, ty);
            unsigned char bm = brick_mask(v);
            if (bm) {
                int tlx = PF_X + tx * 8, tly = PF_Y + ty * 8;
                unsigned char q = brick_quadrants(px0, px1, py0, py1,
                                                  tlx, tly);
                if (q & bm) { hit = 1; brick = 1; }
            } else if (steel_tile(v)) {
                if (b->owner < PLAYER_MAX && level >= 3) set_tile(tx, ty, 0);
                hit = 1; steel = 1;
            } else if (v >= 0xC8 && v <= 0xCB) {
                base_die();
                hit = 1; steel = 1;
            }
        }
    if (brick) brick_clear_band(b, px0, py0, px1, py1);
    if (hit) bullet_impact_sfx(steel);
    return hit;
}

static int bullet_tanks(Bullet *b)
{
    int i;
    if (b->owner < PLAYER_MAX) {
        for (i = 0; i < 4; ++i) {
            if (!en[i].used || en[i].star) continue;
            if (bullet_tank_overlap(b, en[i].x, en[i].y)) {
                hit_enemy(i);
                return 1;
            }
        }
    } else {
        for (i = 0; i < PLAYER_MAX; ++i) {
            if (!player_active(i)) continue;
            if (bullet_tank_overlap(b, players[i].x, players[i].y)) {
                if (!players[i].shield) player_die(i);
                return 1;
            }
        }
    }
    return 0;
}

static void bullet_move(Bullet *b)
{
    int speed = b->fast ? 12 : 8, s;
    for (s = 0; s < speed; ++s) {
        switch (b->dir) {
        case 0: --b->y; break;
        case 1: --b->x; break;
        case 2: ++b->y; break;
        default: ++b->x; break;
        }
        if (bullet_tiles(b)) {
            spark_at(b->x >> 2, b->y >> 2);
            b->used = 0;
            return;
        }
        if (bullet_tanks(b)) {
            spark_at(b->x >> 2, b->y >> 2);
            b->used = 0;
            return;
        }
    }
}

static void bullets_update(void)
{
    int i, j;

    for (i = 0; i < PBULLET_MAX; ++i) if (pbul[i].used) bullet_move(&pbul[i]);
    if (!freeze_t) {
        for (i = 0; i < 4; ++i) if (ebul[i].used) bullet_move(&ebul[i]);
        for (i = 0; i < HELL_BUL_MAX; ++i) if (hbul[i].used) bullet_move(&hbul[i]);
    }

    for (i = 0; i < PBULLET_MAX; ++i) {
        if (!pbul[i].used) continue;
        for (j = 0; j < 4; ++j) {
            if (!ebul[j].used) continue;
            if (box_overlap(pbul[i].x, pbul[i].y, ebul[j].x, ebul[j].y, 16)) {
                spark_at((pbul[i].x + 8) >> 2, (pbul[i].y + 8) >> 2);
                pbul[i].used = 0;
                ebul[j].used = 0;
                break;
            }
        }
        for (j = 0; j < HELL_BUL_MAX; ++j) {
            if (!hbul[j].used) continue;
            if (box_overlap(pbul[i].x, pbul[i].y, hbul[j].x, hbul[j].y, 16)) {
                spark_at((pbul[i].x + 8) >> 2, (pbul[i].y + 8) >> 2);
                pbul[i].used = 0;
                hbul[j].used = 0;
                break;
            }
        }
    }
}

/* ---- state setup ---- */
/* Keep the existing eight-stage Contra order, then append Jackal's six
 * looping stage/boss themes.  Tracks 3..15 all loop during gameplay. */
static const unsigned char stage_music_cycle[14] = {
    3, 4, 6, 5, 7, 8, 3, 9,
    10, 11, 12, 13, 14, 15
};

static int stage_music_track(int n)
{
    return stage_music_cycle[(n - 1) % 14];
}

static void clear_entities(void)
{
    int i;
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    memset(hbul, 0, sizeof(hbul));
    memset(booms, 0, sizeof(booms));
    memset(pops, 0, sizeof(pops));
    item.used = 0;
    freeze_t = 0;
    base_wait = 0;
    hell_base_hunter = HELL_NO_HUNTER;
    /* A stage load already replaced the map; never copy the previous stage's
     * temporary base enclosure back into it. */
    saved_ok = 0;
    shovel_t = 0;
}

static void load_stage(int n)
{
    int t;

    stage = n;
    /* Every fifth stage is a hell stage: the enemy tanks get the A*
     * planner and the base hunt.  The command line may force the hell
     * mode for any other stage as well. */
    hell_mode = hell_forced || (n % 5 == 0);
    vid_pal_stage();
    vid_water_swap(0);
    bg_load_off(OFF_STAGES + (unsigned long)(n - 1) * 1024UL);

    clear_entities();
    memset(players, 0, sizeof(players));
    player_respawn_now(0);
    if (p2_active) player_respawn_now(1);

    for (t = 0; t < 4; ++t) comp_left[t] = comp_tab[n - 1][t];
    spawn_left = 20;
    spawned = 0;
    spawn_timer = 30;
    stage_ticks = 0;          /* the brick sweep starts with the round */
    wipe_row = 0;
    base_alive = 1;
    paused = 0;

    hud_icons_reset();
    hud_lives();
    hud_stage();
}

static void draw_intro_digits(void)
{
    if (stage < 10) {
        nametab[14 * 32 + 19] = (unsigned char)(0x6E + stage);
        nametab[14 * 32 + 20] = 0x11;
    } else {
        nametab[14 * 32 + 19] = (unsigned char)(0x6E + stage / 10);
        nametab[14 * 32 + 20] = (unsigned char)(0x6E + stage % 10);
    }
    bg_tile(19, 14);
    bg_tile(20, 14);
}

static void play_stage_intro_audio(void)
{
    snd_fx(SFX_START);
    snd_music_play(0);            /* original "Stage Start" jingle, once */
    snd_music_follow(stage_music_track(stage));
}

static void enter_intro_mode(int n, int wait)
{
    stage = n;
    vid_pal_select();
    bg_load_off(OFF_SELECT);
    draw_intro_digits();
    state = ST_INTRO;
    state_t = 90;
    intro_wait = wait;
    if (!wait) play_stage_intro_audio();
}

static void enter_intro(int n)
{
    enter_intro_mode(n, 0);
}

static void enter_select(void)
{
    vid_pal_select();
    bg_load_off(OFF_SELECT);
    sel_stage = 1;
    state = ST_SELECT;
    state_t = 0;
}

static void draw_select_digits(void)
{
    if (sel_stage < 10) {
        nametab[14 * 32 + 19] = (unsigned char)(0x6E + sel_stage);
        nametab[14 * 32 + 20] = 0x11;
    } else {
        nametab[14 * 32 + 19] = (unsigned char)(0x6E + sel_stage / 10);
        nametab[14 * 32 + 20] = (unsigned char)(0x6E + sel_stage % 10);
    }
    bg_tile(19, 14);
    bg_tile(20, 14);
}

static void title_footer_clear(void)
{
    int x, y;
    for (y = 200; y < 220; ++y)
        for (x = 0; x < 256; ++x)
            vid_pixel(x, y, NC_BLACK);
}

static void title_footer_draw(void)
{
    /* Cover signature: "Book8086 @ 2026.12" drawn in the 5x7 cover font. */
    static const unsigned char glyph[11][7] = {
        {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}, /* B */
        {0x00,0x00,0x0E,0x11,0x11,0x11,0x0E}, /* o */
        {0x10,0x10,0x12,0x14,0x18,0x14,0x12}, /* k */
        {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, /* 8 */
        {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, /* 0 */
        {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}, /* 6 */
        {0x00,0x00,0x00,0x00,0x00,0x00,0x00}, /* space */
        {0x0E,0x11,0x17,0x15,0x17,0x10,0x0E}, /* @ */
        {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}, /* 2 */
        {0x00,0x00,0x00,0x00,0x00,0x04,0x04}, /* . */
        {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}  /* 1 */
    };
    static const unsigned char text[18] = {
        0,1,1,2,3,4,3,5,6,7,6,8,4,8,5,9,10,8
    };
    int i, r, c;

    for (i = 0; i < 18; ++i) {
        for (r = 0; r < 7; ++r) {
            for (c = 0; c < 5; ++c) {
                if (glyph[text[i]][r] & (0x10U >> c))
                    vid_pixel(56 + i * 8 + 1 + c, 200 + r, 0x16);
            }
        }
    }
}

static void enter_title(void)
{
    vid_pal_title();
    bg_load_off(OFF_TITLE);
    title_footer_clear();
    state = ST_TITLE;
    state_t = 0;
    intro_wait = 0;
    sel_row = 0;
    paused = 0;
    two_player = 0;
    p2_active = 0;
    demo_mode = 0;
    title_idle_start = timer_ticks;
}

static void new_game_mode(int multiplayer, int select_stage)
{
    rng_seed_clock();
    score = 0;
    next_life = 20000UL;
    lives = PLAYER_LIVES;
    level = 0;
    tank_power[0] = tank_power[1] = 0;
    edit_test = 0;
    two_player = multiplayer;
    p2_active = 1;
    if (select_stage) snd_music_stop();
    enter_intro_mode(select_stage ? sel_stage : 1, select_stage);
}

static void new_game(int multiplayer)
{
    new_game_mode(multiplayer, 1);
}

static void start_demo(void)
{
    demo_mode = 1;
    new_game_mode(1, 0);
}

static void demo_next_stage(void)
{
    int next = stage % 35 + 1;

    rng_seed_clock();
    score = 0;
    next_life = 20000UL;
    /* The remaining tanks and the collected firepower carry over to the next
     * map, exactly like a cleared stage in a normal game.  Only a demo that
     * already ran out of tanks starts the next map with a full tank. */
    if (lives < 0) lives = PLAYER_LIVES;
    level = 0;
    edit_test = 0;
    two_player = 1;
    p2_active = 1;
    paused = 0;
    demo_mode = 1;
    enter_intro(next);
}

/* ---- game over "GAME OVER" font (8x8, self-made) ---- */
static const unsigned char fg_G[8] = {0x3C,0x66,0x60,0x6E,0x66,0x66,0x3C,0x00};
static const unsigned char fg_A[8] = {0x18,0x3C,0x66,0x66,0x7E,0x66,0x66,0x00};
static const unsigned char fg_M[8] = {0x63,0x77,0x7F,0x6B,0x63,0x63,0x63,0x00};
static const unsigned char fg_E[8] = {0x7E,0x60,0x60,0x7C,0x60,0x60,0x7E,0x00};
static const unsigned char fg_O[8] = {0x3C,0x66,0x66,0x66,0x66,0x66,0x3C,0x00};
static const unsigned char fg_V[8] = {0x66,0x66,0x66,0x66,0x66,0x3C,0x18,0x00};
static const unsigned char fg_R[8] = {0x7C,0x66,0x66,0x7C,0x78,0x6C,0x66,0x00};
static const unsigned char fg_SP[8] = {0,0,0,0,0,0,0,0};

static void draw_glyph(int x, int y, const unsigned char *g)
{
    int r, c;
    for (r = 0; r < 8; ++r)
        for (c = 0; c < 8; ++c)
            if (g[r] & (0x80 >> c)) vid_pixel(x + c, y + r, 0x20);
}

static void draw_gameover_text(int y)
{
    static const unsigned char *glyphs[9] = {
        fg_G, fg_A, fg_M, fg_E, fg_SP, fg_O, fg_V, fg_E, fg_R
    };
    int i;
    vid_dirty_rect(92, y, 72, 8);
    for (i = 0; i < 9; ++i)
        draw_glyph(92 + i * 8, y, glyphs[i]);
}

/* Pause banner artwork.  The English build draws the word PAUSE with the
 * same 8x8 bitmap font as the GAME OVER text (sprite OAM Y is Y + 1). */
static const unsigned char pause_glyph[5][8] = {
    {0x7C,0x82,0x82,0xF8,0x80,0x80,0x80,0x00}, /* P */
    {0x18,0x3C,0x66,0x66,0x7E,0x66,0x66,0x00}, /* A */
    {0x82,0x82,0x82,0x82,0x82,0x82,0x7C,0x00}, /* U */
    {0x7C,0x82,0x80,0x7C,0x08,0x82,0x7C,0x00}, /* S */
    {0x7E,0x60,0x60,0x7C,0x60,0x60,0x7E,0x00}  /* E */
};

static void draw_pause_text(void)
{
    int i, r, c;
    vid_dirty_rect(100, 121, 40, 8);
    for (i = 0; i < 5; ++i)
        for (r = 0; r < 8; ++r)
            for (c = 0; c < 8; ++c)
                if (pause_glyph[i][r] & (0x80 >> c))
                    vid_pixel(100 + i * 8 + c, 121 + r, 0x16);
}

/* ---- OAM composition ---- */
static OAMSpr oam[64];
static int oam_n;

static void add_spr(int x, int y, unsigned char tile, unsigned char attr)
{
    if (oam_n >= 64) return;
    oam[oam_n].x = (unsigned char)x;
    oam[oam_n].y = (unsigned char)y;
    oam[oam_n].tile = tile;
    oam[oam_n].attr = attr;
    ++oam_n;
}

static void add_obj16(int x, int y, unsigned char base, unsigned char attr)
{
    add_spr(x, y, base, attr);
    add_spr(x + 8, y, (unsigned char)(base + 2), attr);
}

static void add_star(int x, int y)
{
    unsigned char base = (unsigned char)(0xA0 + ((gframe >> 2) & 3) * 4);
    add_spr(x, y, (unsigned char)(base + 1), 3);
    add_spr(x + 8, y, (unsigned char)(base + 3), 3);
}

static unsigned char enemy_attr(EnemyT *e)
{
    unsigned char a = 2;

    if (e->art == 0xE0) a = 3;
    if (e->type == 3 && e->hp < 4 && ((gframe >> 3) & 1)) a = 3;
    if (e->carrier && ((gframe >> 3) & 1)) a = 3;
    return a;
}

static void build_oam(void)
{
    int i;

    oam_n = 0;

    /* players: 2P is added first so 1P keeps the original OAM priority */
    for (i = (p2_active ? 1 : 0); i >= 0; --i) {
        PlayerT *p = &players[i];
        if (!p->used || p->respawn) continue;
        if (p->star) add_star(p->x >> 2, p->y >> 2);
        else {
            unsigned char base = (unsigned char)(level * 0x20 + p->dir * 8 +
                                                p->anim * 4);
            unsigned char attr = i == 0 ? 0 : PLAYER_ATTR_P2;
            add_obj16(p->x >> 2, p->y >> 2, base, attr);
            if (p->shield && ((gframe >> 2) & 1)) {
                add_spr(p->x >> 2, p->y >> 2, 0x29, 2);
                add_spr((p->x >> 2) + 8, p->y >> 2, 0x2D, 2);
            }
        }
    }

    /* enemies */
    for (i = 0; i < 4; ++i) {
        EnemyT *e = &en[i];
        if (!e->used) continue;
        if (e->star) { add_star(e->x >> 2, e->y >> 2); continue; }
        {
            unsigned char base = (unsigned char)(e->art + e->dir * 8 + e->anim * 4);
            add_obj16(e->x >> 2, e->y >> 2, base, enemy_attr(e));
        }
    }

    /* bullets */
    for (i = 0; i < PBULLET_MAX; ++i)
        if (pbul[i].used) {
            static const unsigned char btab[4] = {0xB1, 0xB3, 0xB5, 0xB7};
            add_spr((pbul[i].x >> 2) - 2, (pbul[i].y >> 2) - 6,
                    btab[pbul[i].dir], 2);
        }
    for (i = 0; i < 4; ++i)
        if (ebul[i].used) {
            static const unsigned char btab[4] = {0xB1, 0xB3, 0xB5, 0xB7};
            add_spr((ebul[i].x >> 2) - 2, (ebul[i].y >> 2) - 6,
                    btab[ebul[i].dir], 2);
        }
    for (i = 0; i < HELL_BUL_MAX; ++i)
        if (hbul[i].used) {
            static const unsigned char htab[4] = {0xB1, 0xB3, 0xB5, 0xB7};
            add_spr((hbul[i].x >> 2) - 2, (hbul[i].y >> 2) - 6,
                    htab[hbul[i].dir], 2);
        }

    /* item */
    if (item.used && ((gframe >> 3) & 1)) {
        unsigned char base = (unsigned char)(0x80 + item.type * 4);
        add_spr(item.x, item.y, (unsigned char)(base + 1), 2);
        add_spr(item.x + 8, item.y, (unsigned char)(base + 3), 2);
    }

    /* explosions */
    for (i = 0; i < 8; ++i)
        if (booms[i].used) {
            unsigned char base = (unsigned char)((booms[i].kind ? 0xD0 : 0xB0) +
                                                booms[i].frame * 4);
            add_spr(booms[i].x, booms[i].y, (unsigned char)(base + 1), 3);
            add_spr(booms[i].x + 8, booms[i].y, (unsigned char)(base + 3), 3);
        }

    /* score popups */
    for (i = 0; i < 4; ++i)
        if (pops[i].used) {
            unsigned char base = (unsigned char)(0xB8 + (pops[i].val - 1) * 4);
            add_spr(pops[i].x, pops[i].y, (unsigned char)(base + 1), 3);
            add_spr(pops[i].x + 8, pops[i].y, (unsigned char)(base + 3), 3);
        }
}

/* ---- map editor: 26x26 cells, memory-only, four tiles per edited block ---- */
static const unsigned char *editor_terrain_pal(unsigned char v)
{
    static const unsigned char brick[4] = {0x0F,0x17,0x06,0x00};
    static const unsigned char steel[4] = {0x0F,0x00,0x10,0x20};
    static const unsigned char blue[4]  = {0x0F,0x3C,0x12,0x12};
    static const unsigned char green[4] = {0x0F,0x29,0x09,0x0B};
    if ((v >= 0x01 && v <= 0x0F) || (v >= 0xC8 && v <= 0xCB))
        return brick;
    if (v == 0x10) return steel;
    if (v == 0x12 || v == 0x24) return blue;
    if (v == 0x21 || v == 0x22) return green;
    return brick;
}

static int editor_terrain_palette(unsigned char v)
{
    if ((v >= 0x01 && v <= 0x0F) || (v >= 0xC8 && v <= 0xCB)) return 0;
    if (v == 0x10) return 3;
    if (v == 0x12 || v == 0x24) return 1;
    if (v == 0x21 || v == 0x22) return 2;
    return 0;
}

static void editor_paint_cell(void)
{
    unsigned char v = edit_brushes[edit_brush];
    int col = edit_x + 2, row = edit_y + 2;
    int ai = 960 + (row >> 2) * 8 + (col >> 2);
    /* Same NES attribute quadrant as VIDEO.C: bits 0-1 top-left,
     * 2-3 top-right, 4-5 bottom-left, 6-7 bottom-right. */
    int shift = ((row & 2) << 1) + (col & 2);
    int bx = (edit_x / 2) * 2, by = (edit_y / 2) * 2;
    int dx, dy;

    nametab[row * 32 + col] = v ? v : EDIT_GRID;
    nametab[ai] = (unsigned char)((nametab[ai] & ~(3 << shift)) |
                                  (editor_terrain_palette(v) << shift));
    /* One attribute byte covers four tiles; refresh only that 2x2 block. */
    for (dy = 0; dy < 2; ++dy)
        for (dx = 0; dx < 2; ++dx)
            bg_tile(bx + dx + 2, by + dy + 2);
}

static void enter_editor(void)
{
    int x, y;

    two_player = 0;
    p2_active = 0;
    load_stage(1);
    memset(nametab, 0, sizeof(nametab));
    for (y = 2; y < 28; ++y)
        for (x = 2; x < 28; ++x)
            nametab[y * 32 + x] = EDIT_GRID;
    for (y = 0; y < 30; ++y)
        for (x = 0; x < 32; ++x)
            if (x < 2 || x > 27 || y < 2 || y > 27)
                nametab[y * 32 + x] = 0x11;
    set_tile(12, 24, 0xC8); set_tile(13, 24, 0xC9);
    set_tile(12, 25, 0xCA); set_tile(13, 25, 0xCB);
    for (x = 0; x < 24; ++x)
        nametab[28 * 32 + 3 + x] = 0;
    bg_compose();
    edit_x = 0; edit_y = 0; edit_brush = 15;
    edit_repeat = 0; edit_dir = -1; edit_test = 0;
    state = ST_EDITOR;
    state_t = 0;
}

static void update_editor(void)
{
    static const unsigned char keys[4] = {SC_W, SC_A, SC_S, SC_D};
    int i, want = -1;

    for (i = 0; i < 4; ++i) if (KB_PRESSED(keys[i])) want = i;
    if (want >= 0) {
        edit_dir = want;
        edit_repeat = 10;
    } else if (edit_dir >= 0 && KB_HELD(keys[edit_dir])) {
        if (edit_repeat > 0) --edit_repeat;
        else want = edit_dir;
    } else edit_dir = -1;

    if (want >= 0) {
        if (want == 0 && edit_y > 0) --edit_y;
        else if (want == 1 && edit_x > 0) --edit_x;
        else if (want == 2 && edit_y < 25) ++edit_y;
        else if (want == 3 && edit_x < 25) ++edit_x;
        editor_paint_cell();
    }

    if (KB_PRESSED(SC_J) || KB_PRESSED(SC_U)) {
        if (--edit_brush < 0) edit_brush = 23;
    }
    if (KB_PRESSED(SC_K) || KB_PRESSED(SC_I)) {
        if (++edit_brush >= 24) edit_brush = 0;
    }
    if (KB_PRESSED(SC_SPACE)) editor_paint_cell();
    if (KB_PRESSED(SC_ENTER)) {
        memcpy(edit_map, nametab, sizeof(edit_map));
        edit_test = 1;
        load_stage(1);
        memcpy(nametab, edit_map, sizeof(nametab));
        for (i = 0; i < 960; ++i)
            if (nametab[i] == EDIT_GRID) nametab[i] = 0;
        hud_icons_reset();
        hud_lives();
        hud_stage();
        bg_compose();
        state = ST_PLAY;
    }
}

static void editor_outline(int x, int y, int w, int h, unsigned char code)
{
    int i;
    vid_dirty_rect(x, y, w, h);
    for (i = 0; i < w; ++i) {
        vid_pixel(x + i, y, code);
        vid_pixel(x + i, y + h - 1, code);
    }
    for (i = 1; i < h - 1; ++i) {
        vid_pixel(x, y + i, code);
        vid_pixel(x + w - 1, y + i, code);
    }
}

static const unsigned char editor_font[36][5] = {
    {14,17,17,31,17},{14,17,30,17,30},{30,17,17,17,30},
    {14,17,17,17,14},{31,16,30,16,31},{31,16,30,16,16},
    {14,17,23,16,14},{17,17,31,17,17},{14, 4, 4, 4,14},
    { 7, 2, 2,18,12},{17,18,28,18,17},{16,16,16,16,31},
    {17,27,21,17,17},{17,25,21,19,17},{14,17,17,17,14},
    {30,17,30,16,16},{14,17,21,18,13},{30,17,30,20,17},
    {15,16,14, 1,30},{31, 4, 4, 4, 4},{17,17,17,17,14},
    {17,17,17,10, 4},{17,17,21,27,17},{17,10, 4,10,17},
    {17,10, 4, 4, 4},{31, 2, 4, 8,31},{14,17, 1, 1,14},
    {30, 1,14,16,14},{14,17,14,17,14},{31,16,14, 1,30},
    {14,17,17,27,17},{31, 4, 4, 4, 4},{17,17,17,17,14},
    {17,17,17,10, 4},{14,17,15, 1,30},{14,17,14,17,14}
};

static void editor_text(const char *s, int x, int y)
{
    int n = 0;
    vid_dirty_rect(x, y, 156, 6);
    while (*s && n < 39) {
        unsigned char ch = (unsigned char)*s++;
        int k = -1, row, col;
        if (ch >= 'A' && ch <= 'Z') k = ch - 'A';
        else if (ch >= '0' && ch <= '9') k = ch - '0' + 26;
        else if (ch == '-') k = 26;
        if (k >= 0)
            for (row = 0; row < 5; ++row)
                for (col = 0; col < 3; ++col)
                    if (editor_font[k][row] & (4 >> col))
                        vid_pixel(x + n * 4 + col, y + row, 0x30);
        ++n;
    }
}

static void render_editor(void)
{
    int x = 16 + edit_x * 8, y = 16 + edit_y * 8;
    int i;

    editor_text("WASD MOVE J K TILE SPACE DRAW ENTER TEST", 16, 4);
    editor_text("ESC EXIT", 16, 11);
    tile8(x, y, edit_brushes[edit_brush], editor_terrain_pal(edit_brushes[edit_brush]));
    editor_outline(x - 1, y - 1, 10, 10, 0x16);

    /* Preview every supported terrain type with its own NES palette. */
    vid_dirty_rect(40, 224, 192, 8);
    for (i = 0; i < 24; ++i)
        tile8(40 + i * 8, 224, edit_brushes[i],
              editor_terrain_pal(edit_brushes[i]));
    editor_outline(40 + edit_brush * 8 - 1, 223, 10, 10, 0x30);
}

/* ---- F1 frame counter ---- */
/* The left strip outside NES coordinates is painted gray by VIDEO.C.  The
 * counter sits in its top as a pair of the HUD's own 8x8 digit tiles
 * (0x6E..0x77), drawn white; its background matches the gray panel. */
#define FPS_X 8
#define FPS_Y 2
#define FPS_W 16
#define FPS_H 8
static unsigned char fps_overlay_drawn;

static void fps_overlay(void)
{
    int row, col, v;

    if (!fps_show && !fps_overlay_drawn) return;
    for (row = 0; row < FPS_H; ++row)
        for (col = 0; col < FPS_W; ++col)
            vid_status_pixel(FPS_X + col, FPS_Y + row, NC_SIDE);
    fps_overlay_drawn = 0;
    if (!fps_show) return;

    v = (int)fps_value;
    if (v > 99) v = 99;
    vid_status_tile(FPS_X, FPS_Y, (unsigned char)(0x6E + v / 10));
    vid_status_tile(FPS_X + 8, FPS_Y, (unsigned char)(0x6E + v % 10));
    fps_overlay_drawn = 1;
}

static void fps_handle_key(void)
{
    if (KB_PRESSED(SC_F1)) fps_show = (unsigned char)!fps_show;
}

/* ---- audio output ---- */
/* The M key moves the effects between the sound card and the PC speaker.
 * A machine without a card (the HP 200lx) keeps the speaker, so the label
 * in the side panel always shows what is really playing. */
static void sound_handle_key(void)
{
    if (!KB_PRESSED(SC_M)) return;
    snd_fx_backend_toggle();
}

/* A 5x7 label font for the side panel: the output characters plus the digits
 * of the brick-sweep countdown.  Bit 4 is the leftmost pixel. */
static const unsigned char fx_font[19][7] = {
    {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}, /* F */
    {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}, /* X */
    {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}, /* O */
    {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}, /* P */
    {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}, /* L */
    {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}, /* S */
    {0x11,0x12,0x14,0x18,0x14,0x12,0x11}, /* K */
    {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}, /* H */
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}, /* E */
    {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}, /* 0 */
    {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}, /* 1 */
    {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}, /* 2 */
    {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E}, /* 3 */
    {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, /* 4 */
    {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}, /* 5 */
    {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}, /* 6 */
    {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}, /* 7 */
    {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, /* 8 */
    {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}  /* 9 */
};
#define FXC_F 0
#define FXC_X 1
#define FXC_O 2
#define FXC_P 3
#define FXC_L 4
#define FXC_S 5
#define FXC_K 6
#define FXC_H 7
#define FXC_E 8
#define FXC_0 9

static void fx_label_text(int x, int y, const unsigned char *chars, int n)
{
    int i, r, c;

    for (i = 0; i < n; ++i) {
        for (r = 0; r < 7; ++r) {
            for (c = 0; c < 5; ++c) {
                if (fx_font[chars[i]][r] & (0x10U >> c))
                    vid_status_pixel(x + i * 6 + c, y + r, FX_LABEL_COLOR);
            }
        }
    }
}

/* The panel is repainted whenever the background is rebuilt, so the label
 * is drawn every frame instead of only when the output changes. */
static void fx_label_draw(void)
{
    static const unsigned char lab_fx[2] = { FXC_F, FXC_X };
    static const unsigned char lab_hell[4] = { FXC_H, FXC_E, FXC_L, FXC_L };
    static const unsigned char lab_opl[3] = { FXC_O, FXC_P, FXC_L };
    static const unsigned char lab_spk[3] = { FXC_S, FXC_P, FXC_K };
    int row, col;

    if (hell_mode) fx_label_text(FX_LABEL_X, FX_LABEL_Y, lab_hell, 4);
    else fx_label_text(FX_LABEL_X, FX_LABEL_Y, lab_fx, 2);
    if (snd_fx_backend() == FXB_SPK)
        fx_label_text(FX_LABEL_X, FX_LABEL_Y + 9, lab_spk, 3);
    else
        fx_label_text(FX_LABEL_X, FX_LABEL_Y + 9, lab_opl, 3);

    /* The brick-sweep countdown sits one line below the output label: 30
     * seconds normally and 15 in a hell round.  The area is cleared first so
     * it disappears on the title and credits. */
    for (row = 0; row < 8; ++row)
        for (col = 0; col < 26; ++col)
            vid_status_pixel(FX_LABEL_X + col, FX_LABEL_Y + 18 + row, NC_SIDE);
    if (state == ST_PLAY) {
        unsigned char digits[2];
        int start = hell_mode ? BRICK_WIPE_HELL_TICKS : BRICK_WIPE_TICKS;
        int max = hell_mode ? 15 : 30;
        int sec = (start - stage_ticks + AI_TICKS_PER_SECOND - 1)
                  / AI_TICKS_PER_SECOND;
        if (sec < 0) sec = 0;
        if (sec > max) sec = max;
        digits[0] = (unsigned char)(FXC_0 + sec / 10);
        digits[1] = (unsigned char)(FXC_0 + sec % 10);
        fx_label_text(FX_LABEL_X, FX_LABEL_Y + 18, digits, 2);
    }
}

/* ---- per-state update ---- */
/* Both endings are deferred until the last explosion has played; the demo
 * then moves to the next map, a normal game to clear or game over. */
static void finish_base_lost(void)
{
    base_wait = 0;
    if (demo_mode) {
        demo_next_stage();
        return;
    }
    state = ST_GAMEOVER;
    go_phase = 0;
    state_t = 100;
    snd_music_play(1);            /* original "Game Over" theme */
}

static void finish_stage_clear(void)
{
    if (demo_mode) {
        demo_next_stage();
        return;
    }
    state = ST_CLEAR;
    state_t = 120;
    snd_fx(SFX_CLEAR);
    snd_music_play(2);            /* original "Got High Score" theme */
}

static void update_play(void)
{
    int i;

    if (paused) return;

    if (base_wait) {
        /* The base is gone: freeze the battle and let its explosion play. */
        update_effects();
        if (!fx_busy()) finish_base_lost();
        return;
    }

    /* A round that drags on loses its brick walls from the top: after half a
     * minute (15 seconds in a hell round) one field row falls every second,
     * so the tanks can reach each other instead of the stage stalling. */
    {
        int start = hell_mode ? BRICK_WIPE_HELL_TICKS : BRICK_WIPE_TICKS;
        if (stage_ticks < start + BRICK_WIPE_ROWS * AI_TICKS_PER_SECOND)
            ++stage_ticks;
        if (stage_ticks >= start && wipe_row < BRICK_WIPE_ROWS) {
            int due = (stage_ticks - start) / AI_TICKS_PER_SECOND;
            while (wipe_row <= due && wipe_row < BRICK_WIPE_ROWS) {
                wipe_brick_row(wipe_row);
                ++wipe_row;
            }
        }
    }

    player_update(0);
    if (p2_active) player_update(1);

    for (i = 0; i < 4; ++i) if (en[i].used) enemy_update(i);

    bullets_update();
    if (state != ST_PLAY) return;
    if (base_wait) {
        update_effects();
        if (!fx_busy()) finish_base_lost();
        return;
    }

    if (item.used) item_update();

    update_effects();

    if (freeze_t) --freeze_t;
    if (p_frozen_t) --p_frozen_t;
    if (shovel_t) {
        --shovel_t;
        if (shovel_t == 0) {
            shovel_off();
        } else if (shovel_t < 180) {
            /* blink steel/brick (or brick/empty after an enemy shovel)
             * during the last 3 seconds */
            unsigned char a = shovel_enemy ? 0x00 : SHOVEL_STEEL;
            unsigned char want = ((shovel_t >> 3) & 1) ? 0x0F : a;
            int k;
            for (k = 0; k < 8; ++k)
                set_tile(base_ring[k][0], base_ring[k][1], want);
        }
    }

    try_spawn();

    /* The last enemy's explosion and score popup finish before the clear
     * jingle or the next demo map. */
    if (spawn_left == 0 && alive_enemies() == 0 && !fx_busy())
        finish_stage_clear();
}

static void update(void)
{
    if (demo_mode && any_key_pressed()) {
        enter_title();
        return;
    }

    switch (state) {
    case ST_TITLE:
        if (any_key_pressed()) title_idle_start = timer_ticks;
        else if (timer_ticks - title_idle_start >=
                 (unsigned long)TITLE_IDLE_SECONDS * 60UL) {
            start_demo();
            break;
        }
        if (KB_PRESSED(SC_W) || KB_PRESSED(SC_UP)) {
            sel_row = (sel_row + 2) % 3;
        }
        if (KB_PRESSED(SC_S) || KB_PRESSED(SC_DOWN)) {
            sel_row = (sel_row + 1) % 3;
        }
        if (KB_PRESSED(SC_ENTER) || KB_PRESSED(SC_SPACE) ||
            KB_PRESSED(SC_J) || KB_PRESSED(SC_K)) {
            if (sel_row == 0) new_game(0);
            else if (sel_row == 1) new_game(1);
            else enter_editor();
        }
        if (KB_PRESSED(SC_ESC)) quit = 1;
        break;

    case ST_SELECT:
        if (KB_PRESSED(SC_W) || KB_PRESSED(SC_UP) ||
            KB_PRESSED(SC_D) || KB_PRESSED(SC_RIGHT)) {
            ++sel_stage;
            if (sel_stage > 35) sel_stage = 1;
            draw_select_digits();
        }
        if (KB_PRESSED(SC_S) || KB_PRESSED(SC_DOWN) ||
            KB_PRESSED(SC_A) || KB_PRESSED(SC_LEFT)) {
            --sel_stage;
            if (sel_stage < 1) sel_stage = 35;
            draw_select_digits();
        }
        if (KB_PRESSED(SC_ENTER) || KB_PRESSED(SC_SPACE) ||
            KB_PRESSED(SC_J) || KB_PRESSED(SC_K)) {
            rng_seed_clock();
            score = 0;
            next_life = 20000UL;
            lives = PLAYER_LIVES;
            level = 0;
            tank_power[0] = tank_power[1] = 0;
            edit_test = 0;
            two_player = 0;
            p2_active = 1;
            snd_music_stop();
            enter_intro_mode(sel_stage, 1);
        }
        if (KB_PRESSED(SC_ESC)) enter_title();
        break;

    case ST_EDITOR:
        update_editor();
        break;

    case ST_INTRO:
        if (intro_wait) {
            if (KB_PRESSED(SC_J) || KB_PRESSED(SC_HOME)) {
                if (--stage < 1) stage = 35;
                sel_stage = stage;
                draw_intro_digits();
            }
            if (KB_PRESSED(SC_K) || KB_PRESSED(SC_END)) {
                if (++stage > 35) stage = 1;
                sel_stage = stage;
                draw_intro_digits();
            }
            if (KB_PRESSED(SC_ENTER) || KB_PRESSED(SC_SPACE)) {
                intro_wait = 0;
                play_stage_intro_audio();
                load_stage(stage);
                state = ST_PLAY;
            }
        } else if (--state_t <= 0) {
            load_stage(stage);
            state = ST_PLAY;
        }
        break;

    case ST_PLAY:
        if (edit_test && KB_PRESSED(SC_SPACE)) {
            memcpy(nametab, edit_map, sizeof(nametab));
            clear_entities();
            bg_compose();
            edit_test = 0;
            state = ST_EDITOR;
            break;
        }
        if (KB_PRESSED(SC_ENTER)) {
            paused = !paused;
            snd_fx(SFX_PAUSE);
        }
        if (!paused) {
            if ((gframe & 31) == 0) vid_water_swap((gframe >> 5) & 1);
        }
        update_play();
        break;

    case ST_CLEAR:
        if (--state_t <= 0) {
            if (stage >= 35) {
                vid_pal_credits();
                bg_load_off(OFF_CREDITS);
                state = ST_GAMEOVER;
                go_phase = 2;
                state_t = 300;
            } else {
                enter_intro(stage + 1);
            }
        }
        break;

    case ST_GAMEOVER:
        if (go_phase == 0) {
            int i;
            for (i = 0; i < 8; ++i)
                if (booms[i].used) {
                    ++booms[i].t;
                    if (booms[i].t >= (booms[i].kind ? 11 : 2) * 3)
                        booms[i].used = 0;
                    else booms[i].frame = (unsigned char)(booms[i].t / 3);
                }
            if (--state_t <= 0) {
                go_phase = 1;
                state_t = 110;
            }
        } else if (go_phase == 1) {
            if (--state_t <= 0) {
                vid_pal_credits();
                bg_load_off(OFF_CREDITS);
                go_phase = 2;
                state_t = 300;
            }
        } else {
            if (--state_t <= 0) enter_title();
        }
        break;
    }
}

/* ---- rendering ---- */
static void render(void)
{
    if (state == ST_GAMEOVER && go_phase == 1) {
        int p = 110 - state_t;
        int y;
        vid_clear(0x0F);
        if (p > 92) p = 92;
        y = 208 - p;
        draw_gameover_text(y);
        return;
    }

    vid_begin_frame();

    switch (state) {
    case ST_TITLE:
        title_footer_draw();
        if (!((gframe >> 4) & 1)) {
            OAMSpr cur[2];
            int y = 131 + sel_row * 16;
            cur[0].y = (unsigned char)y; cur[0].x = 64;
            cur[0].tile = 0x18; cur[0].attr = 0;
            cur[1].y = (unsigned char)y; cur[1].x = 72;
            cur[1].tile = 0x1A; cur[1].attr = 0;
            spr_render(cur, 2);
        }
        break;

    case ST_SELECT:
        if ((gframe >> 3) & 1) {
            OAMSpr cur[2];
            cur[0].y = 123; cur[0].x = 152;
            cur[0].tile = 0x18; cur[0].attr = 0;
            cur[1].y = 123; cur[1].x = 160;
            cur[1].tile = 0x1A; cur[1].attr = 0;
            spr_render(cur, 2);
        }
        break;

    case ST_EDITOR:
        render_editor();
        break;

    case ST_INTRO:
        break;

    case ST_PLAY:
    case ST_CLEAR:
        if (paused) draw_pause_text();
        else {
            build_oam();
            spr_render(oam, oam_n);
        }
        break;

    case ST_GAMEOVER:
        if (go_phase == 0) {
            build_oam();
            spr_render(oam, oam_n);
        } else if (go_phase == 2) {
            /* credits screen */
        }
        break;
    }
}

/* ---- main ---- */
static int exit_requested(void)
{
    if (KB_PRESSED(SC_ESC)) {
        quit = 1;
        return 1;
    }
    return 0;
}

/* Fractional accumulator: 180 logic units per display tick, 100 per update.
 * It yields 18 updates in ten ticks without changing video or audio timing. */
static int game_logic_steps(void)
{
    int steps = 0;
    game_speed_accum += GAME_LOGIC_PERCENT;
    while (game_speed_accum >= 100) {
        game_speed_accum -= 100;
        ++steps;
    }
    return steps;
}

/* Return 0 for normal menu startup, 1..35 for a direct stage, or -1 for
 * malformed arguments.  Keep parsing strict so a typo cannot load bad data. */
static int command_line_stage(int argc, char **argv)
{
    int n = 0, i;

    if (argc == 1) return 0;
    if (argc != 2) return -1;
    for (i = 0; argv[1][i]; ++i) {
        unsigned char ch = (unsigned char)argv[1][i];
        if (ch < '0' || ch > '9') return -1;
        n = n * 10 + ch - '0';
        if (n > 35) return -1;
    }
    if (n < 1) return -1;
    return n;
}

/* "hell" starts the game with the enemy tanks using the A* planner.
 * "hell <stage>" does the same on a chosen stage. */
static int command_line_hell(int argc, char **argv)
{
    int i;
    if (argc < 2) return 0;
    if (argv[1][0] != 'h' && argv[1][0] != 'H') return 0;
    if (argv[1][1] != 'e' && argv[1][1] != 'E') return 0;
    if (argv[1][2] != 'l' && argv[1][2] != 'L') return 0;
    if (argv[1][3] != 'l' && argv[1][3] != 'L') return 0;
    if (argv[1][4] != 0 && argv[1][4] != ' ') return 0;
    for (i = 4; argv[1][i]; ++i)
        if (argv[1][i] != ' ') return 0;
    return 1;
}

#ifndef BC_SELFTEST
int main(int argc, char **argv)
{
    int start_stage = command_line_stage(argc, argv);
    int rc;

    if (argc >= 2 && command_line_hell(argc, argv)) {
        /* "BCITY.EXE hell [stage]": the enemy tanks get the A* planner
         * on a stage that would not be a hell stage anyway. */
        hell_forced = 1;
        hell_mode = 1;
        if (argc == 3) {
            start_stage = command_line_stage(2, argv + 1);
            if (start_stage < 0) {
                printf("Usage: BCITY.EXE hell [stage 1-35]\n");
                return 2;
            }
        } else if (argc > 3) {
            printf("Usage: BCITY.EXE hell [stage 1-35]\n");
            return 2;
        } else {
            start_stage = 1;
        }
    } else if (start_stage < 0) {
        printf("Usage: BCITY.EXE [stage 1-35 | hell [stage 1-35]]\n");
        return 2;
    }
    rc = data_load();
    if (rc != 0) {
        printf("DATA.BIN load error %d\n", rc);
        return rc;
    }
    if (vid_init() != 0) {
        printf("No supported graphics mode available\n");
        data_free();
        return 1;
    }
    kb_init();
    timer_init();
    snd_init();
    if (start_stage) {
        sel_stage = start_stage;
        new_game_mode(0, 1);
        load_stage(start_stage);
        play_stage_intro_audio();
        state = ST_PLAY;
    } else {
        enter_title();
    }

    fps_reset();
    while (!quit) {
        int steps;
        wait_frame();
        steps = game_logic_steps();
        kb_update();
        if (exit_requested()) break;
        fps_handle_key();
        sound_handle_key();
        while (steps-- > 0 && !quit) {
            /* Audio sequencing and OPL writes are driven by the PIT interrupt. */
            ++gframe;
            update();
            /* A make code belongs to the first logic update only, even when
             * this display tick contains two updates. */
            kb_update();
        }
        if (!frame_should_skip()) {
            render();
            fps_overlay();
            fx_label_draw();
            vid_blit();
        }
        fps_note_frame();
    }

    vid_done();
    snd_done();
    timer_done();
    kb_done();
    data_free();
    return 0;
}
#endif

#ifdef BC_SELFTEST
static void test_capture(const char *name)
{
    unsigned char pal[768], row[960], hdr[32];
#ifdef BC_CROP_VIEW
    int h = 200;
#else
    int h = vid_nes_x ? 240 : 200;
#endif
    int i, x, y, hn;
    FILE *f;
    for (i = 0; i < 256; ++i) {
        /* VGA reads the palette through the read-index register at 3C7;
         * 3C8 is the write index. */
        outportb(0x3C7, (unsigned char)i);
        pal[i * 3] = (unsigned char)(inportb(0x3C9) << 2);
        pal[i * 3 + 1] = (unsigned char)(inportb(0x3C9) << 2);
        pal[i * 3 + 2] = (unsigned char)(inportb(0x3C9) << 2);
    }
    /* This Turbo C build rejects _open() with O_CREAT, so write through
     * stdio in binary mode.  Text mode must be avoided: the pixel data
     * contains 0x1A, which would truncate the file. */
    f = fopen(name, "wb");
    if (f == NULL) {
        FILE *ef = fopen("CAPERR.TXT", "a");
        if (ef) {
            fprintf(ef, "%s failed errno=%d\n", name, errno);
            fclose(ef);
        }
        return;
    }
    hn = sprintf(hdr, "P6\n320 %d\n255\n", h);
    if (fwrite(hdr, 1, (size_t)hn, f) != (size_t)hn) {
        FILE *ef = fopen("CAPERR.TXT", "a");
        if (ef) {
            fprintf(ef, "%s header write failed errno=%d\n", name, errno);
            fclose(ef);
        }
        fclose(f);
        return;
    }
    for (y = 0; y < h; ++y) {
        for (x = 0; x < 320; ++x) {
            unsigned char c = fb[(unsigned long)y * 320 + x];
            row[x * 3] = pal[c * 3];
            row[x * 3 + 1] = pal[c * 3 + 1];
            row[x * 3 + 2] = pal[c * 3 + 2];
        }
        if (fwrite(row, 1, 960, f) != 960) {
            FILE *ef = fopen("CAPERR.TXT", "a");
            if (ef) {
                fprintf(ef, "%s row %d write failed errno=%d\n", name, y, errno);
                fclose(ef);
            }
            break;
        }
    }
    fclose(f);
}

static void test_frame(const char *name)
{
    render();
    vid_blit();
    test_capture(name);
}

/* Lit pixels of the 5x7 text line starting at y in the label column. */
static int count_label_pixels(int y)
{
    int i, j, n = 0;
    for (i = 0; i < 7; ++i)
        for (j = 0; j < 14; ++j)
            if (fb[(unsigned long)(y + i) * SCR_W + FX_LABEL_X + j] ==
                FX_LABEL_COLOR)
                ++n;
    return n;
}

/* Dump the raw palette codes of the frame buffer.  The VGA DAC cannot be
 * read back reliably, so comparing colour numbers is the only exact way to
 * verify the rendering against the reference. */
static void test_dump_codes(const char *name)
{
    static unsigned char row[320];
    FILE *f = fopen(name, "wb");
    int x, y;

    if (f == NULL) return;
    fprintf(f, "P6\n320 200\n255\n");
    for (y = 0; y < 200; ++y) {
        for (x = 0; x < 320; ++x)
            row[x] = fb[(unsigned long)y * 320 + x];
        fwrite(row, 1, 320, f);
    }
    fclose(f);
}

static void test_tap(unsigned char sc)
{
    kb_test_key(sc, 1);
    kb_update();
    update();
    kb_test_key(sc, 0);
    kb_update();
}

/* Convert a NES source pixel to the physical framebuffer used by the build. */
static void test_phys_xy(int x, int y, int *dx, int *dy)
{
#ifdef BC_CROP_VIEW
    *dx = 32 + x;
    *dy = y - 20;
#else
    *dx = vid_nes_x ? vid_nes_x + x : ((x * 5) >> 2);
    *dy = vid_nes_x ? y : ((y * 5) / 6);
#endif
}

/* Read the four quadrants of a playfield tile straight out of the frame
 * buffer.  Bit 1 = top-left, 2 = top-right, 4 = bottom-left, 8 = bottom-right,
 * matching the brick mask encoding used by the stage data. */
static unsigned char test_tile_visual(int tx, int ty)
{
    int qx = PF_X + tx * 8, qy = PF_Y + ty * 8;
    unsigned char flags = 0;
    int q;

    for (q = 0; q < 4; ++q) {
        int x0 = qx + (q & 1) * 4;
        int y0 = qy + (q >> 1) * 4;
        int px, py, ink = 0;
        for (py = y0; py < y0 + 4; ++py)
            for (px = x0; px < x0 + 4; ++px) {
                int dx, dy;
                test_phys_xy(px, py, &dx, &dy);
                if (dx < 0 || dx >= SCR_W || dy < 0 || dy >= SCR_H) continue;
                if (fb[(unsigned long)dy * SCR_W + dx] != NC_BLACK) ink = 1;
            }
        if (ink) flags |= (unsigned char)(1 << q);
    }
    return flags;
}

int main(void)
{
    FILE *log;
    int i, moved, input_ok, editor_ok, brick_ok, tank_ok, flow_ok;
    int theme_once_ok, contra_loop_ok, jackal_ok, music_cycle_ok;
    int queue_ok, fx_ok, isr_music_ok;
    int music_data_ok, item_ok, hitbox_ok, two_ok, volume_ok;
    int title_ok, single_ok, logic_clock_ok, logic_steps, edge_count;
    int demo_ok;
    int motion_ok, terrain_ok, intro_ok;
    int hell_ok, hell_items_ok, hell_steel_ok, hell_water_ok;
    int hell_stage_ok;
    int hell_spawn_ok;
    unsigned char before;

    if (data_load()) return 1;
    if (vid_init()) return 2;
    kb_init();
    snd_init();
    log = fopen("TEST.LOG", "w");
    if (log == NULL) return 3;

    /* A machine without a sound card (the HP 200lx) must fall back to the
     * PC speaker and run without any background music. */
    {
        int noopl_ok;
        int music_before = snd_test_music_init_count();

        /* Without a card the music file is never opened, so the machine
         * runs with effects only and no background music. */
        snd_test_force_no_opl(1);
        snd_init();
        noopl_ok = !snd_test_present() && snd_test_fx_backend() == FXB_SPK &&
                   snd_test_music_init_count() == music_before;
        snd_fx(SFX_FIRE);
        noopl_ok = noopl_ok && snd_test_spk_active() &&
                   (snd_test_spk_port() & 0x03) == 0x03;
        for (i = 0; i < 30; ++i) snd_isr_tick();
        noopl_ok = noopl_ok && !snd_test_spk_active() &&
                   (snd_test_spk_port() & 0x03) == 0;
        fprintf(log, "no opl present=%d backend=%d music inits=%d ok=%d\n",
                snd_test_present(), snd_test_fx_backend(),
                snd_test_music_init_count(), noopl_ok);
        snd_test_force_no_opl(0);
        snd_init();
    }

#ifdef BC386
    fprintf(log, "target=386 movsd=1\n");
#else
    fprintf(log, "target=8086\n");
#endif
    fprintf(log, "mem copy lengths 0..48 ok=%d\n", vid_move_selftest());
    fprintf(log, "audio present=%d opl3=%d music tracks=%d size=%lu native23=%02X native28=%02X native2B=%02X\n",
            snd_test_present(), snd_test_opl3(), snd_test_music_count(),
            snd_test_music_size(), snd_test_native_reg(0x23),
            snd_test_native_reg(0x28), snd_test_native_reg(0x2B));
    volume_ok = snd_test_music_value(0x48, 0x20) == 0x1B &&
                snd_test_music_value(0x4B, 0x20) == 0x13 &&
                snd_test_music_value(0x4D, 0x03) == 0x00 &&
                snd_test_music_value(0x4B, 0x0E) == 0x01 &&
                snd_test_music_value(0x4B, 0x0D) == 0x00 &&
                snd_test_music_value(0x40, 0x20) == 0x20 &&
                snd_test_music_value(0x47, 0x20) == 0x20 &&
                snd_test_music_value(0x4E, 0x20) == 0x20 &&
                snd_test_music_value(0x48, 0xC0) == 0xC0 &&
                snd_test_channel_value(0xC3, 0x30) == 0x30 &&
                snd_test_channel_value(0xC4, 0x31) == 0x31 &&
                snd_test_channel_value(0xC5, 0xF0) == 0x30;
    fprintf(log, "BGM volume x2=%d feedback=%02x\n", volume_ok,
            snd_test_channel_value(0xC3, 0x30));
    snd_music_play(0);
    for (i = 0; i < 300; ++i) snd_isr_tick();
    music_data_ok = snd_test_music_count() == 16 &&
                    snd_test_music_size() == 322780UL &&
                    snd_test_music_track_size(9) == 18246UL &&
                    snd_test_music_track_size(11) == 45736UL &&
                    snd_test_music_track_size(15) == 26358UL;
    theme_once_ok = music_data_ok && !snd_test_music_active() &&
                    !snd_test_music_loops();
    fprintf(log, "music data count=%d size=%lu trk9=%lu trk11=%lu trk15=%lu ok=%d\n",
            snd_test_music_count(), snd_test_music_size(),
            snd_test_music_track_size(9), snd_test_music_track_size(11),
            snd_test_music_track_size(15), music_data_ok);
    fprintf(log, "theme once active=%d loops=%d ok=%d\n",
            snd_test_music_active(), snd_test_music_loops(), theme_once_ok);

    snd_music_play(0);
    snd_music_follow(3);
    for (i = 0; i < 270; ++i) snd_isr_tick();
    contra_loop_ok = snd_test_music_active() && snd_test_music_track() == 3 &&
                     snd_test_music_loops() && snd_test_music_frame() >= 4;
    fprintf(log, "contra follow track=%d frame=%u loops=%d ok=%d io=%d slots=%d,%d\n",
            snd_test_music_track(), snd_test_music_frame(),
            snd_test_music_loops(), contra_loop_ok, snd_test_music_io_error(),
            snd_test_music_loaded(0), snd_test_music_loaded(1));
    snd_music_stop();

    music_cycle_ok = stage_music_track(9) == 10 &&
                     stage_music_track(10) == 11 &&
                     stage_music_track(11) == 12 &&
                     stage_music_track(12) == 13 &&
                     stage_music_track(13) == 14 &&
                     stage_music_track(14) == 15 &&
                     stage_music_track(15) == 3;
    jackal_ok = music_cycle_ok;
    for (i = 10; i <= 15; ++i) {
        int j;
        snd_music_play(i);
        for (j = 0; j < 8; ++j) snd_isr_tick();
        jackal_ok = jackal_ok && snd_test_music_active() &&
                    snd_test_music_track() == i &&
                    snd_test_music_loops() &&
                    snd_test_music_frame() == 8 &&
                    snd_test_music_io_error() == 0;
    }
    /* The longest Jackal track has 5839 frames.  Advance one frame past its
     * end to verify that the enlarged buffer survives a complete loop. */
    snd_music_play(11);
    for (i = 0; i < 5840; ++i) snd_isr_tick();
    jackal_ok = jackal_ok && snd_test_music_active() &&
                snd_test_music_track() == 11 && snd_test_music_loops() &&
                snd_test_music_frame() == 1 &&
                snd_test_music_io_error() == 0;
    fprintf(log, "jackal tracks cycle=%d play=%d io=%d slots=%d,%d\n",
            music_cycle_ok, jackal_ok, snd_test_music_io_error(),
            snd_test_music_loaded(0), snd_test_music_loaded(1));
    snd_music_stop();
    snd_test_opl_flush();

    /* Main-loop producers and ISR consumers share the same ring buffer. */
    fx_ok = 1;
    if (snd_test_present()) {
        if (snd_test_fx_backend() == FXB_SPK) snd_fx_backend_toggle();
        snd_fx(SFX_FIRE);
        fx_ok = snd_test_fx_active() && snd_test_opl_pending() > 0;
        for (i = 0; i < 30; ++i) snd_isr_tick();
        fx_ok = fx_ok && !snd_test_fx_active() && snd_test_opl_pending() == 0;
    }
    fprintf(log, "sfx queue drain ok=%d pending=%u\n",
            fx_ok, snd_test_opl_pending());

    /* The effects also run on the PC speaker, which is the only output on
     * a machine without a sound card.  The M key switches between them. */
    {
        int start_backend = snd_test_fx_backend();
        int spk_ok, switch_ok;

        if (start_backend == FXB_OPL) snd_fx_backend_toggle();
        switch_ok = snd_test_fx_backend() == FXB_SPK;
        snd_fx(SFX_FIRE);
        spk_ok = snd_test_spk_active() && snd_test_spk_freq() > 0 &&
                 (snd_test_spk_port() & 0x03) == 0x03;
        for (i = 0; i < 30; ++i) snd_isr_tick();
        spk_ok = spk_ok && !snd_test_spk_active() &&
                 (snd_test_spk_port() & 0x03) == 0;
        if (start_backend == FXB_OPL) snd_fx_backend_toggle();
        switch_ok = switch_ok && snd_test_fx_backend() == start_backend;
        snd_test_opl_flush();
        fprintf(log, "fx output spk=%d backend=%d switch=%d ok=%d\n",
                spk_ok, snd_test_fx_backend(), switch_ok,
                spk_ok && switch_ok);
    }

    /* The M key must switch the output through the real input path, and the
     * label in the side panel must follow it. */
    {
        int start_backend = snd_test_fx_backend();
        int key_ok, label_ok, pixels;

        kb_test_key(SC_M, 1);
        kb_update();
        sound_handle_key();
        kb_test_key(SC_M, 0);
        kb_update();
        key_ok = (snd_test_fx_backend() != start_backend) ||
                 (start_backend == FXB_SPK);
        fx_label_draw();
        pixels = 0;
        for (i = 0; i < 16; ++i) {
            int j;
            for (j = 0; j < 20; ++j)
                if (fb[(unsigned long)(FX_LABEL_Y + i) * SCR_W +
                       (FX_LABEL_X + j)] == FX_LABEL_COLOR) ++pixels;
        }
        label_ok = pixels > 20;
        if (snd_test_fx_backend() != start_backend) snd_fx_backend_toggle();
        fprintf(log, "fx key switch=%d label px=%d ok=%d\n",
                key_ok, pixels, key_ok && label_ok);
    }

    /* The brick-sweep countdown sits below the output label during play (the
     * demo included): 30 seconds normally and 15 in a hell round. */
    {
        int play_px, zero_px, hell_px, hidden_px;
        state = ST_PLAY; demo_mode = 1; hell_mode = 0;
        stage_ticks = 0;
        fx_label_draw();
        play_px = count_label_pixels(FX_LABEL_Y + 18);
        stage_ticks = BRICK_WIPE_TICKS;
        fx_label_draw();
        zero_px = count_label_pixels(FX_LABEL_Y + 18);
        hell_mode = 1;
        stage_ticks = 0;
        fx_label_draw();
        hell_px = count_label_pixels(FX_LABEL_Y + 18);
        hell_mode = 0;
        state = ST_TITLE; demo_mode = 0;
        stage_ticks = 0;
        fx_label_draw();
        hidden_px = count_label_pixels(FX_LABEL_Y + 18);
        fprintf(log, "countdown play=%d zero=%d hell=%d hidden=%d ok=%d\n",
                play_px, zero_px, hell_px, hidden_px,
                play_px > 0 && zero_px > 0 && hell_px > 0 &&
                hell_px != play_px && hidden_px == 0);
    }

    /* The NES noise channel is played on OPL channel 0, the same channel
     * the effects use.  The drums therefore only sound while the effects
     * are on the PC speaker. */
    {
        int drum_ok, d0, p0;

        if (snd_test_fx_backend() == FXB_SPK) snd_fx_backend_toggle();
        snd_music_play(3);
        d0 = snd_test_music_drums_dropped();
        p0 = snd_test_music_drums();
        for (i = 0; i < 600; ++i) snd_isr_tick();
        drum_ok = (snd_test_music_drums_dropped() - d0) > 0 &&
                  (snd_test_music_drums() - p0) == 0;
        snd_fx_backend_toggle();          /* effects move to the PC speaker */
        d0 = snd_test_music_drums_dropped();
        p0 = snd_test_music_drums();
        for (i = 0; i < 600; ++i) snd_isr_tick();
        drum_ok = drum_ok && (snd_test_music_drums() - p0) > 0 &&
                  (snd_test_music_drums_dropped() - d0) == 0;
        snd_music_stop();
        if (snd_test_fx_backend() == FXB_SPK) snd_fx_backend_toggle();
        fprintf(log, "drums card=%d speaker=%d ok=%d\n",
                snd_test_music_drums_dropped() > 0 ? 1 : 0,
                snd_test_music_drums() > 0 ? 1 : 0, drum_ok);
    }

    /* Force overflow with harmless writes and verify the queue recovers. */
    for (i = 0; i < 300; ++i) opl_music_write(0x08, 0x00);
    queue_ok = snd_test_opl_pending() > 0 && snd_test_opl_dropped() > 0;
    snd_test_opl_flush();
    queue_ok = queue_ok && snd_test_opl_pending() == 0;
    fprintf(log, "opl queue overflow ok=%d dropped=%lu pending=%u\n",
            queue_ok, snd_test_opl_dropped(), snd_test_opl_pending());

    /* Exercise the real ISR decoder, including E0-prefixed break codes. */
    kb_test_extended(SC_UP);
    kb_update();
    input_ok = key_pressed(SC_UP) && key_held(SC_W) && !key_held(SC_DOWN) &&
               raw_key_pressed(SC_UP) && raw_key_held(SC_UP) &&
               !raw_key_held(SC_W);
    kb_test_extended(SC_UP | 0x80);
    kb_update();
    input_ok = input_ok && !key_held(SC_UP) && !key_held(SC_W);
    kb_test_key(SC_W, 1);
    kb_test_extended(SC_UP);
    kb_test_key(SC_W, 0);
    kb_update();
    input_ok = input_ok && key_held(SC_W) && key_held(SC_UP);
    kb_test_extended(SC_UP | 0x80);
    kb_update();
    input_ok = input_ok && !key_held(SC_W) && !key_held(SC_UP);
    fprintf(log, "input raw scancodes=%d\n", input_ok);

    kb_test_extended(SC_END);
    kb_update();
    input_ok = input_ok && raw_key_pressed(SC_END) && raw_key_held(SC_END) &&
               !raw_key_pressed(SC_HOME);
    kb_test_extended(SC_END | 0x80);
    kb_update();
    kb_test_extended(SC_HOME);
    kb_update();
    input_ok = input_ok && raw_key_pressed(SC_HOME) && !raw_key_held(SC_END);
    kb_test_extended(SC_HOME | 0x80);
    kb_update();
    fprintf(log, "input End Home=%d\n", input_ok);

    /* Ten 60 Hz display ticks contain 18 gameplay updates.  Calling
     * kb_update() between updates must consume a key's make edge exactly once. */
    {
        logic_steps = 0;
        edge_count = 0;
        game_speed_accum = 0;
        for (i = 0; i < 10; ++i) logic_steps += game_logic_steps();
        kb_test_key(SC_SPACE, 1);
        kb_update();
        if (key_pressed(SC_SPACE)) ++edge_count;
        kb_update();
        if (key_pressed(SC_SPACE)) ++edge_count;
        kb_test_key(SC_SPACE, 0);
        kb_update();
        logic_clock_ok = logic_steps == 18 && edge_count == 1;
    }
    fprintf(log, "logic clock steps/10=%d input edge once=%d ok=%d\n",
            logic_steps, edge_count, logic_clock_ok);

    /* Attract mode starts only after 15 full seconds without a key press. */
    demo_ok = 1;
    enter_title();
    timer_ticks = title_idle_start + (unsigned long)TITLE_IDLE_SECONDS * 60UL - 1UL;
    kb_update(); update();
    demo_ok = state == ST_TITLE && !demo_mode;
    ++timer_ticks;
    kb_update(); update();
    demo_ok = demo_ok && state == ST_INTRO && demo_mode && stage == 1 &&
             two_player && lives == PLAYER_LIVES;
    fprintf(log, "demo idle 15s=%d\n", demo_ok);

    /* The attract stage must really create and draw the green second tank. */
    {
        int p2_used, p2_oam = 0, green_ink = 0, px, py;
        load_stage(stage);
        state = ST_PLAY;
        players[0].star = players[1].star = 0;
        players[0].respawn = players[1].respawn = 0;
        vid_copy_bg();
        build_oam();
        spr_render(oam, oam_n);
        p2_used = players[1].used;
        for (i = 0; i < oam_n; ++i)
            if (oam[i].attr == PLAYER_ATTR_P2) p2_oam = 1;
        for (py = 208; py < 220; ++py)
            for (px = 144; px < 160; ++px) {
                int dx, dy;
                test_phys_xy(px, py, &dx, &dy);
                if (dy < 0 || dy >= 200) continue;
                {
                    unsigned char c = fb[(unsigned long)dy * SCR_W + dx];
                    if (c == 0x29 || c == 0x09 || c == 0x1B) green_ink = 1;
                }
            }
        demo_ok = demo_ok && p2_used && p2_oam && green_ink;
        fprintf(log, "demo two tanks used=%d oam=%d green=%d\n",
                p2_used, p2_oam, green_ink);
    }

    /* Even an unmapped key resets the menu's idle clock. */
    enter_title();
    timer_ticks = title_idle_start + (unsigned long)TITLE_IDLE_SECONDS * 60UL - 1UL;
    kb_test_key(0x3B, 1);       /* F1 */
    kb_update(); update();
    kb_test_key(0x3B, 0); kb_update();
    timer_ticks = title_idle_start + (unsigned long)TITLE_IDLE_SECONDS * 60UL - 1UL;
    kb_update(); update();
    demo_ok = demo_ok && state == ST_TITLE && !demo_mode;
    fprintf(log, "demo idle key reset=%d\n", state == ST_TITLE && !demo_mode);

    /* Random walking must move and turn in an open field. */
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
    players[0].x = 112 << 2; players[0].y = 112 << 2;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    {
        int frames = 0, turns = 0, old_dir = players[0].dir;
        for (i = 0; i < 600; ++i) {
            kb_update();
            player_update(0);
            if (players[0].moving) ++frames;
            if (players[0].dir != old_dir) {
                ++turns;
                old_dir = players[0].dir;
            }
        }
        demo_ok = demo_ok && frames > 300 && turns > 0;
        fprintf(log, "demo random walk=%d frames=%d turns=%d\n",
                frames > 300 && turns > 0, frames, turns);
    }

    /* Random headings are selected with a full-cell commitment and cannot
     * turn again until 32 qpx have actually been travelled (or blocked). */
    {
        int commit_ok = 1;
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        item.used = 0;
        for (i = 0; i < 4; ++i) {
            int j, start_x, start_y, frames = 0;
            demo_mode = 1; two_player = 0; p2_active = 0;
            players[0].star = 0; players[0].respawn = 0;
            players[0].x = 112 << 2; players[0].y = 112 << 2;
            players[0].dir = (unsigned char)i; players[0].ai_hold = 0;
            players[0].ai_stuck = 0; players[0].ai_run = 0;
            start_x = players[0].x; start_y = players[0].y;
            /* Seed 2 makes the first random-turn roll exactly zero. */
            rng_state = 2;
            demo_choose_direction(0, &j);
            commit_ok = commit_ok && players[0].ai_run == 32;
            while (players[0].ai_run && frames++ < 12) {
                int old_dir = players[0].dir;
                player_update(0);
                commit_ok = commit_ok && players[0].dir == old_dir;
            }
            commit_ok = commit_ok && players[0].ai_run == 0 &&
                        abs(players[0].x - start_x) +
                        abs(players[0].y - start_y) == 32;
        }
        demo_ok = demo_ok && commit_ok;
        fprintf(log, "AI random one-cell commitment=%d\n", commit_ok);
    }

    /* Both attract-mode tanks move under AI and never overlap. */
    demo_mode = 1; two_player = 1; p2_active = 1; state = ST_PLAY; paused = 0;
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    item.used = 0;
    players[0].x = 80 << 2; players[0].y = 112 << 2; players[0].dir = 0;
    players[1].x = 144 << 2; players[1].y = 112 << 2; players[1].dir = 0;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
    players[1].star = 0; players[1].respawn = 0; players[1].shield = 0;
    {
        int moved[2] = {0, 0}, overlap = 0;
        for (i = 0; i < 180; ++i) {
            player_update(0);
            player_update(1);
            if (players[0].moving) moved[0] = 1;
            if (players[1].moving) moved[1] = 1;
            if (tanks_overlap(players[0].x, players[0].y,
                              players[1].x, players[1].y)) overlap = 1;
        }
        demo_ok = demo_ok && moved[0] && moved[1] && !overlap;
        fprintf(log, "demo two ai=%d/%d overlap=%d\n", moved[0], moved[1], overlap);
    }

    /* Touching the teammate triggers an immediate random escape.  A visible
     * enemy sits beyond the ally, so the normal AI would keep that heading and
     * fire; the escape must win, turn away and move during the same update. */
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    demo_mode = 1; two_player = 1; p2_active = 1; state = ST_PLAY; paused = 0;
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    item.used = 0;
    en[0].used = 1; en[0].star = 0; en[0].hp = 1;
    en[0].x = 200 << 2; en[0].y = 112 << 2;
    players[0].used = 1; players[0].star = 0; players[0].respawn = 0;
    players[0].shield = 0;
    players[0].x = 80 << 2; players[0].y = 112 << 2;
    players[0].dir = 3;
    players[0].ai_hold = 0; players[0].ai_stuck = 0;
    players[0].ai_run = 0; players[0].ai_detour = 0;
    players[0].ai_idle = 0; players[0].ai_random = 0;
    demo_path_clear(&players[0]);
    players[1].used = 1; players[1].star = 0; players[1].respawn = 0;
    players[1].shield = 0;
    players[1].x = players[0].x + 64; players[1].y = players[0].y;
    players[1].dir = 1;
    players[1].ai_hold = 0; players[1].ai_stuck = 0;
    players[1].ai_run = 0; players[1].ai_detour = 0;
    players[1].ai_idle = 0; players[1].ai_random = 0;
    demo_path_clear(&players[1]);
    {
        int x0 = players[0].x, y0 = players[0].y;
        int touch = demo_friendly_dir(0, 3);
        int friendly_ok;
        player_update(0);
        friendly_ok = touch && players[0].dir != 3 &&
                      (players[0].x != x0 || players[0].y != y0) &&
                      !tanks_overlap(players[0].x, players[0].y,
                                     players[1].x, players[1].y) &&
                      players[0].ai_detour == 24 &&
                      players[0].path_len == 0 &&
                      pbullets_used(0) == 0;
        demo_ok = demo_ok && friendly_ok;
        fprintf(log, "demo friendly contact touch=%d dir=%d moved=%d detour=%d path=%u fire=%d ok=%d\n",
                touch, players[0].dir,
                players[0].x != x0 || players[0].y != y0,
                players[0].ai_detour, players[0].path_len,
                pbullets_used(0), friendly_ok);
    }

    /* Frame statistics: 60 frames in 60 PIT ticks is healthy; nine frames
     * spread over 63 ticks is below ten and must drop A*, while a recovered
     * window puts the full planner back in charge. */
    {
        int healthy_ok, low_ok, roam_ok, restore_ok, resume_ok;
        int healthy_value, low_value;
        int fire = 0, dir;

        fps_reset();
        for (i = 0; i < 60; ++i) { ++timer_ticks; fps_note_frame(); }
        healthy_value = (int)fps_value;
        healthy_ok = fps_value == 60 && !fps_low;

        fps_reset();
        for (i = 0; i < 9; ++i) { timer_ticks += 7; fps_note_frame(); }
        low_value = (int)fps_value;
        low_ok = fps_value < 10 && fps_low;

        /* With the low flag set, a reachable but hidden enemy must not create
         * an A* route or reservation. */
        load_stage(1);
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        demo_mode = 1; two_player = 0; p2_active = 0;
        state = ST_PLAY; paused = 0; base_alive = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        item.used = 0;
        en[0].used = 1; en[0].star = 0; en[0].hp = 1;
        en[0].x = 160 << 2; en[0].y = 176 << 2;
        players[0].used = 1; players[0].star = 0; players[0].respawn = 0;
        players[0].shield = 0;
        players[0].x = 80 << 2; players[0].y = 112 << 2;
        players[0].dir = 3;
        players[0].ai_hold = 0; players[0].ai_stuck = 0;
        players[0].ai_run = 0; players[0].ai_detour = 0;
        players[0].ai_idle = 0; players[0].ai_random = 0;
        demo_path_clear(&players[0]);
        dir = demo_choose_direction(0, &fire);
        roam_ok = fps_low && dir >= 0 &&
                  players[0].path_len == 0 &&
                  players[0].path_target == PATH_TARGET_NONE;

        /* A healthy window clears the flag and A* plans that same enemy. */
        for (i = 0; i < 60; ++i) { ++timer_ticks; fps_note_frame(); }
        resume_ok = !fps_low && fps_value == 60;
        dir = demo_choose_direction(0, &fire);
        restore_ok = resume_ok && dir >= 0 && players[0].path_len > 0;

        demo_ok = demo_ok && healthy_ok && low_ok && roam_ok && restore_ok;
        fprintf(log, "fps stats healthy=%d(%d) low=%d(%d) roam_no_astar=%d resume=%d(%u) restore=%d ok=%d\n",
                healthy_ok, healthy_value, low_ok, low_value, roam_ok,
                resume_ok, fps_value, restore_ok,
                healthy_ok && low_ok && roam_ok && restore_ok);
    }

    /* F1 shows the rate in the left margin; below ten frames per second
     * alternate frames are skipped, but never while an effect is alive. */
    {
        int lit = 0, cleared = 1, skip_ok, f1_ok, side_ok = 1, icon_px = 0;
        int dos_px = 0;
        int low1, low2, ev1, ev2, row, col;

        vid_clear(NC_BLACK);
        for (row = 0; row < 200; row += 31) {
            if ((row >= SIDE_ICON_Y && row < SIDE_ICON_Y + SIDE_ICON_H) ||
                (row >= SIDE_DOS_Y && row < SIDE_DOS_Y + SIDE_DOS_H))
                continue;
            for (col = 0; col < vid_nes_x; ++col)
                if (fb[(unsigned long)row * SCR_W + col] != NC_SIDE)
                    side_ok = 0;
            for (col = vid_nes_x + 256; col < SCR_W; ++col)
                if (fb[(unsigned long)row * SCR_W + col] != NC_SIDE)
                    side_ok = 0;
        }
        for (row = SIDE_ICON_Y; row < SIDE_ICON_Y + SIDE_ICON_H; ++row)
            for (col = SIDE_ICON_X; col < SIDE_ICON_X + SIDE_ICON_W; ++col) {
                unsigned char c = fb[(unsigned long)row * SCR_W + col];
                if (c >= SIDE_ICON_CODE &&
                    c < SIDE_ICON_CODE + SIDE_ICON_COLORS)
                    ++icon_px;
            }
        for (row = SIDE_DOS_Y; row < SIDE_DOS_Y + SIDE_DOS_H; ++row)
            for (col = SIDE_DOS_X; col < SIDE_DOS_X + SIDE_DOS_W; ++col) {
                unsigned char c = fb[(unsigned long)row * SCR_W + col];
                if (c >= SIDE_DOS_CODE &&
                    c < SIDE_DOS_CODE + SIDE_ICON_COLORS)
                    ++dos_px;
            }
        side_ok = side_ok && icon_px == SIDE_ICON_W * SIDE_ICON_H &&
                  dos_px == SIDE_DOS_W * SIDE_DOS_H;
        fps_show = 0; fps_overlay_drawn = 0; fps_value = 60;
        kb_test_key(SC_F1, 1); kb_update(); fps_handle_key();
        kb_test_key(SC_F1, 0); kb_update();
        f1_ok = fps_show == 1 && side_ok;
        fps_overlay();
        for (row = 0; row < FPS_H; ++row)
            for (col = 0; col < FPS_W; ++col)
                if (fb[(unsigned long)(FPS_Y + row) * SCR_W + FPS_X + col] == 0x30)
                    ++lit;
        f1_ok = f1_ok && lit > 10;

        kb_test_key(SC_F1, 1); kb_update(); fps_handle_key();
        kb_test_key(SC_F1, 0); kb_update();
        fps_overlay();
        for (row = 0; row < FPS_H; ++row)
            for (col = 0; col < FPS_W; ++col)
                if (fb[(unsigned long)(FPS_Y + row) * SCR_W + FPS_X + col] != NC_SIDE)
                    cleared = 0;
        f1_ok = f1_ok && fps_show == 0 && cleared;
        fprintf(log, "F1 overlay on=%d lit=%d w=%d side=%d icon=%d dos=%d off=%d clear=%d ok=%d\n",
                f1_ok && lit > 10, lit, FPS_W, side_ok, icon_px, dos_px,
                fps_show, cleared, f1_ok);
        memset(booms, 0, sizeof(booms));
        memset(pops, 0, sizeof(pops));
        fps_low = 1; fps_skip_phase = 0;
        low1 = frame_should_skip();
        low2 = frame_should_skip();
        skip_ok = low1 == 1 && low2 == 0;
        boom_spawn(112, 208, 1);
        ev1 = frame_should_skip();
        ev2 = frame_should_skip();
        skip_ok = skip_ok && ev1 == 0 && ev2 == 0 && fx_busy();
        fps_low = 0; fps_skip_phase = 0;
        skip_ok = skip_ok && frame_should_skip() == 0;
        memset(booms, 0, sizeof(booms));
        fprintf(log, "fps skip low=%d/%d event=%d/%d ok=%d\n",
                low1, low2, ev1, ev2, skip_ok);
        demo_ok = demo_ok && f1_ok && skip_ok;
    }

    /* Below ten frames per second the spawner keeps only one enemy on the
     * field (never zero); with a healthy rate the normal four-enemy rule
     * returns. */
    {
        int low_cap, high_cap, left0, alive0;

        load_stage(1);
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 3; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        demo_mode = 1; two_player = 0; p2_active = 0;
        state = ST_PLAY; paused = 0;
        memset(en, 0, sizeof(en));
        memset(ebul, 0, sizeof(ebul));
        memset(booms, 0, sizeof(booms));
        memset(pops, 0, sizeof(pops));
        en[0].used = 1; en[0].star = 0; en[0].hp = 1;
        en[0].x = 160 << 2; en[0].y = 176 << 2;
        spawn_timer = 0;
        alive0 = alive_enemies();
        left0 = spawn_left;
        fps_low = 1;
        try_spawn();
        low_cap = alive0 == 1 && alive_enemies() == 1 && spawn_left == left0;
        fps_low = 0;
        try_spawn();
        high_cap = alive_enemies() == 2 && spawn_left == left0 - 1;
        fprintf(log, "fps enemy cap low=%d high=%d ok=%d\n",
                low_cap, high_cap, low_cap && high_cap);
        demo_ok = demo_ok && low_cap && high_cap;
    }

    /* A blocked brick lane is shot, held, then traversed after it opens. */
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    item.used = 0;
    players[0].x = 80 << 2; players[0].y = 80 << 2; players[0].dir = 0;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
    players[0].ai_hold = 0;
    set_tile(8, 7, 0x0F); set_tile(9, 7, 0x0F);
    {
        int fire = 0, dir, kind, wall, free_dir, held, y0, cleared = 0, passed = 0;
        int x0 = players[0].x >> 2, py0 = players[0].y >> 2;
        int t0 = tile_at(8, 7), t1 = tile_at(9, 7);
        dir = demo_choose_direction(0, &fire);
        wall = demo_wall_ahead(&players[0], 0, 16, &kind);
        free_dir = demo_dir_free_idx(0, 0, 5);
        held = dir == 0 && fire && players[0].ai_hold > 0;
        y0 = players[0].y;
        for (i = 0; i < 40; ++i) {
            player_update(0);
            bullets_update();
            if (!brick_mask(tile_at(8, 7)) && !brick_mask(tile_at(9, 7)))
                cleared = 1;
            if (cleared && players[0].y < y0) passed = 1;
        }
        demo_ok = demo_ok && held && cleared && passed;
        fprintf(log, "demo wall lane held=%d cleared=%d passed=%d dir=%d fire=%d hold=%d free=%d wall=%d kind=%d xy=%d,%d tiles=%02x,%02x\n",
                held, cleared, passed, dir, fire, players[0].ai_hold,
                free_dir, wall, kind, x0, py0, t0, t1);
    }

    /* A held heading cannot pin the tank in place: after 18 blocked frames it
     * turns randomly and resumes moving, even if the wall is indestructible. */
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0; level = 0;
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    item.used = 0;
    players[0].x = 80 << 2; players[0].y = 80 << 2; players[0].dir = 0;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
    players[0].ai_hold = 45; players[0].ai_stuck = 0; players[0].moving = 0;
    set_tile(8, 7, 0x10); set_tile(9, 7, 0x10);
    {
        int x0 = players[0].x, y0 = players[0].y;
        for (i = 0; i < 24; ++i) player_update(0);
        demo_ok = demo_ok && players[0].dir != 0 &&
                 (players[0].x != x0 || players[0].y != y0);
        fprintf(log, "demo anti stuck=%d dir=%d\n",
                players[0].dir != 0 &&
                (players[0].x != x0 || players[0].y != y0), players[0].dir);
    }

    /* Bricks less than two cells from the base are protected, even though a
     * wall sits directly between the tank and the base. */
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    item.used = 0;
    players[0].x = 112 << 2; players[0].y = 176 << 2; players[0].dir = 2;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
    players[0].ai_hold = 0;
    set_tile(12, 23, 0x0F); set_tile(13, 23, 0x0F);
    {
        int fire = 0, kind = 0, dir = demo_choose_direction(0, &fire);
        int wall = demo_wall_ahead(&players[0], 2, 16, &kind);
        int protected = wall >= 0 &&
                        demo_brick_near_base(&players[0], 2, wall);
        int safe = !fire && protected;
        demo_ok = demo_ok && safe;
        fprintf(log, "demo base adjacent safe=%d dir=%d fire=%d wall=%d protected=%d\n",
                safe, dir, fire, wall, protected);
    }

    /* The same lane far from the base is not protected: shoot that brick. */
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    item.used = 0;
    players[0].x = 112 << 2; players[0].y = 80 << 2; players[0].dir = 2;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
    players[0].ai_hold = 0; players[0].ai_stuck = 0; players[0].moving = 0;
    set_tile(12, 10, 0x0F); set_tile(13, 10, 0x0F);
    {
        int fire = 0, dir = demo_choose_direction(0, &fire);
        int shoot = fire && dir == 2 && players[0].ai_hold > 0;
        demo_ok = demo_ok && shoot;
        fprintf(log, "demo base far lane shoot=%d dir=%d\n", shoot, dir);
    }

    /* A live item takes priority and the AI walks into its pickup box. */
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    players[0].x = 80 << 2; players[0].y = 80 << 2; players[0].dir = 0;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
    players[0].ai_hold = 0;
    item.used = 1; item.type = 0; item.x = 144; item.y = 80;
    {
        int x0 = players[0].x;
        for (i = 0; i < 90 && item.used; ++i) {
            player_update(0);
            item_update();
        }
        demo_ok = demo_ok && !item.used && players[0].x > x0 &&
                 players[0].shield > 0;
        fprintf(log, "demo item seek=%d shield=%d\n",
                !item.used && players[0].x > x0, players[0].shield);
    }
    item.used = 0;

    /* A* must route around a long steel wall instead of pinning the tank in
     * the dead-end mouth, then follow that route far enough to pick up. */
    {
        int astar_ok = 1, detour = 0, frames = 0;
        unsigned int len = 0, cost = 0;
        p2_active = 0;
        load_stage(1);
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        for (i = 4; i <= 20; ++i) set_tile(10, i, 0x10);
        demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        players[0].x = 80 << 2; players[0].y = 80 << 2; players[0].dir = 0;
        players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
        astar_ok = astar_ok && demo_pathfind(0, 16, 8, astar_path, &len, &cost);
        for (i = 0; i < (int)len; ++i) {
            int y = (int)(astar_path[i] / ASTAR_GRID) * 2;
            if (y < 4 || y > 20) detour = 1;
        }
        /* The route runs in two-cell steps, so its length is counted in the
         * same eight pixel cells as before. */
        astar_ok = astar_ok && (len - 1) * 2 > 9 && detour;
        item.used = 1; item.type = 0; item.x = 144; item.y = 80;
        while (item.used && frames++ < 800) {
            player_update(0);
            item_update();
        }
        astar_ok = astar_ok && !item.used && players[0].shield > 0;
        fprintf(log, "A* wall detour=%d len=%lu pickup=%d frames=%d ok=%d\n",
                detour, (unsigned long)len, !item.used, frames, astar_ok);
        demo_ok = demo_ok && astar_ok;
    }

    /* Nearest means shortest A* route, not merely straight-line distance. */
    {
        int nearest_ok;
        p2_active = 0;
        load_stage(1);
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        for (i = 0; i <= 10; ++i) set_tile(i, 16, 0x10);
        demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
        base_alive = 0; item.used = 0;
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        memset(en, 0, sizeof(en));
        en[0].used = 1; en[0].star = 0; en[0].hp = 1;
        en[0].x = 80 << 2; en[0].y = 80 << 2;
        en[1].used = 1; en[1].star = 0; en[1].hp = 1;
        en[1].x = 144 << 2; en[1].y = 144 << 2;
        players[0].x = 80 << 2; players[0].y = 208 << 2; players[0].dir = 0;
        players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
        {
            int fire = 0;
            unsigned int len0 = 0, len1 = 0, cost0 = 0, cost1 = 0;
            int found0 = demo_pathfind(0, 8, 8, astar_path, &len0, &cost0);
            int found1 = demo_pathfind(0, 16, 16, astar_path, &len1, &cost1);
            fprintf(log, "A* routes enemy0=%d/%lu/%lu enemy1=%d/%lu/%lu\n",
                    found0, (unsigned long)len0, (unsigned long)cost0,
                    found1, (unsigned long)len1, (unsigned long)cost1);
            (void)demo_choose_direction(0, &fire);
        }
        nearest_ok = players[0].path_target == PATH_TARGET_ENEMY &&
                     players[0].path_enemy == 1;
        demo_ok = demo_ok && nearest_ok;
        fprintf(log, "A* nearest enemy=%d target=%d len=%lu ok=%d\n",
                nearest_ok, players[0].path_enemy,
                (unsigned long)players[0].path_len, nearest_ok);
    }

    /* A base threat overrides item seeking and selects the enemy closest to
     * the base, even when another enemy is closer to the player. */
    {
        int defense_ok, fire = 0, dir;
        p2_active = 0;
        load_stage(1);
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        set_tile(12, 24, 0xC8); set_tile(13, 24, 0xC9);
        set_tile(12, 25, 0xCA); set_tile(13, 25, 0xCB);
        demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
        base_alive = 1;
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        memset(en, 0, sizeof(en));
        en[0].used = 1; en[0].star = 0; en[0].hp = 1;
        en[0].x = 80 << 2; en[0].y = 120 << 2;
        en[1].used = 1; en[1].star = 0; en[1].hp = 1;
        en[1].x = 144 << 2; en[1].y = 176 << 2;
        players[0].x = 80 << 2; players[0].y = 208 << 2; players[0].dir = 0;
        players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
        item.used = 1; item.type = 0; item.x = 200; item.y = 80;
        dir = demo_choose_direction(0, &fire);
        defense_ok = demo_base_threat(0) == 1 && dir >= 0 &&
                     players[0].path_target == PATH_TARGET_ENEMY &&
                     players[0].path_enemy == 1 && item.used;
        demo_ok = demo_ok && defense_ok;
        fprintf(log, "A* base defense=%d threat=%d target=%d dir=%d ok=%d\n",
                defense_ok, demo_base_threat(0), players[0].path_enemy,
                dir, defense_ok);
    }
    item.used = 0;

    /* Firing at a brick must not pin A* forever when bullets are not updated.
     * After a short failed lane, the tank commits to a different heading. */
    {
        int escape_ok, turned = 0, visible_turned = 0, escape_dir = -1;
        p2_active = 0;
        load_stage(1);
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0x10;
        }
        for (i = 8; i <= 20; ++i) {
            set_tile(8, i, 0); set_tile(9, i, 0);
        }
        set_tile(8, 11, 0x0F); set_tile(9, 11, 0x0F);
        demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
        base_alive = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        players[0].used = 1; players[0].x = 80 << 2; players[0].y = 112 << 2;
        players[1].used = 0;
        players[0].dir = 0; players[0].star = 0; players[0].respawn = 0;
        players[0].shield = 0; players[0].ai_hold = 0;
        players[0].ai_stuck = 0; players[0].ai_run = 0;
        players[0].ai_detour = 0; demo_path_clear(&players[0]);
        item.used = 1; item.type = 0; item.x = 80; item.y = 80;
        for (i = 0; i < 32; ++i) {
            player_update(0);
            if (escape_dir < 0 && players[0].ai_detour)
                escape_dir = players[0].dir;
            if (players[0].dir != 0) turned = 1;
        }

        /* The same escape applies to a visible enemy across water: the shot
         * is valid, but the tank cannot advance through the water. */
        set_tile(8, 11, 0x12); set_tile(9, 11, 0x12);
        item.used = 0;
        en[0].used = 1; en[0].star = 0; en[0].hp = 1;
        en[0].x = 80 << 2; en[0].y = 32 << 2;
        memset(pbul, 0, sizeof(pbul));
        players[0].x = 80 << 2; players[0].y = 112 << 2;
        players[0].dir = 0; players[0].moving = 0;
        players[0].ai_hold = 0; players[0].ai_stuck = 0;
        players[0].ai_run = 0; players[0].ai_detour = 0;
        demo_path_clear(&players[0]);
        for (i = 0; i < 32; ++i) {
            player_update(0);
            if (players[0].dir != 0) visible_turned = 1;
        }
        escape_ok = turned && escape_dir > 0 && visible_turned;
        demo_ok = demo_ok && escape_ok;
        fprintf(log, "AI futile fire escape=%d astar=%d visible=%d dir=%d detour=%d first=%d\n",
                escape_ok, turned, visible_turned, players[0].dir,
                players[0].ai_detour, escape_dir);
    }
    item.used = 0;

    /* Two AI tanks reserve distinct A* targets; a claimed item/enemy is skipped. */
    {
        int distinct_ok, item_skip_ok, no_alt_ok, cool_ok;
        p2_active = 1;
        load_stage(1);
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
        base_alive = 0; item.used = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        players[0].used = players[1].used = 1;
        players[0].x = 80 << 2; players[0].y = 208 << 2;
        players[1].x = 144 << 2; players[1].y = 208 << 2;
        players[0].star = players[1].star = 0;
        players[0].respawn = players[1].respawn = 0;
        demo_path_clear(&players[0]); demo_path_clear(&players[1]);
        en[0].used = en[1].used = 1; en[0].star = en[1].star = 0;
        en[0].hp = en[1].hp = 1;
        en[0].x = 112 << 2; en[0].y = 112 << 2;
        en[1].x = 112 << 2; en[1].y = 32 << 2;
        (void)demo_plan_nearest_enemy(0);
        (void)demo_plan_nearest_enemy(1);
        distinct_ok = players[0].path_target == PATH_TARGET_ENEMY &&
                      players[1].path_target == PATH_TARGET_ENEMY &&
                      players[0].path_enemy != players[1].path_enemy;
        item.used = 1; item.type = 0; item.x = 112; item.y = 176;
        item_skip_ok = demo_plan_target(0, PATH_TARGET_ITEM, 0, 12, 20) &&
                       !demo_plan_target(1, PATH_TARGET_ITEM, 0, 12, 20);
        en[1].used = 0;
        demo_path_clear(&players[0]); demo_path_clear(&players[1]);
        /* The scan cooldown still refuses a new scan. */
        cool_ok = !demo_plan_nearest_enemy(0);
        players[0].scan_cool = 0; players[1].scan_cool = 0;
        no_alt_ok = demo_plan_nearest_enemy(0) && !demo_plan_nearest_enemy(1);
        item.used = 0;
        p2_active = 0;
        demo_ok = demo_ok && distinct_ok && item_skip_ok && cool_ok &&
                  no_alt_ok;
        fprintf(log, "A* target reservation distinct=%d item_skip=%d cool=%d no_alt=%d\n",
                distinct_ok, item_skip_ok, cool_ok, no_alt_ok);
    }

    /* Objective commitment: the tank keeps one objective for 50 frames and a
     * new objective scan runs at most every 50 frames. */
    {
        int lock_ok = 1, scan_ok = 1, kind_ok = 1, switch_ok = 1;
        int fire = 0, f;
        p2_active = 0;
        load_stage(1);
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        /* A brick wall hides the enemy from the player. */
        for (i = 0; i < 26; ++i) set_tile(i, 12, 0x0F);
        demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
        fps_low = 0; base_alive = 0; item.used = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        en[0].used = 1; en[0].star = 0; en[0].hp = 1;
        en[0].x = 112 << 2; en[0].y = 32 << 2;
        players[0].used = 1; players[0].star = 0; players[0].respawn = 0;
        players[0].shield = 0;
        players[0].x = 80 << 2; players[0].y = 208 << 2; players[0].dir = 0;
        /* The first scan locks the enemy as the objective. */
        (void)demo_plan_nearest_enemy(0);
        kind_ok = players[0].lock_kind == PATH_TARGET_ENEMY &&
                  players[0].lock_enemy == 0 &&
                  players[0].target_lock == AI_TARGET_LOCK_FRAMES &&
                  players[0].scan_cool == AI_SCAN_FRAMES;
        /* A second scan is refused while the cooldown lasts. */
        scan_ok = !demo_plan_nearest_enemy(0);
        /* An item that appears now must not steal the objective. */
        item.used = 1; item.type = 0; item.x = 100; item.y = 100;
        for (f = 0; f < 10; ++f) {
            (void)demo_choose_direction(0, &fire);
            if (players[0].lock_kind != PATH_TARGET_ENEMY) lock_ok = 0;
        }
        /* Once the commitment expires the tank may pick a new objective. */
        players[0].target_lock = 1;
        (void)demo_choose_direction(0, &fire);
        switch_ok = players[0].lock_kind == PATH_TARGET_ITEM;
        item.used = 0;
        demo_ok = demo_ok && kind_ok && scan_ok && lock_ok && switch_ok;
        fprintf(log, "AI commitment kind=%d scan=%d lock=%d switch=%d ok=%d\n",
                kind_ok, scan_ok, lock_ok, switch_ok,
                kind_ok && scan_ok && lock_ok && switch_ok);
    }

    /* A tank that has not moved for ten real seconds abandons A*, walks
     * randomly for ten seconds, then gets a fresh A* trial. */
    {
        int trigger_ok, no_astar_ok, duration_ok, resume_ok, move_reset_ok;
        int accumulate_ok;
        int fire = 0;
        unsigned int idle_before, random_after;
        p2_active = 0;
        demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
        load_stage(1);
        base_alive = 0; item.used = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0x10;
        }
        players[0].used = 1; players[0].star = 0; players[0].respawn = 0;
        players[0].x = 80 << 2; players[0].y = 208 << 2; players[0].dir = 0;
        players[0].ai_idle = AI_STALL_TICKS;
        players[0].ai_random = 0;
        demo_path_clear(&players[0]);
        idle_before = players[0].ai_idle;
        (void)demo_choose_direction(0, &fire);
        random_after = players[0].ai_random;
        trigger_ok = players[0].ai_random == AI_WANDER_TICKS &&
                     players[0].path_len == 0;

        /* Recovery mode must not run A* even when a target is available. */
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        en[0].used = 1; en[0].star = 0; en[0].hp = 1;
        en[0].x = 200 << 2; en[0].y = 32 << 2;
        (void)demo_choose_direction(0, &fire);
        no_astar_ok = players[0].ai_random == AI_WANDER_TICKS - 1U &&
                      players[0].path_len == 0;
        for (i = 0; i < AI_WANDER_TICKS - 2; ++i)
            (void)demo_choose_direction(0, &fire);
        duration_ok = players[0].ai_random == 1U;
        (void)demo_choose_direction(0, &fire);
        resume_ok = players[0].ai_random == 0 &&
                    players[0].path_target == PATH_TARGET_ENEMY;

        /* Any real displacement, including lane alignment or snow drift,
         * cancels the idle count. */
        players[0].ai_idle = AI_STALL_TICKS - 1U;
        players[0].ai_random = 0;
        demo_path_clear(&players[0]);
        {
            int x0 = players[0].x, y0 = players[0].y;
            player_update(0);
            move_reset_ok = (players[0].x != x0 || players[0].y != y0) &&
                            players[0].ai_idle == 0;
        }

        /* Exercise the counter through real player updates: 1080 stationary
         * logic updates are ten seconds at the 1.8x gameplay clock. */
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0x10;
        }
        en[0].used = 0;
        players[0].ai_idle = 0;
        players[0].ai_random = 0;
        players[0].ai_run = 0;
        players[0].ai_hold = 0;
        players[0].ai_detour = 0;
        demo_path_clear(&players[0]);
        for (i = 0; i < AI_STALL_TICKS; ++i) player_update(0);
        accumulate_ok = players[0].ai_idle == AI_STALL_TICKS &&
                        players[0].ai_random == 0;
        player_update(0);
        accumulate_ok = accumulate_ok && players[0].ai_random == AI_WANDER_TICKS;

        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        players[0].ai_idle = 0;
        players[0].ai_random = 0;
        players[0].ai_run = 0;
        players[0].ai_hold = 0;
        players[0].ai_detour = 0;
        players[0].moving = 0;
        demo_path_clear(&players[0]);
        memset(pbul, 0, sizeof(pbul));

        demo_ok = demo_ok && trigger_ok && no_astar_ok && duration_ok &&
                  resume_ok && move_reset_ok && accumulate_ok;
        fprintf(log, "A* stall fallback trigger=%d no_astar=%d duration=%d resume=%d move_reset=%d accumulate=%d idle=%u random=%u limit=%u wander=%u ok=%d\n",
                trigger_ok, no_astar_ok, duration_ok, resume_ok, move_reset_ok,
                accumulate_ok, idle_before, random_after, AI_STALL_TICKS,
                AI_WANDER_TICKS,
                trigger_ok && no_astar_ok && duration_ok && resume_ok &&
                move_reset_ok && accumulate_ok);
    }

    /* Only an unobstructed enemy directly ahead is a valid firing target. */
    players[0].x = 80 << 2; players[0].y = 80 << 2; players[0].dir = 0;
    en[0].used = 1; en[0].star = 0; en[0].hp = 1;
    en[0].x = 80 << 2; en[0].y = 32 << 2;
    {
        int visible = demo_visible_enemy(&players[0]);
        int blocked, side, behind, fire_ok;
        en[0].y = 16 << 2;
        set_tile(9, 4, 0x0F);
        blocked = !demo_visible_enemy(&players[0]);
        set_tile(9, 4, 0);
        en[0].x = 144 << 2; en[0].y = 80 << 2;
        side = !demo_visible_enemy(&players[0]);
        en[0].x = 80 << 2; en[0].y = 112 << 2;
        behind = !demo_visible_enemy(&players[0]);
        en[0].x = 80 << 2; en[0].y = 32 << 2;
        memset(pbul, 0, sizeof(pbul));
        rng_state = 0;            /* next random choice does not turn */
        kb_update(); player_update(0);
        fire_ok = pbullets_used(0) == 1 && pbul[0].dir == 0;
        demo_ok = demo_ok && visible && blocked && side && behind && fire_ok;
        fprintf(log, "demo target visible=%d blocked=%d side=%d behind=%d fire=%d\n",
                visible, blocked, side, behind, fire_ok);
    }

    /* All three terminal conditions advance after their effects finish,
     * including the 35-to-1 wrap.  F1 is reserved for the counter and must
     * not end the demo. */
    p2_active = 0;
    load_stage(5);
    demo_mode = 1; two_player = 0; state = ST_PLAY; paused = 0;
    base_die();
    {
        int base_hold = state == ST_PLAY && base_wait && fx_busy();
        int base_next, player_next, enemy_next, wrap_next, key_exit, f1_stays;
        for (i = 0; i < 60 && state == ST_PLAY; ++i) update_play();
        base_next = base_hold && demo_mode && state == ST_INTRO && stage == 6;
        demo_mode = 1; two_player = 0; p2_active = 0;
        load_stage(7);
        state = ST_PLAY; lives = 0;
        players[0].used = 1; players[0].respawn = 0; players[0].star = 0;
        player_die(0);
        player_next = demo_mode && state == ST_INTRO && stage == 8;
        load_stage(9);
        demo_mode = 1; state = ST_PLAY; paused = 0; spawn_left = 0;
        memset(en, 0, sizeof(en));
        update_play();
        enemy_next = demo_mode && state == ST_INTRO && stage == 10;
        load_stage(35);
        demo_mode = 1; state = ST_PLAY; paused = 0; spawn_left = 0;
        memset(en, 0, sizeof(en));
        update_play();
        wrap_next = demo_mode && state == ST_INTRO && stage == 1;
        load_stage(2);
        demo_mode = 1; state = ST_PLAY;
        kb_test_key(SC_F1, 1); kb_update(); update();
        kb_test_key(SC_F1, 0); kb_update();
        f1_stays = demo_mode && state == ST_PLAY;
        kb_test_key(SC_A, 1); kb_update(); update();
        kb_test_key(SC_A, 0); kb_update();
        key_exit = !demo_mode && state == ST_TITLE;
        demo_ok = demo_ok && base_next && player_next && enemy_next &&
                 wrap_next && key_exit && f1_stays;
        fprintf(log, "demo advance base=%d hold=%d player=%d enemies=%d wrap=%d key_exit=%d f1_stays=%d\n",
                base_next, base_hold, player_next, enemy_next, wrap_next,
                key_exit, f1_stays);
    }
    fprintf(log, "demo mode=%d\n", demo_ok);
    enter_title();

    /* In a normal game the base explosion and the last enemy's explosion are
     * allowed to finish before the game-over card or the clear screen. */
    {
        int clear_hold, clear_done, base_hold, base_done;

        p2_active = 0;
        demo_mode = 0; two_player = 0;
        load_stage(1);
        state = ST_PLAY; paused = 0;
        spawn_left = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        memset(pops, 0, sizeof(pops));
        item.used = 0;
        players[0].used = 1; players[0].star = 0;
        players[0].respawn = 0; players[0].shield = 0;
        players[0].x = 80 << 2; players[0].y = 64 << 2;
        boom_spawn(112, 208, 1);
        clear_hold = fx_busy();
        update_play();
        clear_hold = clear_hold && state == ST_PLAY && booms[0].used;
        for (i = 0; i < 60 && state == ST_PLAY; ++i) update_play();
        clear_done = state == ST_CLEAR && state_t == 120;

        load_stage(3);
        state = ST_PLAY; paused = 0;
        spawn_left = 4;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        base_alive = 1;
        base_die();
        base_hold = state == ST_PLAY && base_wait && fx_busy();
        update_play();
        base_hold = base_hold && state == ST_PLAY && booms[0].used;
        for (i = 0; i < 60 && state == ST_PLAY; ++i) update_play();
        base_done = state == ST_GAMEOVER && go_phase == 0 &&
                    state_t == 100 && !base_wait;
        demo_ok = demo_ok && clear_hold && clear_done && base_hold && base_done;
        fprintf(log, "end wait clear=%d/%d base=%d/%d ok=%d\n",
                clear_hold, clear_done, base_hold, base_done,
                clear_hold && clear_done && base_hold && base_done);
    }

    /* Every tank is 50% faster; players use 4/5 qpx on alternate frames. */
    motion_ok = 1;
    demo_mode = 0; two_player = 0; p2_active = 0;
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    players[0].used = 1; players[0].x = 112 << 2; players[0].y = 112 << 2;
    players[0].dir = 0; players[0].star = 0; players[0].respawn = 0;
    players[0].shield = 0;
    {
        int y0 = players[0].y, normal_dy, fast_dy;
        kb_test_key(SC_W, 1); kb_update();
        for (i = 0; i < 60; ++i) { ++gframe; player_update(0); }
        kb_test_key(SC_W, 0); kb_update();
        motion_ok = players[0].y - y0 == -270;
        players[0].used = 0;
        en[0].used = 1; en[0].star = 0; en[0].type = 0;
        en[0].x = 112 << 2; en[0].y = 112 << 2; en[0].dir = 2;
        en[0].ai_t = 1000; en[0].fire_cd = 1000;
        for (i = 0; i < 60; ++i) enemy_update(0);
        normal_dy = en[0].y - (112 << 2);
        en[0].type = 1; en[0].y = 112 << 2;
        for (i = 0; i < 60; ++i) enemy_update(0);
        fast_dy = en[0].y - (112 << 2);
        motion_ok = motion_ok && normal_dy == 180 && fast_dy == 360;
        fprintf(log, "tank speed player=%d normal=%d fast=%d\n",
                players[0].y - y0 == -270, normal_dy == 180, fast_dy == 360);
    }

    /* Water blocks tanks, snow is drivable, and snow carries momentum after
     * release.  A wall cancels that momentum instead of allowing penetration. */
    terrain_ok = 1;
    {
        int water_ok, stage5_water_ok, stage17_snow_ok;
        int snow_drive_ok, snow_slide_ok, enemy_slide_ok;
        int snow_friction_ok;
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0x21;
        }
        memset(en, 0, sizeof(en));
        players[0].used = 1; players[0].x = 112 << 2; players[0].y = 112 << 2;
        players[0].dir = 0; players[0].star = 0; players[0].respawn = 0;
        players[0].shield = 0; players[0].ice_dir = 0; players[0].ice_q = 0;
        kb_test_key(SC_W, 1); kb_update(); player_update(0);
        snow_drive_ok = players[0].y < (112 << 2) && players[0].ice_q > 0;
        kb_test_key(SC_W, 0); kb_update();
        {
            int slide_y = players[0].y, slide_q = players[0].ice_q;
            player_update(0);
            snow_slide_ok = players[0].y < slide_y && players[0].ice_q < slide_q;
        }
        set_tile(12, 11, 0x24);
        players[0].x = 112 << 2; players[0].y = 112 << 2;
        players[0].dir = 0; players[0].ice_dir = 0; players[0].ice_q = 0;
        kb_test_key(SC_W, 1); kb_update();
        {
            int j;
            for (j = 0; j < 20; ++j) player_update(0);
            water_ok = tank_wall(players[0].x, players[0].y - 1) &&
                       players[0].ice_q == 0;
        }
        kb_test_key(SC_W, 0); kb_update();
        set_tile(12, 11, 0x22);
        set_tile(12, 11, 0x22);
        players[0].used = 0;
        en[0].used = 1; en[0].star = 0; en[0].type = 0;
        en[0].x = 112 << 2; en[0].y = 112 << 2; en[0].dir = 2;
        en[0].ice_dir = 0; en[0].ice_q = 0;
        en[0].ai_t = 1000; en[0].fire_cd = 1000;
        {
            int enemy_y = en[0].y;
            enemy_update(0);
            enemy_slide_ok = en[0].y > enemy_y && en[0].ice_q > 0;
        }
        for (i = 0; i < 26; ++i) {
            int row;
            for (row = 0; row < 26; ++row)
                nametab[(row + 2) * 32 + i + 2] = 0;
        }
        players[0].used = 1;
        players[0].x = 112 << 2; players[0].y = 112 << 2;
        players[0].ice_dir = 2; players[0].ice_q = ICE_MOMENTUM_MAX;
        {
            int ground_y = players[0].y;
            player_update(0);
            snow_friction_ok = players[0].y == ground_y && players[0].ice_q == 0;
        }
        /* Stage 5 stores blue water as 0x12.  Check the actual map,
         * collision, and A* footprint against it. */
        load_stage(5);
        stage5_water_ok = tile_at(16, 10) == 0x12 &&
                          tank_wall((PF_X + 128) << 2,
                                    (PF_Y + 80) << 2) &&
                          astar_tile_cost(16, 10) == 0;
        /* Stage 17 stores its snow field as 0x21.  Drive on the real map
         * tile and verify both movement and accumulated momentum. */
        load_stage(17);
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        players[0].used = 1; players[0].respawn = 0; players[0].star = 0;
        players[0].x = (PF_X + 112) << 2;
        players[0].y = (PF_Y + 32) << 2;
        players[0].dir = 0; players[0].ice_dir = 0; players[0].ice_q = 0;
        {
            int snow_y = players[0].y;
            kb_test_key(SC_W, 1); kb_update(); player_update(0);
            stage17_snow_ok = tile_at(15, 5) == 0x21 &&
                              tank_on_snow(players[0].x, players[0].y) &&
                              !tank_wall(players[0].x, players[0].y) &&
                              players[0].y < snow_y && players[0].ice_q > 0;
            kb_test_key(SC_W, 0); kb_update();
        }
        terrain_ok = stage5_water_ok && stage17_snow_ok && water_ok &&
                    snow_drive_ok && snow_slide_ok && enemy_slide_ok &&
                    snow_friction_ok;
        fprintf(log, "terrain stage5 water=%d stage17 snow=%d water block=%d snow drive=%d snow slide=%d enemy slide=%d friction=%d ok=%d\n",
                stage5_water_ok, stage17_snow_ok, water_ok, snow_drive_ok,
                snow_slide_ok, enemy_slide_ok, snow_friction_ok, terrain_ok);
    }

    /* A one-pixel offset is corrected only if the 16-pixel corridor fits. */
    memset(en, 0, sizeof(en));
    for (i = 0; i < 26; ++i) {
        set_tile(8, i, 0x10);
        set_tile(11, i, 0x10);
    }
    players[0].used = 1; players[0].x = 89 << 2; players[0].y = 100 << 2;
    players[0].dir = 0; players[0].star = 0; players[0].respawn = 0;
    {
        int align_ok = player_align_lane(0, 0) && players[0].x == (88 << 2);
        int nofit_ok, over_ok, retry_ok;
        set_tile(10, 10, 0x10);
        players[0].x = 89 << 2;
        nofit_ok = !player_align_lane(0, 0) && players[0].x == (89 << 2);
        set_tile(10, 10, 0);
        players[0].x = 90 << 2;
        over_ok = !player_align_lane(0, 0) && players[0].x == (90 << 2);
        players[0].x = 89 << 2;
        kb_test_key(SC_W, 1); kb_update(); player_update(0);
        kb_test_key(SC_W, 0); kb_update();
        retry_ok = players[0].x == (88 << 2) && players[0].y < (100 << 2);
        motion_ok = motion_ok && align_ok && nofit_ok && over_ok && retry_ok;
        fprintf(log, "tank lane align=%d blocked_retry=%d nofit=%d over1px=%d\n",
                align_ok, retry_ok, nofit_ok, over_ok);
    }

    /* Enemies may overlap each other, but neither side may overlap players. */
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    players[0].used = 0;
    en[0].used = en[1].used = 1; en[0].star = en[1].star = 0;
    en[0].type = 0; en[0].x = en[1].x = 112 << 2;
    en[0].y = en[1].y = 112 << 2; en[0].dir = 2;
    en[0].ai_t = 1000; en[0].fire_cd = 1000;
    {
        int same_ok = !enemy_block_tanks(en[0].x, en[0].y, 0, -1);
        int y1 = en[1].y;
        enemy_update(0);
        same_ok = same_ok && en[0].y > (112 << 2) && en[1].y == y1;
        players[0].used = 1; players[0].x = en[0].x; players[0].y = en[0].y;
        players[0].star = 0; players[0].respawn = 0;
        players[1].used = 1; players[1].x = players[0].x; players[1].y = players[0].y;
        players[1].star = 0; players[1].respawn = 0;
        {
            int opposing_ok = enemy_block_tanks(players[0].x, players[0].y, 0, -1) &&
                              enemy_block_tanks(players[0].x, players[0].y, -1, 0);
            int players_ok = enemy_block_tanks(players[0].x, players[0].y, -1, 0) &&
                             enemy_block_tanks(players[0].x, players[0].y, -1, 1);
            motion_ok = motion_ok && same_ok && opposing_ok && players_ok;
            fprintf(log, "tank overlap enemies=%d opposing=%d players=%d\n",
                    same_ok, opposing_ok, players_ok);
        }
    }
    players[1].used = 0;
    enter_title();
    fprintf(log, "tank motion=%d\n", motion_ok);

    /* Menu item 2 starts a real two-player game with 30 shared tanks. */
    enter_title();
    test_tap(SC_S);
    test_tap(SC_ENTER);
    two_ok = state == ST_INTRO && two_player && lives == PLAYER_LIVES &&
             sel_row == 1;
    {
        const unsigned char *green = vid_test_sprite_palette(PLAYER_ATTR_P2);
        two_ok = two_ok && green[1] == 0x29 && green[2] == 0x09;
        fprintf(log, "2P menu state=%d lives=%d green=%02x,%02x ok=%d\n",
                state, lives, green[1], green[2], two_ok);
    }
    /* 1P must use the same three-color emphasis as 2P: bright body, dark
     * barrel, contrasting outline. Check actual framebuffer barrel pixels. */
    {
        const unsigned char *gold = vid_test_sprite_palette(0);
        int dx, dy, body = 0, barrel = 0;
        vid_clear(NC_BLACK);
        spr_draw(80, 208, 0, 0);
        for (dy = 208; dy < 224; ++dy)
            for (dx = 80; dx < 96; ++dx) {
                unsigned char c = fb[(unsigned long)(dy - 20) * SCR_W + dx + 32];
                if (c == gold[1]) ++body;
                if (c == gold[2]) ++barrel;
            }
        two_ok = two_ok && gold[1] == 0x38 && gold[2] == 0x18 &&
                 gold[3] == 0x27 && body > 0 && barrel > 0;
        fprintf(log, "1P palette body=%02x barrel=%02x outline=%02x pixels=%d/%d ok=%d\n",
                gold[1], gold[2], gold[3], body, barrel,
                gold[1] == 0x38 && gold[2] == 0x18 && gold[3] == 0x27 &&
                body > 0 && barrel > 0);
    }

    /* Menu item 1 now creates a human 1P plus an AI-controlled green 2P. */
    enter_title();
    test_tap(SC_ENTER);
    single_ok = state == ST_INTRO && !two_player && p2_active && !demo_mode;
    load_stage(1);
    for (i = 0; i < 26; ++i) {
        int row;
        for (row = 0; row < 26; ++row)
            nametab[(row + 2) * 32 + i + 2] = 0;
    }
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    item.used = 0;
    players[0].x = 80 << 2; players[0].y = 112 << 2; players[0].dir = 0;
    players[1].x = 144 << 2; players[1].y = 112 << 2; players[1].dir = 0;
    players[0].star = players[1].star = 0;
    players[0].respawn = players[1].respawn = 0;
    {
        int x0 = players[0].x, y0 = players[0].y;
        int x1 = players[1].x, y1 = players[1].y;
        int green_ink = 0;
        rng_state = 0;
        kb_test_key(SC_W, 1);
        kb_update();
        player_update(0);
        player_update(1);
        kb_test_key(SC_W, 0); kb_update();
        single_ok = single_ok && players[0].y < y0 && players[0].x == x0 &&
                    (players[1].x != x1 || players[1].y != y1);
        memset(pbul, 0, sizeof(pbul));
        kb_test_key(SC_J, 1); kb_update(); player_update(0);
        kb_test_key(SC_J, 0); kb_update();
        single_ok = single_ok && pbullets_used(0) == 1;
        vid_copy_bg();
        build_oam();
        spr_render(oam, oam_n);
        for (i = 0; i < oam_n; ++i)
            if (oam[i].attr == PLAYER_ATTR_P2) green_ink = 1;
        single_ok = single_ok && green_ink;
        fprintf(log, "1P plus 2P AI=%d human=%d ai=%d green_oam=%d\n",
                single_ok, players[0].y < y0,
                players[1].x != x1 || players[1].y != y1, green_ink);
    }

    /* Each new game mixes wall-clock seconds with BIOS ticks into its seed. */
    {
        unsigned int seed0, seed1;
        timer_ticks += 60UL;
        new_game(0);
        seed0 = rng_state;
        timer_ticks += 60UL;
        new_game(0);
        seed1 = rng_state;
        single_ok = single_ok && seed0 != seed1;
        fprintf(log, "per-game clock seed=%04x,%04x ok=%d\n",
                seed0, seed1, seed0 != seed1);
    }
    enter_title();
    test_frame("T_TITLE.PPM");
    {
        static const unsigned char dots[12][2] = {
            {59,203},{69,204},{77,204},{81,204},
            {131,203},{147,204},{155,203},{163,204},
            {172,203},{179,206},{187,204},{195,204}
        };
        int dx, dy;
        title_ok = 1;
        for (i = 0; i < 12; ++i) {
            test_phys_xy(dots[i][0], dots[i][1], &dx, &dy);
            if (dx < 0 || dx >= SCR_W || dy < 0 || dy >= SCR_H ||
                fb[(unsigned long)dy * SCR_W + dx] == NC_BLACK) title_ok = 0;
        }
        test_phys_xy(64, 216, &dx, &dy);
        if (dx < 0 || dx >= SCR_W || dy < 0 || dy >= SCR_H ||
            fb[(unsigned long)dy * SCR_W + dx] != NC_BLACK) title_ok = 0;
        fprintf(log, "title footer=%d\n", title_ok);
    }
    test_tap(SC_S);
    test_tap(SC_S);
    test_tap(SC_ENTER);
    fprintf(log, "editor state=%d row=%d\n", state, sel_row);
    editor_ok = state == ST_EDITOR && !two_player &&
                nametab[2 * 32 + 2] == EDIT_GRID &&
                nametab[960] == 0 &&
                fb[13UL * SCR_W + (vid_nes_x ? vid_nes_x + 16 : 20)] == NC_BLACK;
    {
        unsigned char far *gp = vid_test_stage_chr() + 0x1000 + 0x0F * 16;
        unsigned char far *bp = vid_test_stage_chr() + 0x1000 + 0x11 * 16;
        unsigned char far *ip = vid_test_stage_chr() + 0x1000 + 0x12 * 16;
        const unsigned char *ep = vid_test_palette();
        fprintf(log, "editor cell=%02x attr=%02x pixel=%02x\n",
                nametab[2 * 32 + 2], nametab[960],
                fb[13UL * SCR_W + (vid_nes_x ? vid_nes_x + 16 : 20)]);
        fprintf(log, "chr 0f=%02x,%02x 11=%02x 12=%02x pal=%02x,%02x,%02x,%02x\n",
                gp[0], gp[1], bp[0], ip[0], ep[0], ep[1], ep[2], ep[3]);
    }
    test_frame("T_EDITOR.PPM");

    before = nametab[2 * 32 + 2];
    test_tap(SC_SPACE);
    editor_ok = editor_ok && before == EDIT_GRID &&
                nametab[2 * 32 + 2] == 0x0F;
    fprintf(log, "paint before=%02x after=%02x brush=%d\n",
            before, nametab[2 * 32 + 2], edit_brush);
    kb_test_key(SC_D, 1);
    for (i = 0; i < 12; ++i) { kb_update(); update(); }
    kb_test_key(SC_D, 0); kb_update();
    fprintf(log, "cursor x=%d y=%d\n", edit_x, edit_y);
    test_frame("T_EDIT2.PPM");
    test_tap(SC_ENTER);
    fprintf(log, "test play state=%d edit_test=%d grid=%02x\n",
            state, edit_test, nametab[2 * 32 + 2]);
    editor_ok = editor_ok && state == ST_PLAY && edit_test == 1 &&
                nametab[2 * 32 + 2] == 0x0F;
    test_frame("T_EPLAY.PPM");
    test_tap(SC_SPACE);
    editor_ok = editor_ok && state == ST_EDITOR && edit_test == 0 &&
                nametab[2 * 32 + 2] == 0x0F;
    test_tap(SC_ENTER);
    fprintf(log, "editor grid and test return=%d\n", editor_ok);

    enter_title();
    test_tap(SC_ENTER);
    test_tap(SC_ENTER);
    state_t = 1;
    kb_update(); update();
    players[0].respawn = 0; players[0].star = 0;
    {
        int x0 = players[0].x, y0 = players[0].y;
        kb_test_key(SC_W, 1);
        for (i = 0; i < 60; ++i) { kb_update(); player_update(0); }
        kb_test_key(SC_W, 0); kb_update();
        moved = (x0 != players[0].x || y0 != players[0].y);
        fprintf(log, "wasd moved=%d dx=%d dy=%d bullet=%d\n",
                moved, players[0].x - x0, players[0].y - y0, pbullets_used(0));
    }
    test_frame("T_PLAY.PPM");
    test_dump_codes("T_CODE.PPM");
    kb_test_key(SC_J, 1); kb_update(); player_update(0);
    kb_test_key(SC_J, 0); kb_update();
    fprintf(log, "fire bullets=%d\n", pbullets_used(0));
    test_frame("T_FIRE.PPM");
    test_tap(SC_ENTER);
    fprintf(log, "paused=%d stage=%d\n", paused, level);

    /* U/I are held autofire, including refire after the previous shot. */
    paused = 0;
    memset(pbul, 0, sizeof(pbul));
    kb_test_key(SC_U, 1); kb_update(); player_update(0);
    i = pbullets_used(0);
    memset(pbul, 0, sizeof(pbul));
    for (moved = 0; moved < 16; ++moved) { kb_update(); player_update(0); }
    fprintf(log, "autofire first=%d refire=%d\n", i, pbullets_used(0));
    kb_test_key(SC_U, 0); kb_update();
    memset(pbul, 0, sizeof(pbul));

    /* One hit opens a 16-pixel brick lane across the tank's path. */
    load_stage(1);
    set_tile(2, 3, 0x0F); set_tile(3, 3, 0x0F); set_tile(4, 3, 0x0F);
    memset(pbul, 0, sizeof(pbul));
    pbul[0].used = 1; pbul[0].dir = 2;
    pbul[0].x = (PF_X + 3 * 8 + 6) << 2;
    pbul[0].y = (PF_Y + 3 * 8) << 2;
    bullet_move(&pbul[0]);
    brick_ok = tile_at(2, 3) == 0x0F && tile_at(3, 3) == 0 &&
               tile_at(4, 3) == 0 && !pbul[0].used;
    fprintf(log, "brick 16px lane=%02x,%02x,%02x ok=%d\n",
            tile_at(2, 3), tile_at(3, 3), tile_at(4, 3), brick_ok);

    /* A horizontal shot opens the same width perpendicular to its travel. */
    set_tile(6, 2, 0x0F); set_tile(6, 3, 0x0F); set_tile(6, 4, 0x0F);
    pbul[0].used = 1; pbul[0].dir = 3;
    pbul[0].x = (PF_X + 6 * 8 - 1) << 2;
    pbul[0].y = (PF_Y + 3 * 8 + 2) << 2;
    bullet_move(&pbul[0]);
    brick_ok = brick_ok && tile_at(6, 2) == 0x0B &&
               tile_at(6, 3) == 0x0A && tile_at(6, 4) == 0x0E && !pbul[0].used;
    fprintf(log, "brick horizontal lane=%02x,%02x,%02x ok=%d\n",
            tile_at(6, 2), tile_at(6, 3), tile_at(6, 4), brick_ok);

    /* The drawn brick must match the stored mask, quadrant by quadrant.
     * This is the check that catches bricks that stay on screen while the
     * collision mask already says they are gone. */
    {
        static const unsigned char masks[5] = {0x0F, 0x0D, 0x0B, 0x07, 0x00};
        int m;
        brick_ok = brick_ok && 1;
        for (m = 0; m < 5; ++m) {
            unsigned char want = masks[m], got;
            set_tile(4, 4, want);
            bg_tile(6, 6);
            got = test_tile_visual(4, 4);
            if (got != want) {
                brick_ok = 0;
                fprintf(log, "brick visual mask %02x drawn as %02x\n",
                        want, got);
            }
        }
        fprintf(log, "brick visual masks=%d\n", brick_ok);
    }

    /* Items never time out; a later carrier replaces the current item. */
    load_stage(1);
    two_player = 0;
    players[0].x = 80 << 2; players[0].y = 40 << 2;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0;
    item.used = 1; item.type = 0; item.x = 48; item.y = 48;
    for (i = 0; i < 1000; ++i) item_update();
    item_ok = item.used;
    item.x = players[0].x >> 2; item.y = players[0].y >> 2;
    item_update();
    item_ok = item_ok && !item.used && players[0].shield == 600;
    item.used = 1; item.type = 5; item.x = 1; item.y = 1;
    memset(en, 0, sizeof(en));
    en[0].used = 1; en[0].star = 0; en[0].hp = 1; en[0].carrier = 1;
    en[0].x = 96 << 2; en[0].y = 40 << 2;
    kill_enemy(0, 0);
    item_ok = item_ok && item.used && item.x != 1 && item.y != 1;
    item.used = 0;
    fprintf(log, "item persistent pickup replace=%d\n", item_ok);

    /* Shovel protects the real base enclosure with one steel layer.  Expiry
     * restores full bricks even if part of the steel was destroyed, and a
     * stage change must not copy the old temporary enclosure into the map. */
    {
        int steel_ok = 1, silver_ok = 1, stage_load_ok = 1, restored_ok = 1;
        int silver_seen = 0;
        load_stage(1);
        item.type = 2;
        item_pickup(0);
        for (i = 0; i < 8; ++i)
            steel_ok = steel_ok &&
                       tile_at(base_ring[i][0], base_ring[i][1]) == SHOVEL_STEEL;
        steel_ok = steel_ok && shovel_t == 900 && saved_ok;
        /* Inspect the rendered ring: temporary steel must use grey/white,
         * never the red brick palette inherited from its attribute quadrant. */
        for (i = 0; i < 8; ++i) {
            int dx, dy, x, y;
            for (y = 0; y < 8; ++y) for (x = 0; x < 8; ++x) {
                unsigned char ink;
                test_phys_xy(PF_X + base_ring[i][0] * 8 + x,
                             PF_Y + base_ring[i][1] * 8 + y, &dx, &dy);
                ink = fb[(unsigned long)dy * SCR_W + dx];
                if (ink == 0x17 || ink == 0x06) silver_ok = 0;
                if (ink == 0x20) silver_seen = 1;
            }
        }
        steel_ok = steel_ok && silver_ok && silver_seen;
        set_tile(base_ring[0][0], base_ring[0][1], 0);
        load_stage(5);
        for (i = 0; i < 8; ++i)
            stage_load_ok = stage_load_ok &&
                            tile_at(base_ring[i][0], base_ring[i][1]) == 0x0F;
        stage_load_ok = stage_load_ok && !saved_ok && shovel_t == 0 &&
                        tile_at(12, 24) == 0xC8 && tile_at(13, 25) == 0xCB;
        item.type = 2;
        item_pickup(0);
        set_tile(base_ring[1][0], base_ring[1][1], 0);
        players[0].used = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        item.used = 0; spawn_left = 1; demo_mode = 0;
        state = ST_PLAY; paused = 0; shovel_t = 1;
        update_play();
        for (i = 0; i < 8; ++i)
            restored_ok = restored_ok &&
                          tile_at(base_ring[i][0], base_ring[i][1]) == 0x0F;
        restored_ok = restored_ok && !saved_ok && shovel_t == 0;
        item_ok = item_ok && steel_ok && stage_load_ok && restored_ok;
        fprintf(log, "shovel steel=%d stage load=%d restore=%d ok=%d\n",
                steel_ok, stage_load_ok, restored_ok, item_ok);
    }

    /* An enemy that grabs the "tank" item adds a tank to the wave.  That
     * tank has to exist in the composition as well: a counter nothing can
     * ever send out keeps the stage from ending, which used to freeze the
     * demo with an empty battlefield. */
    {
        int wave_ok, drain_ok, guard_ok, sum, k, e2;

        load_stage(5);                 /* every fifth stage is a hell stage */
        demo_mode = 1; two_player = 0; p2_active = 0;
        state = ST_PLAY; paused = 0;
        memset(en, 0, sizeof(en));
        memset(ebul, 0, sizeof(ebul));
        memset(booms, 0, sizeof(booms));
        memset(pops, 0, sizeof(pops));
        item.used = 1; item.type = 5; item.x = 32; item.y = 32;
        en[0].used = 1; en[0].star = 0; en[0].hp = 1; en[0].power = 0;
        en[0].x = 32 << 2; en[0].y = 32 << 2;
        hell_mode = 1;
        item_update();                 /* the enemy picks the item up */
        hell_mode = 0;
        sum = 0;
        for (k = 0; k < 4; ++k) sum += comp_left[k];
        wave_ok = spawn_left == 21 && sum == 21;

        /* Send the whole wave out, destroying every tank at once: the
         * stage must still be able to end. */
        memset(en, 0, sizeof(en));
        for (k = 0; k < 200 && spawn_left > 0; ++k) {
            spawn_timer = 0;
            try_spawn();
            for (e2 = 0; e2 < 4; ++e2) if (en[e2].used) kill_enemy(e2, 0);
            memset(en, 0, sizeof(en));
        }
        drain_ok = spawn_left == 0;

        /* A counter that nothing can spawn has to be dropped. */
        for (k = 0; k < 4; ++k) comp_left[k] = 0;
        spawn_left = 3;
        spawn_timer = 0;
        try_spawn();
        guard_ok = spawn_left == 0;

        fprintf(log, "wave extra tank=%d drain=%d guard=%d ok=%d\n",
                wave_ok, drain_ok, guard_ok,
                wave_ok && drain_ok && guard_ok);
        item_ok = item_ok && wave_ok && drain_ok && guard_ok;
        demo_mode = 0;            /* the following cases run a normal game */
    }

    /* A 4x4 bullet only hits when its actual box overlaps the tank. */
    load_stage(1);
    memset(en, 0, sizeof(en));
    en[0].used = 1; en[0].star = 0; en[0].hp = 1;
    en[0].x = 96 << 2; en[0].y = 40 << 2;
    memset(pbul, 0, sizeof(pbul));
    pbul[0].used = 1; pbul[0].owner = 0;
    pbul[0].x = en[0].x + 24; pbul[0].y = en[0].y - 40;
    hitbox_ok = !bullet_tanks(&pbul[0]) && en[0].used;
    pbul[0].y = en[0].y - 15;
    hitbox_ok = hitbox_ok && bullet_tanks(&pbul[0]) && !en[0].used;
    fprintf(log, "bullet tank exact hitbox=%d\n", hitbox_ok);

    /* 2P uses raw arrows/End/Home; arrows must never alias 1P's WASD. */
    two_player = 1;
    p2_active = 1;
    load_stage(1);
    state = ST_PLAY; level = 0;
    tank_power[0] = tank_power[1] = 0;
    players[0].x = 80 << 2; players[0].y = 208 << 2;
    players[1].x = 144 << 2; players[1].y = 208 << 2;
    players[0].star = players[1].star = 0;
    players[0].respawn = players[1].respawn = 0;
    {
        int px, py, green_ink = 0;
        vid_copy_bg();
        build_oam();
        spr_render(oam, oam_n);
        for (py = 208; py < 224; ++py)
            for (px = 144; px < 160; ++px) {
                int dx, dy;
                test_phys_xy(px, py, &dx, &dy);
                if (dy < 0 || dy >= 200) continue;
                {
                    unsigned char c = fb[(unsigned long)dy * SCR_W + dx];
                    if (c == 0x29 || c == 0x09 || c == 0x1B) green_ink = 1;
                }
            }
        two_ok = two_ok && green_ink;
        fprintf(log, "2P green framebuffer=%d\n", green_ink);
    }
    memset(pbul, 0, sizeof(pbul));
    {
        int x1 = players[1].x;
        int move_ok, fire_ok, quota_ok, wasd_ok, life_ok;
        kb_test_extended(SC_LEFT);
        kb_update();
        player_update(0);
        player_update(1);
        move_ok = players[0].x == (80 << 2) && players[1].x < x1;
        two_ok = two_ok && move_ok;
        kb_test_extended(SC_LEFT | 0x80);
        kb_update();

        kb_test_extended(SC_END);
        kb_update(); player_update(1);
        fire_ok = pbullets_used(1) == 1;
        memset(pbul, 0, sizeof(pbul));
        kb_update(); player_update(1);
        fire_ok = fire_ok && pbullets_used(1) == 0; /* no held autofire */
        kb_test_extended(SC_END | 0x80);
        kb_update();
        kb_test_extended(SC_HOME);
        kb_update(); player_update(1);
        fire_ok = fire_ok && pbullets_used(1) == 1;
        kb_test_extended(SC_HOME | 0x80);
        kb_update();
        memset(pbul, 0, sizeof(pbul));
        two_ok = two_ok && fire_ok;

        player_fire(0); player_fire(0);
        player_fire(1); player_fire(1);
        quota_ok = pbullets_used(0) == 1 && pbullets_used(1) == 1;
        /* One pickup for each tank: concurrent bullets rise to two. */
        tank_power[0] = tank_power[1] = 1;
        player_fire(0); player_fire(0);
        player_fire(1); player_fire(1);
        quota_ok = quota_ok && pbullets_used(0) == 2 && pbullets_used(1) == 2 &&
                   pbul[0].used && pbul[1].used && pbul[2].used && pbul[3].used;
        tank_power[0] = tank_power[1] = 0;
        level = 0;
        two_ok = two_ok && quota_ok;
        memset(pbul, 0, sizeof(pbul));
        kb_test_key(SC_U, 1);
        kb_update(); player_update(1);
        two_ok = two_ok && pbullets_used(1) == 0;
        kb_test_key(SC_U, 0); kb_update();

        {
            int y0 = players[0].y, y1 = players[1].y;
            kb_test_key(SC_W, 1);
            kb_update(); player_update(0);
            wasd_ok = players[0].y < y0 && players[1].y == y1;
            two_ok = two_ok && wasd_ok;
            kb_test_key(SC_W, 0); kb_update();
        }
        fprintf(log, "2P input move=%d fire=%d quota=%d wasd=%d\n",
                move_ok, fire_ok, quota_ok, wasd_ok);
    }
    lives = 1; players[0].used = players[1].used = 1;
    players[0].respawn = players[1].respawn = 0;
    state = ST_PLAY;
    player_die(0);
    {
        int life_ok = lives == 0 && players[0].respawn == 90 &&
                      state == ST_PLAY;
        player_die(1);
        life_ok = life_ok && lives == -1 && !players[1].used &&
                  players[0].used && state == ST_PLAY;
        players[0].respawn = 0;
        player_die(0);
        life_ok = life_ok && state == ST_GAMEOVER && go_phase == 1;
        two_ok = two_ok && life_ok;
        fprintf(log, "2P shared life flow=%d\n", life_ok);
    }
    fprintf(log, "2P controls quotas shared lives=%d\n", two_ok);

    /* Any item upgrades the grabbing tank: one more concurrent bullet, up to
     * five.  The upgrade survives stage loads and is lost when the tank
     * dies. */
    load_stage(1);
    two_player = 0; p2_active = 0; demo_mode = 0;
    state = ST_PLAY; paused = 0;
    memset(en, 0, sizeof(en));
    memset(pbul, 0, sizeof(pbul));
    memset(ebul, 0, sizeof(ebul));
    players[0].used = 1; players[0].star = 0; players[0].respawn = 0;
    players[0].shield = 0;
    players[0].x = 80 << 2; players[0].y = 112 << 2;
    tank_power[0] = tank_power[1] = 0;
    level = 0;
    {
        int up_ok, cap5, death_ok, i2;

        for (i2 = 0; i2 < 4; ++i2) player_fire(0);
        up_ok = pbullets_used(0) == 1;
        memset(pbul, 0, sizeof(pbul));

        for (i2 = 0; i2 < 6; ++i2) {
            item.used = 1;
            item.type = (unsigned char)i2;
            item_pickup(0);
        }
        for (i2 = 0; i2 < 7; ++i2) player_fire(0);
        cap5 = pbullets_used(0) == 5 && tank_power[0] == MAX_TANK_POWER;
        memset(pbul, 0, sizeof(pbul));

        /* Stage loads keep the upgrade; only dying clears it. */
        load_stage(2);
        state = ST_PLAY;
        cap5 = cap5 && tank_power[0] == MAX_TANK_POWER;

        lives = 3;
        players[0].used = 1;
        players[0].respawn = 0;
        player_die(0);
        death_ok = tank_power[0] == 0 && players[0].respawn == 90;
        players[0].respawn = 0; players[0].star = 0;
        for (i2 = 0; i2 < 4; ++i2) player_fire(0);
        death_ok = death_ok && pbullets_used(0) == 1;
        memset(pbul, 0, sizeof(pbul));
        up_ok = up_ok && cap5 && death_ok;
        two_ok = two_ok && up_ok;
        fprintf(log, "pickup bullets cap5=%d death_clear=%d ok=%d\n",
                cap5, death_ok, up_ok);
    }

    /* Player shot destroys an enemy and leaves an explosion. */
    load_stage(1);
    two_player = 0;
    for (i = 9; i <= 12; ++i) {
        set_tile(i, 2, 0); set_tile(i, 3, 0);
        set_tile(i, 4, 0); set_tile(i, 5, 0);
    }
    en[0].used = 1; en[0].star = 0; en[0].hp = 1;
    en[0].x = 96 << 2; en[0].y = 40 << 2;
    memset(booms, 0, sizeof(booms));
    memset(pbul, 0, sizeof(pbul));
    pbul[0].used = 1; pbul[0].dir = 0;
    pbul[0].x = en[0].x + 24; pbul[0].y = en[0].y + 32;
    bullet_move(&pbul[0]);
    tank_ok = !en[0].used && !pbul[0].used && booms[0].used;
    fprintf(log, "tank hit enemy=%d boom=%d ok=%d\n",
            en[0].used, booms[0].used, tank_ok);

    /* Enemy shot kills the player and produces the death explosion. */
    load_stage(1);
    for (i = 7; i <= 10; ++i) {
        set_tile(i, 2, 0); set_tile(i, 3, 0);
        set_tile(i, 4, 0); set_tile(i, 5, 0);
    }
    players[0].x = 80 << 2; players[0].y = 40 << 2;
    players[0].star = 0; players[0].respawn = 0; players[0].shield = 0; lives = 2;
    memset(booms, 0, sizeof(booms));
    memset(ebul, 0, sizeof(ebul));
    ebul[0].used = 1; ebul[0].owner = 2; ebul[0].dir = 0;
    ebul[0].x = players[0].x + 24; ebul[0].y = players[0].y + 32;
    bullet_move(&ebul[0]);
    tank_ok = tank_ok && lives == 1 && players[0].respawn == 90 && booms[0].used;
    fprintf(log, "player hit lives=%d respawn=%d boom=%d\n",
            lives, players[0].respawn, booms[0].used);

    /* Load every stage and exercise clear/credits/game-over transitions. */
    flow_ok = 1;
    for (i = 1; i <= 35; ++i) {
        int t, total = 0;
        load_stage(i);
        for (t = 0; t < 4; ++t) total += comp_left[t];
        if (stage != i || spawn_left != 20 || total != 20 || !base_alive ||
            nametab[0] != 0x11 || nametab[2 * 32] != 0x11)
            flow_ok = 0;
    }
    load_stage(1);
    if (nametab[8 * 32 + 14] != 0x10) flow_ok = 0;
    load_stage(1);
    state = ST_CLEAR; state_t = 1;
    kb_update(); update();
    if (state != ST_INTRO || stage != 2) flow_ok = 0;
    load_stage(35);
    state = ST_CLEAR; state_t = 1;
    kb_update(); update();
    if (state != ST_GAMEOVER || go_phase != 2) flow_ok = 0;
    state_t = 1; kb_update(); update();
    if (state != ST_TITLE) flow_ok = 0;
    load_stage(1);
    lives = 0; player_die(0);
    if (state != ST_GAMEOVER || go_phase != 1) flow_ok = 0;
    state_t = 1; kb_update(); update();
    if (go_phase != 2) flow_ok = 0;
    state_t = 1; kb_update(); update();
    if (state != ST_TITLE) flow_ok = 0;
    fprintf(log, "35 stages and state flow=%d\n", flow_ok);

    /* A minute into a round the top brick row falls, then one row a second
     * from the top down; steel keeps standing. */
    {
        int tx, ty, r2, r3, r4, r2b, r3b, r4b;
        int steel_b, steel_a, bricks_a, wipe_ok, hell_ok;
        load_stage(1);
        demo_mode = 0; two_player = 0; p2_active = 0;
        state = ST_PLAY; paused = 0;
        memset(en, 0, sizeof(en));
        memset(pbul, 0, sizeof(pbul));
        memset(ebul, 0, sizeof(ebul));
        memset(booms, 0, sizeof(booms));
        memset(pops, 0, sizeof(pops));
        base_wait = 0;
        players[0].used = 1; players[0].respawn = 0; players[0].star = 0;

        r2 = r3 = r4 = 0;
        steel_b = 0;
        for (ty = 0; ty < 26; ++ty)
            for (tx = 0; tx < 26; ++tx) {
                unsigned char v = tile_at(tx, ty);
                if (brick_mask(v)) {
                    if (ty == 2) ++r2;
                    if (ty == 3) ++r3;
                    if (ty == 4) ++r4;
                }
                if (v == 0x10) ++steel_b;
            }
        r2b = r2; r3b = r3; r4b = r4;
        wipe_ok = r2b > 0 && r3b > 0 && r4b > 0;

        /* 60 s: the sweep starts.  Stage 1 rows 0 and 1 have no bricks, so
         * the state is observed on rows 2..4. */
        stage_ticks = BRICK_WIPE_TICKS - 1;
        wipe_row = 0;
        update_play();
        /* 62 s: rows 0..2 are cleared, row 3 still stands. */
        stage_ticks = BRICK_WIPE_TICKS + 2 * AI_TICKS_PER_SECOND;
        update_play();
        r2 = r3 = 0;
        for (tx = 0; tx < 26; ++tx) {
            if (brick_mask(tile_at(tx, 2))) ++r2;
            if (brick_mask(tile_at(tx, 3))) ++r3;
        }
        wipe_ok = wipe_ok && r2 == 0 && r3 == r3b;

        /* 63 s: row 3 goes too, row 4 still stands. */
        stage_ticks = BRICK_WIPE_TICKS + 3 * AI_TICKS_PER_SECOND;
        update_play();
        r3 = r4 = 0;
        for (tx = 0; tx < 26; ++tx) {
            if (brick_mask(tile_at(tx, 3))) ++r3;
            if (brick_mask(tile_at(tx, 4))) ++r4;
        }
        wipe_ok = wipe_ok && r3 == 0 && r4 == r4b;

        /* 26 s later the whole field is swept and steel is untouched. */
        stage_ticks = BRICK_WIPE_TICKS + BRICK_WIPE_ROWS * AI_TICKS_PER_SECOND;
        update_play();
        bricks_a = steel_a = 0;
        for (ty = 0; ty < 26; ++ty)
            for (tx = 0; tx < 26; ++tx) {
                unsigned char v = tile_at(tx, ty);
                if (brick_mask(v)) ++bricks_a;
                if (v == 0x10) ++steel_a;
            }
        wipe_ok = wipe_ok && bricks_a == 0 && steel_a == steel_b;

        /* A hell round starts the sweep after 15 seconds instead of 30. */
        load_stage(1);
        hell_mode = 1;
        wipe_row = 0;
        stage_ticks = BRICK_WIPE_HELL_TICKS - 1;
        update_play();
        stage_ticks = BRICK_WIPE_HELL_TICKS + 2 * AI_TICKS_PER_SECOND;
        update_play();
        r2 = r3 = 0;
        for (tx = 0; tx < 26; ++tx) {
            if (brick_mask(tile_at(tx, 2))) ++r2;
            if (brick_mask(tile_at(tx, 3))) ++r3;
        }
        hell_ok = r2 == 0 && r3 == r3b;
        hell_mode = 0;
        wipe_ok = wipe_ok && hell_ok;

        fprintf(log, "brick sweep row2=%d row3=%d left=%d steel=%d hell=%d ok=%d\n",
                r2b, r3b, bricks_a, steel_a, hell_ok, wipe_ok);
        flow_ok = flow_ok && wipe_ok;
    }

    /* Moving to the next stage keeps the remaining tanks and the collected
     * firepower; only a new game from the menu starts over. */
    {
        int keep_ok = 1, refill_ok = 1;
        p2_active = 0;
        demo_mode = 0; two_player = 0; state = ST_PLAY; paused = 0;
        lives = 7; tank_power[0] = 2; tank_power[1] = 0;
        load_stage(2);
        if (lives != 7 || tank_power[0] != 2) keep_ok = 0;
        /* The demo advances to the next map with the same counters. */
        demo_mode = 1;
        lives = 4; tank_power[0] = 3;
        demo_next_stage();
        if (lives != 4 || tank_power[0] != 3) keep_ok = 0;
        /* A demo that already ran out of tanks refills for the next map. */
        lives = -1;
        demo_next_stage();
        if (lives != PLAYER_LIVES) refill_ok = 0;
        demo_mode = 0; p2_active = 0;
        lives = PLAYER_LIVES; tank_power[0] = tank_power[1] = 0;
        flow_ok = flow_ok && keep_ok && refill_ok;
        fprintf(log, "stage carry lives=%d power=%d refill=%d ok=%d\n",
                keep_ok, keep_ok, refill_ok, keep_ok && refill_ok);
    }

    kb_test_key(SC_ESC, 1); kb_update();
    i = exit_requested();
    kb_test_key(SC_ESC, 0); kb_update();
    flow_ok = flow_ok && i && quit;
    fprintf(log, "escape exit=%d\n", i);
    quit = 0;

    /* A human first-stage screen waits for Enter and accepts A/B stage changes.
     * J/Home are A (previous), K/End are B (next). */
    intro_ok = 1;
    enter_title();
    sel_stage = 1;
    test_tap(SC_ENTER);
    intro_ok = state == ST_INTRO && intro_wait && stage == 1;
    {
        int held_t = state_t;
        for (i = 0; i < 100; ++i) { kb_update(); update(); }
        intro_ok = intro_ok && state == ST_INTRO && intro_wait &&
                   state_t == held_t;
    }
    test_tap(SC_J);
    intro_ok = intro_ok && stage == 35;
    test_tap(SC_K);
    intro_ok = intro_ok && stage == 1;
    test_tap(SC_K);
    intro_ok = intro_ok && stage == 2;
    test_tap(SC_HOME);
    intro_ok = intro_ok && stage == 1;
    test_tap(SC_END);
    intro_ok = intro_ok && stage == 2;
    test_tap(SC_ENTER);
    intro_ok = intro_ok && state == ST_PLAY && !intro_wait && stage == 2;
    fprintf(log, "initial stage wait select confirm=%d\n", intro_ok);

    load_stage(1);
    state = ST_PLAY;
    players[0].star = 0;
    snd_music_play(stage_music_track(stage));
    timer_init();
    {
        unsigned long started = timer_ticks, logic_frames = 0, tick_delta;
        unsigned int music_begin, music_delta;
        int steps;
        /* Deliberately do no game work here: only INT 8 may advance BGM. */
        while (timer_ticks - started < 60) { /* spin */ }
        isr_music_ok = snd_test_music_active() &&
                       snd_test_music_frame() >= 55 &&
                       snd_test_music_frame() <= 65 &&
                       snd_test_opl_pending() == 0;
        fprintf(log, "PIT music during main stall frame=%u ok=%d pending=%u\n",
                snd_test_music_frame(), isr_music_ok,
                snd_test_opl_pending());
        started = timer_ticks;
        music_begin = snd_test_music_frame();
        game_speed_accum = 0;
        for (i = 0; i < 180; ++i) {
            wait_frame();
            steps = game_logic_steps();
            kb_update();
            while (steps-- > 0) {
                ++gframe;
                update();
                kb_update();
                ++logic_frames;
            }
            render();
            vid_blit();
        }
        music_delta = snd_test_music_frame() - music_begin;
        tick_delta = timer_ticks - started;
        fprintf(log, "180 display frames logic=%lu music=%u ticks=%lu\n",
                logic_frames, music_delta, tick_delta);
        flow_ok = flow_ok && logic_frames == 324 &&
                 music_delta + 2 >= tick_delta && music_delta <= tick_delta + 2 &&
                 tick_delta >= 180 && tick_delta <= 400 && isr_music_ok;
        timer_done();
    }

    /* Hell mode: exactly one tank owns the A* hunt, it presses straight at
     * the base, and its plan does not depend on the frame rate. */
    {
        int claim_ok, route_ok, drive_ok, fps_ok, replan_ok, handover_ok;
        int walk_ok, gun_ok, assault_ok, dir0, all_ok;

        load_stage(1);
        hell_mode = 1;
        memset(en, 0, sizeof(en));
        en[0].used = 1; en[1].used = 1;
        en[0].x = 16 << 2; en[0].y = 16 << 2;
        en[1].x = 48 << 2; en[1].y = 16 << 2;
        en[0].path_dirty = 1;
        en[1].path_dirty = 1;
        /* The first claimant keeps the hunt while it lives. */
        claim_ok = hell_claim_base(0) && !hell_claim_base(1) &&
                   en[0].hunting && !en[1].hunting;
        hell_hunter_drive(0);
        /* The route ends on the base cell: the hunter has no other
         * objective to scan for. */
        route_ok = en[0].path_len > 0 &&
                   (int)en[0].ai_path[en[0].path_len - 1] ==
                   (HELL_BASE_CELL_Y >> 1) * ASTAR_GRID +
                   (HELL_BASE_CELL_X >> 1);
        dir0 = (int)en[0].dir;
        /* From the top left spawn the base is down and to the right. */
        drive_ok = (dir0 == 2 || dir0 == 3);
        /* A low frame rate must not change anything. */
        fps_low = 1;
        hell_hunter_drive(0);
        fps_ok = en[0].path_len > 0 && (int)en[0].dir == dir0;
        fps_low = 0;
        /* Being blocked re-plans the same route, it does not roll a new
         * objective. */
        en[0].path_dirty = 1;
        hell_hunter_drive(0);
        replan_ok = en[0].path_len > 0 && (int)en[0].dir == dir0 &&
                    en[0].path_pos <= en[0].path_len;
        /* Stepping the tank with the live bullet update walks it from the
         * spawn point into the assault box around the eagle: the route, not a
         * random turn, decides where it goes. */
        {
            int best = 1 << 28, k, dist, cx, cy;

            players[0].used = 0;
            players[1].used = 0;
            en[1].used = 0;
            for (k = 0; k < 1200; ++k) {
                enemy_update(0);
                bullets_update();
                cx = (en[0].x >> 2) + 8;
                cy = (en[0].y >> 2) + 8;
                dist = abs(cx - HELL_EAGLE_CX);
                if (abs(cy - HELL_EAGLE_CY) > dist)
                    dist = abs(cy - HELL_EAGLE_CY);
                if (dist < best) best = dist;
            }
            walk_ok = best <= HELL_ASSAULT_R;
            fprintf(log, "hell walk zone=%d best=%d x=%d y=%d "
                    "len=%d pos=%d\n", HELL_ASSAULT_R, best, en[0].x,
                    en[0].y, (int)en[0].path_len, (int)en[0].path_pos);
        }
        /* The same repeat as our autofire, five shells at most. */
        {
            int k, used, shots = 0, max_live = 0, s1 = -1, s2 = -1, gap;
            int cap_ok, rate_ok;

            for (k = 0; k < HELL_BUL_MAX; ++k) hbul[k].used = 1;
            ebul[0].used = 0;
            cap_ok = !enemy_can_fire(0);
            hbul[HELL_BUL_MAX - 1].used = 0;
            ebul[0].used = 1;
            cap_ok = cap_ok && enemy_can_fire(0);
            ebul[0].used = 0;
            memset(hbul, 0, sizeof(hbul));
            hbul_count = 0;
            en[0].fire_cd = 0;
            for (k = 0; k < AI_TICKS_PER_SECOND * 4; ++k) {
                enemy_update(0);
                used = 0;
                for (i = 0; i < HELL_BUL_MAX; ++i) if (hbul[i].used) ++used;
                if (used) {
                    ++shots;
                    if (shots == 1) s1 = k;
                    else if (shots == 2) s2 = k;
                }
                if (used > max_live) max_live = used;
                /* Retire the shell at once so the clock, not the belt,
                 * decides when the next shot leaves the barrel. */
                for (i = 0; i < HELL_BUL_MAX; ++i) hbul[i].used = 0;
            }
            gap = s2 - s1;
            rate_ok = gap == HELL_FIRE_CD && max_live == 1 &&
                      hbul_count == shots &&
                      shots == (AI_TICKS_PER_SECOND * 4 + HELL_FIRE_CD - 1) /
                               HELL_FIRE_CD;
            gun_ok = cap_ok && rate_ok;
            fprintf(log, "hell gun cap=%d shots=%d of %d every=%d live=%d "
                    "born=%d\n", cap_ok, shots,
                    AI_TICKS_PER_SECOND * 4, gap, max_live, hbul_count);
        }
        /* Parked at the base it drops the route and hammers the eagle. */
        {
            int k, born, fired, drift, kill_at = -1;

            load_stage(1);
            hell_mode = 1;
            born = hbul_count;
            memset(en, 0, sizeof(en));
            en[0].used = 1;
            en[0].hunting = 1;
            hell_base_hunter = 0;
            players[0].used = 0;
            players[1].used = 0;
            en[0].x = HELL_GOAL_QX;
            en[0].y = HELL_GOAL_QY;
            en[0].fire_cd = 0;
            for (k = 0; k < AI_TICKS_PER_SECOND * 30; ++k) {
                enemy_update(0);
                bullets_update();
                if (kill_at < 0 && !base_alive) kill_at = k;
            }
            fired = hbul_count - born;
            drift = abs((en[0].x >> 2) + 8 - HELL_EAGLE_CX);
            assault_ok = kill_at >= 0 &&
                         kill_at <= AI_TICKS_PER_SECOND * 4 &&
                         drift <= HELL_ASSAULT_R;
            fprintf(log, "hell assault dead=%d shells=%d kill=%d of %d "
                    "drift=%d x=%d y=%d\n", base_alive ? 0 : 1, fired,
                    kill_at, AI_TICKS_PER_SECOND * 30, drift,
                    en[0].x, en[0].y);
        }
        /* Only the explosion hands the hunt over. */
        hell_release_base(0);
        handover_ok = !en[0].hunting && hell_base_hunter == HELL_NO_HUNTER &&
                      hell_claim_base(1) && en[1].hunting;
        /* Steel plates are unbreakable: the enemy planner must not route
         * through them, bricks stay passable, and only a level 3 player
         * may plan through steel. */
        {
            int ok = 1, x, y;
            unsigned int len = 0, cost = 0;
            load_stage(1);
            hell_mode = 1;
            for (y = 0; y < 26; ++y)
                for (x = 0; x < 26; ++x)
                    set_tile(x, y, 0x00);
            for (y = 0; y < 26; ++y) set_tile(13, y, 0x10);
            memset(en, 0, sizeof(en));
            en[0].used = 1;
            en[0].x = (PF_X + 8 * 8) << 2;
            en[0].y = (PF_Y + 10 * 8) << 2;
            if (enemy_path_plan(0, 18, 10)) ok = 0;   /* steel wall */
            for (y = 0; y < 26; ++y) set_tile(13, y, 0x0F);
            if (!enemy_path_plan(0, 18, 10)) ok = 0;  /* bricks dig */
            for (y = 0; y < 26; ++y) set_tile(13, y, 0x10);
            players[0].used = 1;
            players[0].x = (PF_X + 8 * 8) << 2;
            players[0].y = (PF_Y + 10 * 8) << 2;
            level = 0;
            if (demo_pathfind(0, 18, 10, astar_path, &len, &cost))
                ok = 0;                                        /* level 0 */
            level = 3;
            if (!demo_pathfind(0, 18, 10, astar_path, &len, &cost))
                ok = 0;                                        /* level 3 */
            level = 0;
            hell_steel_ok = ok;
            fprintf(log, "hell steel=%d\n", ok);
        }
        /* A tank that is still appearing ignores the other tanks; the
         * collision rules start again once it stands on its own. */
        {
            int ok = 1;
            load_stage(1);
            memset(en, 0, sizeof(en));
            memset(players, 0, sizeof(players));
            players[0].used = 1; players[0].respawn = 0; players[0].star = 0;
            players[0].solid = 1;
            players[0].x = (PF_X + 8 * 8) << 2;
            players[0].y = (PF_Y + 10 * 8) << 2;
            players[0].shield = 0;
            en[0].used = 1;
            en[0].star = 30;              /* still appearing */
            en[0].solid = 0;
            en[0].x = players[0].x + 32;  /* right next to the player */
            en[0].y = players[0].y;
            en[0].ai_t = 1000; en[0].fire_cd = 1000;
            enemy_update(0);
            if (en[0].solid) ok = 0;       /* a ghost while it overlaps */
            if (!players[0].solid) ok = 0;  /* the player stays solid */
            /* the spawn is over and it still overlaps: keep it a ghost */
            en[0].star = 0;
            en[0].x = players[0].x + 32;
            en[0].y = players[0].y;
            en[0].ai_t = 1000;
            enemy_update(0);
            if (en[0].solid) ok = 0;
            /* now it stands on its own: the rules apply again */
            players[0].x = (PF_X + 2 * 8) << 2;
            en[0].x = (PF_X + 8 * 8) << 2;
            en[0].y = players[0].y;
            en[0].ai_t = 1000;
            enemy_update(0);
            if (!en[0].solid) ok = 0;
            hell_spawn_ok = ok;
            fprintf(log, "hell spawn solid=%d", ok);
        }
        /* Every fifth stage is a hell stage; the command line can force
         * the hell mode on any other stage. */
        {
            int ok = 1;
            hell_forced = 0;
            load_stage(4);
            if (hell_mode) ok = 0;
            load_stage(5);
            if (!hell_mode) ok = 0;
            load_stage(35);
            if (!hell_mode) ok = 0;
            hell_forced = 1;
            load_stage(7);
            if (!hell_mode) ok = 0;
            hell_forced = 0;
            hell_mode = 1;
            hell_stage_ok = ok;
            fprintf(log, "hell stages=%d", ok);
        }
        /* The hunter must walk around steel and water, never grind: with
         * a wall it cannot pass it still picks a free pixel. */
        {
            int ok = 1, x, y;
            load_stage(1);
            hell_mode = 1;
            for (y = 0; y < 26; ++y)
                for (x = 0; x < 26; ++x)
                    set_tile(x, y, 0x00);
            for (y = 0; y < 26; ++y) set_tile(14, y, 0x10);   /* steel */
            memset(en, 0, sizeof(en));
            en[0].used = 1; en[0].hunting = 1;
            en[0].x = (PF_X + 12 * 8) << 2;   /* hull stops at the wall */
            en[0].y = (PF_Y + 10 * 8) << 2;
            en[0].dir = 3;
            en[0].path_len = 0; en[0].path_dirty = 1; en[0].ai_t = 0;
            hell_hunter_drive(0);
            if (en[0].dir == 3 || !hunter_pixel_free(0, en[0].dir)) ok = 0;
            for (y = 0; y < 26; ++y) set_tile(14, y, 0x12);   /* water */
            en[0].dir = 3; en[0].path_len = 0; en[0].path_dirty = 1;
            en[0].ai_t = 0;
            hell_hunter_drive(0);
            if (en[0].dir == 3 || !hunter_pixel_free(0, en[0].dir)) ok = 0;
            hell_water_ok = ok;
            fprintf(log, "hell detour=%d\n", ok);
        }
        /* Hell mode: the enemies grab the items themselves. */
        {
            int ok = 1;
            load_stage(1);
            hell_mode = 1;
            memset(en, 0, sizeof(en));
            en[0].used = 1;
            en[0].x = 144 << 2;
            en[0].y = 80 << 2;
            /* helmet: the tank gets a shield and survives one hit */
            item.used = 1; item.type = 0; item.x = 144; item.y = 80;
            item_update();
            if (item.used || en[0].shield != 600) ok = 0;
            en[0].hp = 1;
            hit_enemy(0);
            if (!en[0].used || en[0].shield != 599) ok = 0;
            /* shovel: the whole base ring is torn out... */
            item.used = 1; item.type = 2; item.x = 144; item.y = 80;
            item_update();
            if (item.used || !shovel_enemy || shovel_t != 900) ok = 0;
            if (tile_at(base_ring[0][0], base_ring[0][1]) != 0x00) ok = 0;
            /* ...and the timeout restores the brick ring */
            shovel_t = 1;
            --shovel_t;
            if (shovel_t == 0) shovel_off();
            if (shovel_enemy || tile_at(base_ring[0][0], base_ring[0][1]) != 0x0F)
                ok = 0;
            /* clock: our tanks freeze */
            p_frozen_t = 0;
            item.used = 1; item.type = 1; item.x = 144; item.y = 80;
            item_update();
            if (p_frozen_t == 0) ok = 0;
            p_frozen_t = 0;
            /* grenade: both of our tanks explode on the spot */
            players[0].used = 1; players[0].respawn = 0; players[0].star = 0;
            players[1].used = 1; players[1].respawn = 0; players[1].star = 0;
            lives = 9;
            item.used = 1; item.type = 4; item.x = 144; item.y = 80;
            item_update();
            if (players[0].respawn == 0 || players[1].respawn == 0 ||
                lives != 7) ok = 0;
            /* tank: one more enemy joins the wave */
            {
                int before = spawn_left;
                item.used = 1; item.type = 5; item.x = 144; item.y = 80;
                item_update();
                if (spawn_left != before + 1) ok = 0;
            }
            hell_items_ok = ok;
            fprintf(log, "hell items=%d\n", ok);
        }
        all_ok = claim_ok && route_ok && drive_ok && fps_ok && replan_ok &&
                 walk_ok && gun_ok && assault_ok && handover_ok;
        fprintf(log, "hell mode claim=%d route=%d drive=%d fps=%d replan=%d "
                "walk=%d gun=%d assault=%d handover=%d ok=%d\n", claim_ok,
                route_ok, drive_ok, fps_ok, replan_ok, walk_ok, gun_ok,
                assault_ok, handover_ok, all_ok);
        hell_ok = all_ok;
        hell_mode = 0;
        hell_release_base(0);
        hell_release_base(1);
    }

    fclose(log);
    snd_done();
    kb_done();
    vid_done();
    data_free();
    return !(input_ok && editor_ok && brick_ok && tank_ok && flow_ok &&
             theme_once_ok && contra_loop_ok && jackal_ok && queue_ok && fx_ok &&
             item_ok && hitbox_ok && two_ok && single_ok && volume_ok &&
             demo_ok && motion_ok && terrain_ok && logic_clock_ok && intro_ok &&
             hell_ok && hell_items_ok && hell_steel_ok && hell_water_ok &&
             hell_spawn_ok && hell_stage_ok);
}
#endif