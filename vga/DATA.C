/* DATA.C - preload DATA.BIN into XMS; keep only CHR in conventional memory
 *
 * ===========================================================================
 * Memory limits that shape this file
 * ===========================================================================
 *  - A DOS segment addresses 64 KiB and the whole 48 KB data file plus the
 *    frame buffer and the map do not fit into one segment.  The stage data
 *    is therefore moved into XMS (extended memory) at startup and the
 *    8 KB CHR bank is copied back into a normal DOS block, which is the
 *    only part the renderer needs at full speed.
 *  - If XMS is missing the loader falls back to a conventional block, and
 *    if that fails too the stage simply cannot be played - the game says
 *    so instead of crashing.
 *  - All of this happens through raw INT 21h calls (AH=48h allocate,
 *    AH=49h free, AH=4Ah lock, AH=4Bh unlock).  stdio cannot be used
 *    here: its heap cannot serve its own buffers once the frame buffer is
 *    resident, which is a known fault of this Turbo C 3.0 install.
 *  - dos_alloc() returns a huge pointer so that a block may cross the
 *    64 KiB boundary; the renderer then copies it segment by segment.
 */
#include "bc.h"
#include <errno.h>

#define DATA_SIZE 48886UL
#define CHR_SIZE  8192U
#define XMS_KB    48U

static unsigned char chr_buf[CHR_SIZE];
static unsigned char far *fallback_buf = NULL;
static unsigned int xms_handle;
static int xms_mode;

typedef struct {
    unsigned long length;
    unsigned int src_handle;
    unsigned long src_offset;
    unsigned int dst_handle;
    unsigned long dst_offset;
} XmsMove;

static unsigned char huge *dos_alloc(unsigned long n)
{
    union REGS r;
    r.h.ah = 0x48;
    r.x.bx = (unsigned int)((n + 15UL) >> 4);
    int86(0x21, &r, &r);
    if (r.x.cflag) return NULL;
    return (unsigned char huge *)MK_FP(r.x.ax, 0);
}

static void dos_free(unsigned char far *p)
{
    union REGS r;
    struct SREGS s;
    if (p == NULL) return;
    segread(&s);
    s.es = FP_SEG(p);
    r.h.ah = 0x49;
    int86x(0x21, &r, &r, &s);
}

static unsigned long linear(void far *p)
{
    return ((unsigned long)FP_SEG(p) << 4) + (unsigned long)FP_OFF(p);
}

static int xms_installed(void)
{
    union REGS r;
    r.x.ax = 0x4300;
    int86(0x2F, &r, &r);
    return r.h.al == 0x80;
}

static unsigned int xms_alloc(unsigned int kb)
{
    union REGS r;
    r.x.ax = 0x4310;
    r.x.bx = kb;
    int86(0x2F, &r, &r);
    if (r.x.ax == 0) return 0;
    return r.x.dx;
}

static void xms_free(unsigned int handle)
{
    union REGS r;
    if (!handle) return;
    r.x.ax = 0x4312;
    r.x.dx = handle;
    int86(0x2F, &r, &r);
}

static int xms_move(unsigned long length, unsigned int src_handle,
                    unsigned long src_off, unsigned int dst_handle,
                    unsigned long dst_off)
{
    XmsMove m;
    union REGS r;
    struct SREGS s;

    m.length = length;
    m.src_handle = src_handle;
    m.src_offset = src_off;
    m.dst_handle = dst_handle;
    m.dst_offset = dst_off;
    r.x.ax = 0x4311;
    segread(&s);
    s.ds = FP_SEG(&m);
    r.x.si = FP_OFF(&m);
    int86x(0x2F, &r, &r, &s);
    return r.x.ax == 1;
}

/* Rendering only needs CHR.  Return a normalized conventional-memory pointer. */
unsigned char far *data_at(unsigned long off)
{
    if (off >= CHR_SIZE) return NULL;
    return (unsigned char far *)(chr_buf + (unsigned int)off);
}

/* Copy a resource from XMS (or the no-XMS fallback) without touching disk. */
int data_read(unsigned long off, void far *dst, unsigned int n)
{
    unsigned int i;
    if (off + (unsigned long)n > DATA_SIZE || dst == NULL) return 1;
    if (xms_mode) {
        return xms_move((unsigned long)n, xms_handle, off, 0,
                        linear(dst)) ? 0 : 1;
    }
    if (fallback_buf == NULL) return 1;
    for (i = 0; i < n; ++i)
        ((unsigned char far *)dst)[i] = fallback_buf[off + i];
    return 0;
}

int data_load(void)
{
    FILE *fp;
    size_t n;
    unsigned char huge *load_buf;

    /* Open first: Turbo C's fopen allocates its FILE/buffer through the C
     * heap.  Taking the 48 KB staging block first can fragment the last
     * conventional-memory arena and make fopen fail with ENOMEM. */
    fp = fopen("DATA.BIN", "rb");
    if (fp == NULL) {
        printf("cannot open DATA.BIN (errno=%d)\n", errno);
        return 2;
    }
    load_buf = dos_alloc(DATA_SIZE);
    if (load_buf == NULL) {
        fclose(fp);
        return 1;
    }
    n = fread(load_buf, 1, (size_t)DATA_SIZE, fp);
    fclose(fp);
    if (n != (size_t)DATA_SIZE) {
        printf("fread short n=%lu errno=%d\n", (unsigned long)n, errno);
        dos_free(load_buf);
        return 3;
    }

    if (xms_installed()) xms_handle = xms_alloc(XMS_KB);
    if (xms_handle && xms_move(DATA_SIZE, 0, linear(load_buf),
                               xms_handle, 0)) {
        xms_mode = 1;
        dos_free(load_buf);
    } else {
        if (xms_handle) xms_free(xms_handle);
        xms_handle = 0;
        xms_mode = 0;
        fallback_buf = load_buf;
    }

    return data_read(0, chr_buf, CHR_SIZE) ? 4 : 0;
}

void data_free(void)
{
    if (xms_mode) xms_free(xms_handle);
    if (fallback_buf != NULL) dos_free(fallback_buf);
    xms_handle = 0;
    xms_mode = 0;
    fallback_buf = NULL;
}
