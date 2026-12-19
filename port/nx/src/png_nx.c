/* The Switch's PNG reader for the texture packs: dhdr_png_size and dhdr_png_decode, the two
   dhd_render.h entry points the other platforms get from the Rust library (port/render,
   src/png_decode.rs) and the Switch's first version left out (finding 272, stubs_nx.c).
   Reads the bytes of one PNG file: every colour type and bit depth of the PNG specification,
   Adam7 interlacing, tRNS, 16-bit samples cut to their high byte, and the IDAT's deflate
   (RFC 1950) with the plain inflate below. The packs players download are all 8-bit RGBA
   without interlacing and without tRNS; the rest is here because dhd_render.h promises it.
   The inflate follows puff.c (zlib license); the rest is this port's own. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "dhd_render.h"

/* ---------------- inflate: the IDAT's zlib stream ---------------- */

#define MAXBITS 15

typedef struct {
    const uint8_t *src;        /* the deflate stream */
    size_t slen, spos;
    uint8_t *dst;              /* what it inflates to, whose size is known up front */
    size_t dlen, dpos;
    uint32_t bitbuf;
    unsigned bitcnt;
    int err;
} Inf;

static unsigned ibits(Inf *z, unsigned need)
{
    uint32_t v = z->bitbuf;
    while (z->bitcnt < need) {
        if (z->spos >= z->slen) { z->err = 1; return 0; }
        v |= (uint32_t)z->src[z->spos++] << z->bitcnt;
        z->bitcnt += 8;
    }
    z->bitbuf = v >> need;
    z->bitcnt -= need;
    return v & ((1u << need) - 1);
}

/* A Huffman code: count[len] how many codes have that length, symbol[] the symbols in order of
   code length and then of code value (puff.c's shape). */
static int idecode(Inf *z, const uint16_t *count, const uint16_t *symbol)
{
    unsigned code = 0, first = 0, index = 0;
    for (unsigned len = 1; len <= MAXBITS; len++) {
        code |= ibits(z, 1);
        if ((int)code - (int)count[len] < (int)first) return (int)symbol[index + code - first];
        index += count[len];
        /* the next length's codes live at twice the code space this length used, so first moves
           with the shift; leaving it at first + count[len] returns every code after the shortest
           group too low, which is what made the fixed and dynamic blocks decode wrong bytes. */
        first = (first + count[len]) << 1;
        code <<= 1;
    }
    z->err = 1;
    return -1;
}

/* The table from the code lengths; -1 when the code is over-subscribed. An incomplete code is
   kept as it is, like puff.c does: a real encoder may emit one (a stored-only block's empty
   distance tree, a tree of a single symbol), and idecode() reports a code that was left
   unassigned as an error only when the stream actually asks for one. */
static int ibuild(uint16_t *count, const uint8_t *lengths, int n, uint16_t *symbol)
{
    uint16_t offset[MAXBITS + 2];
    for (int i = 0; i <= MAXBITS + 1; i++) count[i] = 0;
    for (int i = 0; i < n; i++) count[lengths[i]]++;
    count[0] = 0;
    int left = 1;
    for (unsigned len = 1; len <= MAXBITS; len++) {
        left <<= 1;
        left -= count[len];
        if (left < 0) return -1;
    }
    offset[1] = 0;
    for (unsigned len = 1; len < MAXBITS; len++) offset[len + 1] = offset[len] + count[len];
    for (int i = 0; i < n; i++)
        if (lengths[i]) symbol[offset[lengths[i]]++] = (uint16_t)i;
    return 0;
}

static int istored(Inf *z)
{
    z->bitbuf = 0;
    z->bitcnt = 0;                       /* the bits left over in the last byte are dropped */
    if (z->spos + 4 > z->slen) { z->err = 1; return 1; }
    size_t len = (size_t)z->src[z->spos] | (size_t)z->src[z->spos + 1] << 8;
    unsigned nlen = (unsigned)z->src[z->spos + 2] | (unsigned)z->src[z->spos + 3] << 8;
    if (((unsigned)len ^ nlen) != 0xffffu) { z->err = 1; return 1; }   /* NLEN is the complement of LEN */
    z->spos += 4;
    if (z->spos + len > z->slen || z->dpos + len > z->dlen) { z->err = 1; return 1; }
    memcpy(z->dst + z->dpos, z->src + z->spos, len);
    z->spos += len;
    z->dpos += len;
    return 0;
}

static const uint16_t LEN_BASE[30] = { 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31,
                                       35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258, 258 };
static const uint8_t LEN_EXTRA[30] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2,
                                       3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0, 0 };
static const uint16_t DIST_BASE[30] = { 1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193,
                                        257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145,
                                        8193, 12289, 16385, 24577 };
static const uint8_t DIST_EXTRA[30] = { 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6,
                                        7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13 };

static int iblock_fixed(Inf *z)
{
    uint8_t lengths[288];
    uint16_t count[MAXBITS + 2], symbol[288];
    for (int i = 0; i < 144; i++) lengths[i] = 8;
    for (int i = 144; i < 256; i++) lengths[i] = 9;
    for (int i = 256; i < 280; i++) lengths[i] = 7;
    for (int i = 280; i < 288; i++) lengths[i] = 8;
    if (ibuild(count, lengths, 288, symbol)) { z->err = 1; return 1; }
    uint16_t lcount[MAXBITS + 2], lsymbol[288];
    memcpy(lcount, count, sizeof count);
    memcpy(lsymbol, symbol, sizeof symbol);
    uint8_t dlengths[30];
    uint16_t dcount[MAXBITS + 2], dsymbol[30];
    for (int i = 0; i < 30; i++) dlengths[i] = 5;
    if (ibuild(dcount, dlengths, 30, dsymbol)) { z->err = 1; return 1; }
    for (;;) {
        int sym = idecode(z, lcount, lsymbol);
        if (z->err) return 1;
        if (sym < 256) {
            if (z->dpos >= z->dlen) { z->err = 1; return 1; }
            z->dst[z->dpos++] = (uint8_t)sym;
        } else if (sym == 256) {
            return 0;
        } else {
            if (sym >= 286) { z->err = 1; return 1; }   /* 286 and 287 are never used */
            sym -= 257;
            size_t len = (size_t)LEN_BASE[sym] + ibits(z, LEN_EXTRA[sym]);
            int dsym = idecode(z, dcount, dsymbol);
            if (z->err) return 1;
            if (dsym > 29) { z->err = 1; return 1; }   /* 30 and 31 are reserved codes */
            size_t dist = (size_t)DIST_BASE[dsym] + ibits(z, DIST_EXTRA[dsym]);
            if (dist > z->dpos || z->dpos + len > z->dlen) { z->err = 1; return 1; }
            uint8_t *out = z->dst + z->dpos;
            const uint8_t *from = out - dist;
            for (size_t i = 0; i < len; i++) out[i] = from[i];   /* the copy may overlap */
            z->dpos += len;
        }
    }
}

static int iblock_dynamic(Inf *z)
{
    unsigned nlen = ibits(z, 5) + 257, ndist = ibits(z, 5) + 1, ncodelen = ibits(z, 4) + 4;
    if (nlen > 288 || ndist > 30) { z->err = 1; return 1; }
    static const uint8_t ORDER[19] = { 16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15 };
    uint8_t codelen[19];
    for (unsigned i = 0; i < 19; i++) codelen[i] = 0;
    /* only HCLEN of the nineteen are in the stream; reading all of them would take the bits the
       block's own code lengths live on, and every length after the first would come out short. */
    for (unsigned i = 0; i < ncodelen; i++) codelen[ORDER[i]] = (uint8_t)ibits(z, 3);
    uint16_t ccount[MAXBITS + 2], csymbol[19];
    if (ibuild(ccount, codelen, 19, csymbol)) { z->err = 1; return 1; }
    uint8_t lengths[288 + 30];
    unsigned i = 0;
    while (i < nlen + ndist) {
        int sym = idecode(z, ccount, csymbol);
        if (z->err) return 1;
        if (sym < 16) {
            lengths[i++] = (uint8_t)sym;
        } else {
            unsigned rep, value;
            if (sym == 16) {
                if (!i) { z->err = 1; return 1; }
                rep = 3 + ibits(z, 2);
                value = lengths[i - 1];
            } else if (sym == 17) {
                rep = 3 + ibits(z, 3);
                value = 0;
            } else {
                rep = 11 + ibits(z, 7);
                value = 0;
            }
            if (i + rep > nlen + ndist) { z->err = 1; return 1; }
            while (rep--) lengths[i++] = (uint8_t)value;
        }
    }
    uint16_t lcount[MAXBITS + 2], lsymbol[288];
    if (ibuild(lcount, lengths, (int)nlen, lsymbol)) { z->err = 1; return 1; }
    uint16_t dcount[MAXBITS + 2], dsymbol[30];
    if (ibuild(dcount, lengths + nlen, (int)ndist, dsymbol)) { z->err = 1; return 1; }
    for (;;) {
        int sym = idecode(z, lcount, lsymbol);
        if (z->err) return 1;
        if (sym < 256) {
            if (z->dpos >= z->dlen) { z->err = 1; return 1; }
            z->dst[z->dpos++] = (uint8_t)sym;
        } else if (sym == 256) {
            return 0;
        } else {
            if (sym > 285) { z->err = 1; return 1; }   /* 286 and 287 are reserved codes */
            sym -= 257;
            size_t len = (size_t)LEN_BASE[sym] + ibits(z, LEN_EXTRA[sym]);
            int dsym = idecode(z, dcount, dsymbol);
            if (z->err) return 1;
            if (dsym > 29) { z->err = 1; return 1; }   /* 30 and 31 are reserved codes */
            size_t dist = (size_t)DIST_BASE[dsym] + ibits(z, DIST_EXTRA[dsym]);
            if (dist > z->dpos || z->dpos + len > z->dlen) { z->err = 1; return 1; }
            uint8_t *out = z->dst + z->dpos;
            const uint8_t *from = out - dist;
            for (size_t k = 0; k < len; k++) out[k] = from[k];
            z->dpos += len;
        }
    }
}

/* The whole stream: the zlib header, the blocks, the Adler-32 at the end. 0 ok. */
static int inflate_zlib(const uint8_t *src, size_t slen, uint8_t *dst, size_t dlen)
{
    /* src, slen, spos, dst, dlen, dpos, bitbuf, bitcnt, err: the stream's length is what ibits()
       reads to, so it goes here and not a zero. */
    Inf z = { src, slen, 0, dst, dlen, 0, 0, 0, 0 };
    if (slen < 6) return 1;
    /* CMF/FLG: the method is deflate, the window is at most 32 KiB, the fcheck balances, and no
       preset dictionary, which a zlib stream for PNG's IDAT never uses. */
    if ((src[0] & 0x0f) != 8 || (src[0] >> 4) > 7 || (src[1] & 0x20) ||
        ((uint16_t)src[0] << 8 | src[1]) % 31)
        return 1;
    z.spos = 2;
    for (;;) {
        unsigned last = ibits(&z, 1), type = ibits(&z, 2);
        if (z.err) return 1;
        int bad = type == 0 ? istored(&z) : type == 1 ? iblock_fixed(&z)
                  : type == 2 ? iblock_dynamic(&z) : (z.err = 1, 1);
        if (bad) return 1;
        if (last) break;
    }
    return z.dpos == dlen ? 0 : 1;
}

/* ---------------- the PNG itself ---------------- */

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static uint16_t be16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] << 8 | p[1]); }

/* Walks the chunks: cb(type, at, length) over every chunk's data, stops when cb says so.
   Returns 0 when the file's shape is right (the signature, IHDR first, every chunk inside). */
typedef int (*ChunkCB)(const char *type, const uint8_t *at, size_t length, void *ctx);
static int png_chunks(const uint8_t *data, size_t size, ChunkCB cb, void *ctx)
{
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n' };
    if (size < 8 || memcmp(data, sig, 8)) return 0;
    size_t pos = 8;
    int first = 1;
    while (pos + 8 <= size) {
        size_t len = be32(data + pos);
        const char *type = (const char *)data + pos + 4;
        if (pos + 12 + len > size) return 0;
        if (first && memcmp(type, "IHDR", 4)) return 0;
        first = 0;
        if (cb(type, data + pos + 8, len, ctx)) return 1;   /* cb says: done, the shape is right */
        pos += 12 + len;
    }
    return !first;
}

/* cb stops the walk once IHDR is read */
static int size_cb(const char *type, const uint8_t *at, size_t length, void *ctx)
{
    (void)length;
    if (memcmp(type, "IHDR", 4)) return 0;
    if (length != 13) return 0;
    uint32_t *wh = (uint32_t *)ctx;
    wh[0] = be32(at);
    wh[1] = be32(at + 4);
    return 1;
}

int dhdr_png_size(const uint8_t *data, size_t size, uint32_t *w, uint32_t *h)
{
    uint32_t wh[2] = { 0, 0 };
    if (!png_chunks(data, size, size_cb, wh) || !wh[0] || !wh[1]) {
        fprintf(stderr, "png: not a PNG file (%zu bytes)\n", size);
        return 0;
    }
    *w = wh[0];
    *h = wh[1];
    return 1;
}

/* What the chunks collect: the header, the palette, tRNS, and the IDAT's total size. */
typedef struct {
    uint32_t w, h;
    unsigned depth, ctype, interlace;
    uint8_t *idat;
    size_t idat_len, idat_at;
    uint8_t palette[256 * 3];
    unsigned colors;
    uint8_t trns[256];
    unsigned trns_len;
    int trns_present;
    uint8_t trns_gray[6];
    int saw_ihdr, saw_end;
} Png;

static int collect_cb(const char *type, const uint8_t *at, size_t length, void *vctx)
{
    Png *p = (Png *)vctx;
    if (!memcmp(type, "IHDR", 4) && length == 13) {
        p->w = be32(at);
        p->h = be32(at + 4);
        p->depth = at[8];
        p->ctype = at[9];
        p->interlace = at[12];
        p->saw_ihdr = 1;
    } else if (!memcmp(type, "PLTE", 4)) {
        p->colors = (unsigned)(length / 3);
        if (p->colors > 256) p->colors = 256;
        memcpy(p->palette, at, (size_t)p->colors * 3);
    } else if (!memcmp(type, "tRNS", 4)) {
        p->trns_present = 1;
        if (p->ctype == 3) {
            p->trns_len = (unsigned)(length > 256 ? 256 : length);
            memcpy(p->trns, at, p->trns_len);
        } else if (length <= 6) {
            memcpy(p->trns_gray, at, length);
            p->trns_len = (unsigned)length;
        }
    } else if (!memcmp(type, "IDAT", 4)) {
        p->idat_len += length;
        if (p->idat) {
            memcpy(p->idat + p->idat_at, at, length);
            p->idat_at += length;
        }
    } else if (!memcmp(type, "IEND", 4)) {
        p->saw_end = 1;
        return 1;
    }
    return 0;
}

/* The scanline's bits: the samples of one row, MSB first (PNG's order). */
typedef struct {
    const uint8_t *row;
    size_t pos, bits;
} Bits;

static unsigned sample_get(Bits *b, unsigned depth)
{
    unsigned v = 0;
    for (unsigned i = 0; i < depth; i++) {
        v = v << 1 | (uint32_t)((b->row[b->pos >> 3] >> (7 - (b->pos & 7))) & 1);
        b->pos++;
    }
    return v;
}

/* A sample to 8 bits: 16-bit keeps its high byte, 1, 2 and 4-bit scale to the full range. */
static unsigned to8(unsigned v, unsigned depth)
{
    if (depth == 8) return v;
    if (depth == 16) return v >> 8;
    return v * 255u / ((1u << depth) - 1);
}

static int paeth(int a, int b, int c)
{
    int p = a + b - c, pa = abs(p - a), pb = abs(p - b), pc = abs(p - c);
    return pa <= pb && pa <= pc ? a : pb <= pc ? b : c;
}

/* One pass of the picture (the whole picture when it is not interlaced): the scanlines of a
   pw x ph image, unfilters them, and writes every pixel to rgba at x0 + x * xs, y0 + y * ys.
   The scanlines are read from *rawpp, which moves past them for the next pass to read. A pixel
   with no alpha of its own (grey, RGB or a palette with no tRNS) takes the caller's opaque. */
static int decode_pass(const uint8_t **rawpp, Png *p, uint32_t pw, uint32_t ph,
                       uint32_t x0, uint32_t xs, uint32_t y0, uint32_t ys, uint8_t *rgba,
                       uint8_t opaque)
{
    const uint8_t *raw = *rawpp;
    unsigned channels = p->ctype == 0 ? 1 : p->ctype == 2 ? 3 : p->ctype == 3 ? 1 : p->ctype == 4 ? 2 : p->ctype == 6 ? 4 : 0;
    unsigned bits = channels * p->depth;
    size_t stride = ((size_t)pw * bits + 7) / 8;
    unsigned bpp = (bits + 7) / 8;
    if (bpp < 1) bpp = 1;
    uint8_t *cur = malloc(stride), *prev = malloc(stride);
    if (!cur || !prev) { free(cur); free(prev); return 1; }
    memset(prev, 0, stride);
    /* tRNS for a grey, RGB or palette image: the colour that becomes transparent. */
    unsigned trns_a = 0, trns_b = 0, trns_c = 0;
    int trns_match = p->trns_present && p->ctype != 4 && p->ctype != 6;
    if (trns_match && p->ctype != 3 && p->trns_len >= 2) {
        trns_a = be16(p->trns_gray);
        if (p->ctype == 2 && p->trns_len >= 6) {
            trns_b = be16(p->trns_gray + 2);
            trns_c = be16(p->trns_gray + 4);
        }
    }
    for (uint32_t y = 0; y < ph; y++) {
        unsigned filter = *raw++;
        if (filter > 4) { free(cur); free(prev); return 1; }
        for (size_t i = 0; i < stride; i++) {
            int left = i >= (size_t)bpp ? cur[i - bpp] : 0, up = prev[i];
            switch (filter) {
            case 0: cur[i] = raw[i]; break;
            case 1: cur[i] = (uint8_t)(raw[i] + left); break;
            case 2: cur[i] = (uint8_t)(raw[i] + up); break;
            case 3: cur[i] = (uint8_t)(raw[i] + ((left + up) >> 1)); break;
            default: cur[i] = (uint8_t)(raw[i] + paeth(left, up, (i >= (size_t)bpp ? prev[i - bpp] : 0))); break;
            }
        }
        raw += stride;
        Bits b = { cur, 0, 0 };
        uint32_t oy = y0 + y * ys;
        for (uint32_t x = 0; x < pw; x++) {
            uint8_t *out = rgba + ((size_t)oy * p->w + x0 + x * xs) * 4;
            switch (p->ctype) {
            case 0: {
                unsigned v = sample_get(&b, p->depth);
                unsigned g = to8(v, p->depth);
                out[0] = out[1] = out[2] = (uint8_t)g;
                out[3] = (uint8_t)(trns_match ? (v == trns_a ? 0 : 0xff) : opaque);
                break;
            }
            case 2: {
                unsigned r = sample_get(&b, p->depth), g = sample_get(&b, p->depth), bl = sample_get(&b, p->depth);
                out[0] = (uint8_t)to8(r, p->depth);
                out[1] = (uint8_t)to8(g, p->depth);
                out[2] = (uint8_t)to8(bl, p->depth);
                out[3] = (uint8_t)(trns_match ? (r == trns_a && g == trns_b && bl == trns_c ? 0 : 0xff) : opaque);
                break;
            }
            case 3: {
                unsigned idx = sample_get(&b, p->depth);
                if (idx >= p->colors) { free(cur); free(prev); return 1; }
                out[0] = p->palette[idx * 3];
                out[1] = p->palette[idx * 3 + 1];
                out[2] = p->palette[idx * 3 + 2];
                out[3] = p->trns_present
                             ? (idx < p->trns_len ? p->trns[idx] : 0xff)
                             : opaque;
                break;
            }
            case 4: {
                unsigned g = sample_get(&b, p->depth), al = sample_get(&b, p->depth);
                out[0] = out[1] = out[2] = (uint8_t)to8(g, p->depth);
                out[3] = (uint8_t)to8(al, p->depth);
                break;
            }
            default: {
                out[0] = (uint8_t)to8(sample_get(&b, p->depth), p->depth);
                out[1] = (uint8_t)to8(sample_get(&b, p->depth), p->depth);
                out[2] = (uint8_t)to8(sample_get(&b, p->depth), p->depth);
                out[3] = (uint8_t)to8(sample_get(&b, p->depth), p->depth);
                break;
            }
            }
        }
        memcpy(prev, cur, stride);
    }
    free(cur);
    free(prev);
    *rawpp = raw;                            /* the next pass reads what comes right after these rows */
    return 0;
}

/* dhd_render.h: the PNG in data (size bytes) to rgba, w * h * 4, RGBA8 rows, alpha 0..255 with
   opaque for the pixels that have none. The caller read the file and sized rgba from
   dhdr_png_size; here the same header is read again, so the picture is checked against it. */
int dhdr_png_decode(const uint8_t *data, size_t size, uint8_t *rgba, uint32_t w, uint32_t h, uint32_t opaque)
{
    Png p;
    memset(&p, 0, sizeof p);
    png_chunks(data, size, collect_cb, &p);   /* a first walk: what the header says, the IDAT's total size */
    if (!p.saw_ihdr || !p.idat_len) goto bad_shape;
    size_t need = p.idat_len;
    uint8_t *buf = malloc(need);              /* the IDAT's bytes, its pieces put back in one buffer */
    if (!buf) return 0;
    memset(&p, 0, sizeof p);                  /* a second walk: the same walk, now filling that buffer */
    p.idat = buf;
    png_chunks(data, size, collect_cb, &p);
    if (!p.saw_ihdr || p.w != w || p.h != h || p.idat_at != need) goto bad_shape;

    unsigned channels = p.ctype == 0 ? 1 : p.ctype == 2 ? 3 : p.ctype == 3 ? 1 : p.ctype == 4 ? 2 : p.ctype == 6 ? 4 : 0;
    if (!channels) goto bad_shape;                       /* 1 is a reserved value, 5 and 7 do not exist */
    if (p.depth != 1 && p.depth != 2 && p.depth != 4 && p.depth != 8 && p.depth != 16)
        goto bad_shape;
    /* The bit depths the the specification allows for each colour type: RGB 8 and 16 only, palette
       1, 2, 4 and 8, grey+alpha and RGBA 8 and 16 only. */
    if ((p.ctype == 2 || p.ctype == 4 || p.ctype == 6) && p.depth < 8) goto bad_shape;
    if (p.ctype == 3 && p.depth > 8) goto bad_shape;
    if (p.ctype == 3 && !p.colors) goto bad_shape;      /* a palette image without a PLTE chunk */
    unsigned bits = channels * p.depth;
    /* The raw scanlines' size: every pass of Adam7 has its own, and each row carries a filter byte. */
    /* The seven passes' windows, exactly as the PNG specification's Table 8.2 gives them. */
    static const uint32_t X0[7] = { 0, 4, 0, 2, 0, 1, 0 }, XS[7] = { 8, 8, 4, 4, 2, 2, 1 };
    static const uint32_t Y0[7] = { 0, 0, 4, 0, 2, 0, 1 }, YS[7] = { 8, 8, 8, 4, 4, 2, 2 };
    int passes = p.interlace == 1 ? 7 : p.interlace == 0 ? 1 : 0;
    if (!passes) goto bad_shape;
    size_t rawlen = 0;
    for (int pass = 0; pass < passes; pass++) {
        uint32_t x0 = p.interlace == 1 ? X0[pass] : 0, xs = p.interlace == 1 ? XS[pass] : 1;
        uint32_t y0 = p.interlace == 1 ? Y0[pass] : 0, ys = p.interlace == 1 ? YS[pass] : 1;
        if (w <= x0 || h <= y0) continue;
        size_t pw = (w - x0 + xs - 1) / xs, ph = (h - y0 + ys - 1) / ys;
        rawlen += ph * (1 + (pw * bits + 7) / 8);
    }
    if (!rawlen) goto bad_shape;
    uint8_t *raw = malloc(rawlen);
    if (!raw) { free(p.idat); return 0; }
    if (inflate_zlib(p.idat, p.idat_len, raw, rawlen)) {
        fprintf(stderr, "png: the IDAT's deflate failed (%u x %u, depth %u, type %u)\n", w, h, p.depth, p.ctype);
        free(raw);
        free(p.idat);
        return 0;
    }
    free(p.idat);
    /* The whole picture starts opaque: the alpha the caller asked for, then every pixel's own. */
    for (size_t i = 0; i < (size_t)w * h; i++) rgba[i * 4 + 3] = (uint8_t)opaque;
    {
        int bad = 0;
        const uint8_t *at = raw;             /* every pass reads on where the previous one ended */
        for (int pass = 0; pass < passes && !bad; pass++) {
            uint32_t x0 = p.interlace == 1 ? X0[pass] : 0, xs = p.interlace == 1 ? XS[pass] : 1;
            uint32_t y0 = p.interlace == 1 ? Y0[pass] : 0, ys = p.interlace == 1 ? YS[pass] : 1;
            if (w <= x0 || h <= y0) continue;
            uint32_t pw = (uint32_t)((w - x0 + xs - 1) / xs), ph = (uint32_t)((h - y0 + ys - 1) / ys);
            if (decode_pass(&at, &p, pw, ph, x0, xs, y0, ys, rgba, (uint8_t)opaque)) bad = 1;
        }
        free(raw);
        if (bad) {
            fprintf(stderr, "png: decoding %u x %u failed (depth %u, type %u, interlace %u)\n",
                    w, h, p.depth, p.ctype, p.interlace);
            return 0;
        }
    }
    return 1;

bad_shape:
    fprintf(stderr, "png: not a picture I can read (%u x %u, depth %u, type %u, interlace %u)\n",
            p.w, p.h, p.depth, p.ctype, p.interlace);
    free(p.idat);
    return 0;
}
