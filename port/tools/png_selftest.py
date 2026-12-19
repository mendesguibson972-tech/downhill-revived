"""The Switch's PNG reader (port/nx/src/png_nx.c) checked against the PNG specification: every
colour type and bit depth, both interlacings, tRNS, all five filters, and the IDAT's deflate in
its three block kinds (dynamic, fixed and stored). Each case is compared with the C and with a
reference written here: zlib does the inflate, this file does the unfilters and the samples, and
the two agree before the C is asked.

    python port/tools/png_selftest.py      (CC names a C compiler; cc is the default)

The expected RGBA follows what port/render/src/png_decode.rs does on the other platforms: 16-bit
samples cut to their high byte, grey and palette expanded, tRNS made alpha, and the caller's
opaque for the pixels that have no alpha of their own. tRNS for grey and RGB is only checked at
16-bit depth, where the chunk's value is the sample value: for lower depths the specification
and the loaders disagree on whether it is scaled, and the packs have no such files.

The C is built with ASan and UBSan when the compiler takes them, so an overrun in the unfilter
or the sample reader fails here rather than on the console."""
import os, subprocess, struct, sys, tempfile, zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CC = os.environ.get('CC') or 'cc'

# the colour types and the bit depths the specification allows for each
COMBOS = [(0, d) for d in (1, 2, 4, 8, 16)] + [(2, d) for d in (8, 16)] + \
         [(3, d) for d in (1, 2, 4, 8)] + [(4, d) for d in (8, 16)] + [(6, d) for d in (8, 16)]
CHANNELS = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}
# Adam7: where each pass starts and how far it steps (x offset, x step, y offset, y step)
PASSES = ((0, 8, 0, 8), (4, 8, 0, 8), (0, 4, 4, 8), (2, 4, 0, 4), (0, 2, 2, 4), (1, 2, 0, 2), (0, 1, 1, 2))

HARNESS = r'''
/* reads one PNG, asks dhdr_png_size for its size, decodes it, writes the RGBA out.
   3 the header is no PNG, 4 the decode failed, 2 or 5 the files. Both buffers are freed, so ASan's
   leak check reports the decoder's own leaks and not this file's. */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "dhd_render.h"

int main(int argc, char **argv)
{
    if (argc < 4) return 2;
    FILE *f = fopen(argv[1], "rb");
    if (!f) return 2;
    if (fseek(f, 0, SEEK_END) != 0) return 2;
    long n = ftell(f);
    if (n < 0 || fseek(f, 0, SEEK_SET) != 0) return 2;
    uint8_t *bytes = malloc((size_t)(n ? n : 1));
    if (!bytes || fread(bytes, 1, (size_t)n, f) != (size_t)n) return 2;
    fclose(f);
    uint32_t w = 0, h = 0;
    if (!dhdr_png_size(bytes, (size_t)n, &w, &h)) { free(bytes); return 3; }
    uint8_t *rgba = malloc((size_t)w * h * 4);
    if (!rgba) { free(bytes); return 2; }
    int ok = dhdr_png_decode(bytes, (size_t)n, rgba, w, h, (uint32_t)atoi(argv[3]));
    free(bytes);                            /* the decode is over, the buffer is not needed again */
    if (!ok) { free(rgba); return 4; }
    FILE *o = fopen(argv[2], "wb");
    if (!o) { free(rgba); return 5; }
    size_t left = (size_t)w * h * 4;
    int bad = fwrite(rgba, 1, left, o) != left;
    fclose(o);
    free(rgba);
    return bad ? 5 : 0;
}
'''


def chunk(tag, data):
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)


def png_bytes(w, h, depth, ctype, interlace, idat, plte=None, trns=None, piece=0, extra=None):
    out = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, depth, ctype, 0, 0, interlace))
    if extra:
        out += chunk(extra, b'\x01' * 4)          # an unknown chunk between IHDR and PLTE
    if plte is not None:
        out += chunk(b'PLTE', plte)
    if trns is not None:
        out += chunk(b'tRNS', trns)
    if piece:
        out += b''.join(chunk(b'IDAT', idat[i:i + piece]) for i in range(0, max(len(idat), 1), piece))
    else:
        out += chunk(b'IDAT', idat)
    return out + chunk(b'IEND', b'')


class Bits:
    """deflate's packing: the spec fills each byte from its low bit up."""
    def __init__(self):
        self.buf, self.acc, self.n = bytearray(), 0, 0

    def put(self, value, length):                 # plain bits, low bit first
        for i in range(length):
            self._bit((value >> i) & 1)

    def symbol(self, value, length):              # a Huffman code, high bit first
        for i in range(length - 1, -1, -1):
            self._bit((value >> i) & 1)

    def _bit(self, b):
        self.acc |= b << self.n
        self.n += 1
        if self.n == 8:
            self.buf.append(self.acc)
            self.acc, self.n = 0, 0

    def done(self):
        while self.n:
            self._bit(0)
        return bytes(self.buf)


def fixed_symbol(v):
    """the fixed literal/length tree's codes (RFC 1951, 3.2.5): 0..143 get 00110000..1011111,
       144..255 110010000..111111111, 256..279 0000000..0010110, 280..287 11000000..11000111.
       A Huffman code is written from its high bit down, which is why symbol() reverses."""
    if v <= 143:
        return 0x30 + v, 8
    if v <= 255:
        return 0x190 + v - 144, 9
    if v <= 279:
        return v - 256, 7
    return 0xC0 + v - 280, 8


def fixed_deflate(data):
    """one fixed-Huffman block: literals, and for each run of four or more of the same byte one
    literal and then distance-1 matches for the rest. Distance 1 repeats the last byte written,
    which after the run's own literal is the run's byte, and a long match at distance 1 copies
    into itself, which is exactly the overlapping case inflate must get right. The length codes
    257 to 263 say 3 to 10 with no extra bits, so the rest of the run is cut into pieces that
    fit them; a piece of 11 to 13 would leave 1 or 2 behind, which no length code says, so it
    takes 8 to 10 and then 3 instead."""
    z = Bits()
    z.put(1, 1)                                   # BFINAL
    z.put(1, 2)                                   # BTYPE 01, the fixed trees
    i = 0
    while i < len(data):
        run = 1
        while i + run < len(data) and data[i + run] == data[i]:
            run += 1
        if run >= 4:
            code, length = fixed_symbol(data[i])
            z.symbol(code, length)                # the run's first byte, so distance 1 has a source
            left, i = run - 1, i + 1
            while left:
                take = min(left, 10)
                if 0 < left - take < 3:
                    take = left - 3               # left is 11 to 13, so take stays in 8 to 10
                code, length = fixed_symbol(257 + take - 3)
                z.symbol(code, length)
                z.symbol(0, 5)                    # distance code 0: repeat the last byte
                left -= take
                i += take
        else:
            for _ in range(run):
                code, length = fixed_symbol(data[i])
                z.symbol(code, length)
                i += 1
    code, length = fixed_symbol(256)              # end of block
    z.symbol(code, length)
    return z.done()



def stored_deflate(data):
    assert len(data) <= 0xFFFF
    z = Bits()
    z.put(1, 1)
    z.put(0, 2)                                   # BTYPE 00, stored
    body = z.done()                               # and the skip to a byte boundary
    return body + struct.pack('<HH', len(data), len(data) ^ 0xFFFF) + data


def wrap(raw, plain):
    """a raw deflate block as an RFC 1950 stream: 78 01 is a valid header, 30721 = 31 * 991."""
    return b'\x78\x01' + raw + struct.pack('>I', zlib.adler32(plain) & 0xffffffff)


def deflate_for(filtered, how):
    if how == 'z':
        return zlib.compress(filtered, 6)
    if how == 'f':
        return wrap(fixed_deflate(filtered), filtered)
    return wrap(stored_deflate(filtered), filtered)


def pack_bits(samples, depth):
    out, acc, n = bytearray(), 0, 0
    for v in samples:
        for i in range(depth - 1, -1, -1):
            acc = acc << 1 | (v >> i) & 1
            n += 1
            if n == 8:
                out.append(acc)
                acc, n = 0, 0
    if n:
        out.append(acc << (8 - n))                # the row's padding bits are zero
    return bytes(out)


def filter_rows(rows, depth, channels, filt):
    """rows: one pass's sample values, row by row. Returns the filtered bytes and the next filter
       number, so the following pass keeps taking all five in turn."""
    bpp = max(1, (depth * channels + 7) // 8)
    out, prev = bytearray(), b''
    for row in rows:
        line = pack_bits(row, depth)
        ft = filt % 5
        filt += 1
        cur = bytearray(len(line))
        for i, b in enumerate(line):
            # the spec's filters are defined on the *unfiltered* bytes: the left byte is this
            # row's own sample, not what was written out, and the row above is its samples too
            a = line[i - bpp] if i >= bpp else 0
            up = prev[i] if prev else 0
            if ft == 1:
                p = a
            elif ft == 2:
                p = up
            elif ft == 3:
                p = (a + up) >> 1
            elif ft == 4:
                c = prev[i - bpp] if prev and i >= bpp else 0
                q = a + up - c
                pa, pb, pc = abs(q - a), abs(q - up), abs(q - c)
                p = a if pa <= pb and pa <= pc else (up if pb <= pc else c)
            else:
                p = 0
            cur[i] = (b - p) & 0xff
        out.append(ft)
        out += cur
        prev = line
    return bytes(out), filt


def unfilter(data, at, width_bytes, bpp, height):
    """this file's own unfilters, independent of the C's: the scanlines of one pass, without
       their filter bytes, and where the next pass begins."""
    out, prev = bytearray(), bytes(width_bytes)
    for _ in range(height):
        ft = data[at]
        at += 1
        line = bytearray(data[at:at + width_bytes])
        at += width_bytes
        if ft == 1:
            for i in range(bpp, width_bytes):
                line[i] = (line[i] + line[i - bpp]) & 0xff
        elif ft == 2:
            for i in range(width_bytes):
                line[i] = (line[i] + prev[i]) & 0xff
        elif ft == 3:
            for i in range(width_bytes):
                a = line[i - bpp] if i >= bpp else 0
                line[i] = (line[i] + ((a + prev[i]) >> 1)) & 0xff
        elif ft == 4:
            for i in range(width_bytes):
                a = line[i - bpp] if i >= bpp else 0
                up = prev[i]
                c = prev[i - bpp] if i >= bpp else 0
                q = a + up - c
                pa, pb, pc = abs(q - a), abs(q - up), abs(q - c)
                pr = a if pa <= pb and pa <= pc else (up if pb <= pc else c)
                line[i] = (line[i] + pr) & 0xff
        elif ft > 4:
            raise ValueError('filter type %d' % ft)
        out += line
        prev = bytes(line)
    return bytes(out), at


def unpack_row(line, depth, count):
    vals, pos = [], 0
    for _ in range(count):
        v = 0
        for _ in range(depth):
            v = v << 1 | (line[pos >> 3] >> (7 - (pos & 7))) & 1
            pos += 1
        vals.append(v)
    return vals


def to8(v, depth):
    if depth == 8:
        return v
    if depth == 16:
        return v >> 8                             # libpng's png_set_strip_16
    return v * 255 // ((1 << depth) - 1)          # 1, 2 and 4-bit scale to the full range


def expand_pixel(s, ctype, depth, palette, trns, opaque):
    """the samples of one pixel to RGBA8: what both the C and the reference here must produce.
       trns is the tRNS chunk's bytes, or None: for a palette it is one byte per entry, for grey
       and RGB the sample values that become transparent."""
    if ctype == 0:
        g = to8(s[0], depth)
        rgb, alpha = (g, g, g), opaque
        if trns is not None:
            alpha = 0 if s[0] == struct.unpack('>H', trns[0:2])[0] else 255
    elif ctype == 2:
        rgb = tuple(to8(v, depth) for v in s)
        alpha = opaque
        if trns is not None:
            want = struct.unpack('>HHH', trns[0:6])
            alpha = 0 if s == want else 255
    elif ctype == 3:
        rgb = tuple(palette[s[0] * 3:s[0] * 3 + 3])
        if trns is None:
            alpha = opaque
        else:
            alpha = trns[s[0]] if s[0] < len(trns) else 255
    elif ctype == 4:
        rgb = (to8(s[0], depth),) * 3
        alpha = to8(s[1], depth)
    else:
        rgb = tuple(to8(v, depth) for v in s)
        alpha = rgb[3]
    return rgb[0], rgb[1], rgb[2], alpha


def expected_rgba(grid, w, h, ctype, depth, palette, trns, opaque):
    out = bytearray(w * h * 4)
    for y in range(h):
        for x in range(w):
            i = (y * w + x) * 4
            out[i:i + 4] = bytes(expand_pixel(grid[y][x], ctype, depth, palette, trns, opaque))
    return bytes(out)


def reference_decode(data, opaque=0x80):
    """the PNG back to RGBA with zlib and this file's own unfilters: the fixture's own bytes,
       read the way the specification says, so a wrong pack or filter shows up before the C runs.
       opaque is what the C harness will pass, and the reference must agree with it."""
    assert data[:8] == b'\x89PNG\r\n\x1a\n'
    ihdr = plte = trns = None
    idat, pos = bytearray(), 8
    while pos + 8 <= len(data):
        n = struct.unpack('>I', data[pos:pos + 4])[0]
        tag = data[pos + 4:pos + 8]
        body = data[pos + 8:pos + 8 + n]
        if tag == b'IHDR':
            ihdr = body
        elif tag == b'PLTE':
            plte = body
        elif tag == b'tRNS':
            trns = body
        elif tag == b'IDAT':
            idat += body
        elif tag == b'IEND':
            break
        pos += 12 + n
    w, h, depth, ctype, _comp, _meth, interlace = struct.unpack('>IIBBBBB', ihdr)
    raw = zlib.decompress(bytes(idat))
    channels = CHANNELS[ctype]
    grid = [[None] * w for _ in range(h)]
    at = 0
    for x0, xs, y0, ys in (PASSES if interlace else ((0, 1, 0, 1),)):
        pw, ph = (w - x0 + xs - 1) // xs, (h - y0 + ys - 1) // ys
        if pw <= 0 or ph <= 0:
            continue
        width_bytes = (pw * channels * depth + 7) // 8
        bpp = max(1, (channels * depth + 7) // 8)
        rows, at = unfilter(raw, at, width_bytes, bpp, ph)
        for y in range(ph):
            vals = unpack_row(rows[y * width_bytes:(y + 1) * width_bytes], depth, pw * channels)
            for x in range(pw):
                grid[y0 + y * ys][x0 + x * xs] = tuple(vals[x * channels:(x + 1) * channels])
    assert all(p is not None for row in grid for p in row), 'the passes left pixels out'
    out = bytearray(w * h * 4)
    for y in range(h):
        for x in range(w):
            i = (y * w + x) * 4
            out[i:i + 4] = bytes(expand_pixel(grid[y][x], ctype, depth, plte, trns, 0x80))
    return w, h, bytes(out)


class Rng:
    """splitmix64, so the cases are the same on every run."""
    def __init__(self, seed):
        self.state = seed & 0xFFFFFFFFFFFFFFFF

    def below(self, n):
        self.state = (self.state + 0x9E3779B97F4A7C15) & 0xFFFFFFFFFFFFFFFF
        z = self.state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & 0xFFFFFFFFFFFFFFFF
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
        return (z ^ (z >> 31)) % n


def make_grid(w, h, ctype, depth, rng, force=None):
    ch = CHANNELS[ctype]
    grid = []
    for _ in range(h):
        row = []
        for _ in range(w):
            if depth == 16:                       # the low byte differs from the high one
                hi = rng.below(256)
                px = tuple(hi << 8 | ((hi ^ 0x5A) & 0xFF) for _ in range(ch))
            else:
                px = tuple(rng.below(1 << depth) for _ in range(ch))
            row.append(px)
        grid.append(row)
    if force is not None:
        grid[0][0] = tuple(force)
    return grid


def build_case(ctype, depth, interlace, how, with_trns, seed):
    """one PNG and the RGBA it must decode to."""
    rng = Rng(0x123456789ABCDEF ^ (seed * 0x100000001B3))
    w, h = (17, 11) if interlace else (13, 7)
    if seed % 7 == 0:
        w, h = (1, 1) if seed % 14 == 0 else (8, 8)
    colors = 1 << depth if ctype == 3 else 0
    palette = bytes(((i * 254 // max(colors * 3 - 1, 1)) + (i % 3) * 7) % 256
                    for i in range(colors * 3)) if ctype == 3 else None
    trns_value = None
    if with_trns and ctype in (0, 2) and depth == 16:
        trns_value = (0x1234,) if ctype == 0 else (0x1234, 0x5678, 0x9ABC)
    force = list(trns_value) if trns_value else ([1] if with_trns and ctype == 3 and colors > 1 else None)
    grid = make_grid(w, h, ctype, depth, rng, force)
    trns = None
    if trns_value is not None:
        trns = b''.join(struct.pack('>H', v) for v in trns_value)
    elif with_trns and ctype == 3:
        trns = bytes((0, 128, 255))[:min(3, colors)]
    # the alpha the caller asks for where the file has none of its own, and 255 where it has one
    opaque = 255 if trns is not None or ctype in (4, 6) else 0x80
    want = expected_rgba(grid, w, h, ctype, depth, palette, trns, opaque)

    filtered = bytearray()
    filt = seed % 5
    for x0, xs, y0, ys in (PASSES if interlace else ((0, 1, 0, 1),)):
        pw, ph = (w - x0 + xs - 1) // xs, (h - y0 + ys - 1) // ys
        if pw <= 0 or ph <= 0:
            continue
        rows = [[v for px in (grid[y0 + y * ys][x0 + x * xs] for x in range(pw)) for v in px]
                for y in range(ph)]
        part, filt = filter_rows(rows, depth, CHANNELS[ctype], filt)
        filtered += part
    idat = deflate_for(bytes(filtered), how)
    assert zlib.decompress(idat) == bytes(filtered), 'the fixture is no valid deflate'
    piece = 60 if seed % 3 == 0 else 0
    extra = b'zxYx' if seed % 5 == 0 else None
    data = png_bytes(w, h, depth, ctype, interlace, idat, palette, trns, piece, extra)
    rw, rh, rrgba = reference_decode(data, opaque)
    assert (rw, rh, rrgba) == (w, h, want), 'the fixture does not say what it should'
    return data, want, w, h, opaque


def big_case():
    """a 128 x 128 RGBA with long runs, through zlib: back-references and a bigger window."""
    w = h = 128
    rows = []
    for y in range(h):
        row = []
        for x in range(w):
            if x % 17 < 3:
                row.append((y & 0xFF,) * 3 + (0x80,))
            else:
                row.append(((x * 3 + y) & 0xFF, (x ^ y) & 0xFF, (x * y) & 0xFF, (x * 5) & 0xFF))
        rows.append(row)
    filtered, _filt = filter_rows([[v for px in row for v in px] for row in rows], 8, 4, 0)
    data = png_bytes(w, h, 8, 6, 0, deflate_for(bytes(filtered), 'z'))
    want = b''.join(b''.join(bytes(px) for px in row) for row in rows)
    assert reference_decode(data) == (w, h, want), 'the fixture does not say what it should'
    return data, want


def bad_cases():
    """the files a decoder must refuse: no PNG, a short IDAT, filter 5, a broken NLEN, an
       interlace it does not have, and a palette image with no PLTE."""
    out = []
    good, _want = big_case()
    out.append(('not a PNG at all', b'PNG? \r\n\x1a\n' + good[8:], 3))
    # cut into the IDAT's data, so the chunk says more bytes than the file has; cutting the last
    # ten bytes only took IEND apart and left the IDAT whole.
    at = good.rindex(b'IDAT') - 4
    idat_len = struct.unpack('>I', good[at:at + 4])[0]
    out.append(('the IDAT cut short', good[:at + 4 + idat_len - 6], 4))

    data, _want, _w, _h, _op = build_case(6, 8, 0, 's', False, 3)
    # the stored block: 78 01, three bits padded to a byte, LEN and NLEN, then the scanlines.
    # a chunk is length-then-tag, so the IDAT's data starts four past the tag, not eight.
    head = data.index(b'IDAT') + 4
    first = head + 7
    out.append(('filter type 5', data[:first] + bytes([5]) + data[first + 1:], 4))
    out.append(('NLEN is not ~LEN', data[:head + 5] + bytes([data[head + 5] ^ 0xFF]) + data[head + 6:], 4))

    rows = [[(x, 255 - x, (x * 2) & 0xFF, 255) for x in range(2)] for _ in range(2)]
    raw, _ = filter_rows([[v for px in row for v in px] for row in rows], 8, 4, 0)
    out.append(('interlace 2', png_bytes(2, 2, 8, 6, 2, deflate_for(raw, 'z')), 4))
    pal = [[(x,) for x in range(4)] for _ in range(4)]
    raw, _ = filter_rows([[px[0] for px in row] for row in pal], 8, 1, 0)
    out.append(('a palette image with no PLTE', png_bytes(4, 4, 8, 3, 0, deflate_for(raw, 'z')), 4))
    return out


def build_tool():
    """the harness, with ASan and UBSan when the compiler takes them."""
    d = Path(tempfile.mkdtemp(prefix='png-selftest-'))
    src = d / 'harness.c'
    src.write_text(HARNESS, encoding='utf-8')
    exe = d / ('harness.exe' if os.name == 'nt' else 'harness')
    base = [CC, '-std=c11', '-O1', '-Wall', '-Wextra', '-I', str(ROOT / 'port/render/include'),
            str(ROOT / 'port/nx/src/png_nx.c'), str(src), '-o', str(exe)]
    last = None
    for flags in (['-fsanitize=address,undefined'], []):
        r = subprocess.run(base[:1] + flags + base[1:], capture_output=True, text=True)
        if r.returncode == 0:
            if r.stderr.strip():
                print(r.stderr.strip())
            return exe, bool(flags)
        last = r
    print(last.stdout)
    print(last.stderr)
    raise SystemExit('%s cannot build port/nx/src/png_nx.c' % CC)


def run(exe, data, want, opaque, d, name):
    src = d / 'case.png'
    dst = d / 'case.rgba'
    src.write_bytes(data)
    r = subprocess.run([str(exe), str(src), str(dst), str(opaque)], capture_output=True, text=True)
    if r.returncode != 0:
        err = r.stderr.strip().splitlines()
        return '%s: the decoder refused (%s)' % (name, err[-1] if err else 'exit %d' % r.returncode)
    got = dst.read_bytes()
    if got != want:
        at = next((i for i in range(min(len(got), len(want))) if got[i] != want[i]), min(len(got), len(want)))
        return '%s: byte %d is %02x, the reference says %02x (%d bytes, the reference %d)' % (
            name, at, got[at], want[at], len(got), len(want))
    return None


def main():
    exe, sanitizer = build_tool()
    d = exe.parent
    print('built %s%s' % (exe, ' with ASan and UBSan' if sanitizer else ' without sanitizers'))
    failed, count = [], 0
    for ctype, depth in COMBOS:
        for interlace in (0, 1):
            for how in ('z', 'f', 's'):
                for with_trns in ((False, True) if ctype in (0, 2, 3) else (False,)):
                    count += 1
                    data, want, w, h, opaque = build_case(ctype, depth, interlace, how, with_trns, count)
                    bad = run(exe, data, want, opaque, d,
                              'type %d depth %d interlace %d deflate %s tRNS %d (%dx%d)'
                              % (ctype, depth, interlace, how, with_trns, w, h))
                    if bad:
                        failed.append(bad)
    data, want = big_case()
    count += 1
    bad = run(exe, data, want, 255, d, '128x128 RGBA8 through zlib')
    if bad:
        failed.append(bad)
    for name, data, expect in bad_cases():
        count += 1
        src = d / 'bad.png'
        src.write_bytes(data)
        r = subprocess.run([str(exe), str(src), str(d / 'bad.rgba'), '128'], capture_output=True, text=True)
        if r.returncode == 0:
            failed.append('%s: the decoder took it, it should have refused' % name)
    print('%d cases, %d failed' % (count, len(failed)))
    for f in failed[:40]:
        print('  ' + f)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
