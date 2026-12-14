"""Generate src/oled_font_8x16.v from the external OLED font library.

Source font: E:\\wujunjie\\Desktop\\OLED硬件spi\\MDK-ARM\\oledfont.h
             const unsigned char oled_asc2_1608[95][16]
             (column-major, 2 bytes per column, bit7 = top row of that page)

Output ROM: sel = {ascii, addr}; addr 0..7 = upper page columns 0..7,
             8..15 = lower page columns 0..7; data bit0 = top row of the page
             (so every source byte is bit-reversed here).

The case is nested (digit outer, addr inner) on purpose: a flat case on
{digit,addr} makes the fitter build one wide sparse mux, which does not fit in
this GW1N device (~95% CLS already). Nested cases let it build one cheap 16:1
byte mux per glyph.

    python tools/gen_font_16.py
"""
from pathlib import Path
import re

SRC = Path(r'E:\wujunjie\Desktop\OLED硬件spi\MDK-ARM\oledfont.h')
OUT = Path(__file__).resolve().parents[1] / 'src' / 'oled_font_8x16.v'

# space . : % + -  0-9  A-Z
CHARS = sorted(set(' .:%+-0123456789:' + 'ABCDEFGHIKLMNOPQRSTUW' + 'SG'))


def load_font():
    lines = SRC.read_text(encoding='utf-8', errors='replace').splitlines()
    start = next(n for n, l in enumerate(lines) if 'oled_asc2_1608' in l)
    body = '\n'.join(lines[start + 1:])
    body = body[:body.index('};')]
    vals = [int(x, 16) for x in re.findall(r'0x([0-9A-Fa-f]{2})', body)]
    if len(vals) != 95 * 16:
        raise SystemExit(f'unexpected font size {len(vals)}')
    return vals


def glyph(vals, ch):
    k = ord(ch) - 0x20
    return vals[k * 16:(k + 1) * 16]


def rev(b):
    return int('{:08b}'.format(b)[::-1], 2)


def main():
    vals = load_font()
    out = [
        '//=============================================================================',
        '//  oled_font_8x16.v : 8x16 ASCII 点阵字库（BSRAM 同步 ROM）',
        '//',
        '//  字形来源：E:\\wujunjie\\Desktop\\OLED硬件spi\\MDK-ARM\\oledfont.h',
        '//            的 oled_asc2_1608[95][16]（原 C 字库 bit7 = 该页顶行）',
        '//  本文件由 tools/gen_font_16.py 生成，请勿手工修改。',
        '//',
        '//  寻址：{digit, addr} = 12 位；digit = ASCII，addr 0..7 上半页第 0..7 列，',
        '//        8..15 下半页第 0..7 列。输出 bit0 = 该页最上一行。',
        '//  结构：4096x8 同步读 ROM，读地址寄存一拍，由综合器推断到 BSRAM',
        '//        （器件 CLS 已到 94%，字库放 BSRAM 才能给 EC11 腾出空间）。',
        '//        控制器在 page/col 更新后至少 3 拍才锁存像素，因此读延迟 1 拍不影响显示。',
        '//=============================================================================',
        '',
        'module oled_font_8x16 (',
        '    input  wire        clk,',
        '    input  wire [7:0]  digit,',
        '    input  wire [3:0]  addr,',
        '    output reg  [7:0]  data',
        ');',
        '',
        '    (* ramstyle = "block" *) reg [7:0] rom [0:4095];',
        '    integer i;',
        '    initial begin',
        '        // GowinSynthesis caps an init loop at 2000 iterations, so clear in quarters.',
        '        for (i =    0; i < 1024; i = i + 1) rom[i] = 8\'h00;',
        '        for (i = 1024; i < 2048; i = i + 1) rom[i] = 8\'h00;',
        '        for (i = 2048; i < 3072; i = i + 1) rom[i] = 8\'h00;',
        '        for (i = 3072; i < 4096; i = i + 1) rom[i] = 8\'h00;',
    ] + [
        "        rom[12'h%03X] = 8'h%02X;   // '%s' %s C%d"
        % (ord(ch) << 4 | c, rev(g[2 * c] if c < 8 else g[2 * (c - 8) + 1]), ch,
           '上页' if c < 8 else '下页', c if c < 8 else c - 8)
        for ch, g in ((ch, glyph(vals, ch)) for ch in CHARS)
        for c in range(16)
    ] + [
        '    end',
        '',
        '    always @(posedge clk) data <= rom[{digit, addr}];',
        'endmodule',
    ]
    OUT.write_text('\r\n'.join(out) + '\r\n', encoding='utf-8', newline='')
    print(f'wrote {OUT.name}: {len(CHARS)} chars, BSRAM 4096x8 synchronous ROM')


if __name__ == '__main__':
    main()
