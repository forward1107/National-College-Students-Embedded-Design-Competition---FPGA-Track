// 将 ASCII 字符映射到 8×16 字库像素，字库读取为同步时序。
// ASCII 渲染：8x16 字库直接输出（不再做 8x8 纵向拉伸）。
// 字库是 4096x8 同步 ROM，落在 BSRAM（1 拍读延迟）；控制器在 page/col 更新后
// 至少 3 拍才锁存像素，因此这 1 拍延迟不影响显示。
module oled_ascii_8x16 (
    input  wire       clk,
    input  wire [7:0] ascii,
    input  wire [3:0] addr,
    output wire [7:0] data
);
    oled_font_8x16 u_glyph(.clk(clk),.digit(ascii),.addr(addr),.data(data));
endmodule
