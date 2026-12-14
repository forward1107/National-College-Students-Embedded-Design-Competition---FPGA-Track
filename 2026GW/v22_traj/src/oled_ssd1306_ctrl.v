// 负责 OLED 初始化和逐页刷新，可选择内部字符或外部像素。
// 用户已验证OLED驱动的兼容扩展：EXTERNAL_PIXELS=0保持原123；=1使用外部动态像素。
// 初始化命令、SPI发送与逐页刷新时序沿用；新增frame_start用于整帧数据快照。
//=============================================================================
//  文件名   : oled_ssd1306_ctrl.v
//  功能     : SSD1306 (128x64, 4 线 SPI) 控制器
//
//  工作流程:
//     1. 上电复位: RES 拉低 RST_LOW_MS 毫秒, 再拉高 RST_HIGH_MS 毫秒
//     2. 按 INIT 表把初始化命令逐条发出去 (和 STM32 版 OLED_Init 完全一致)
//     3. 逐页刷新 8 个页:  0xB0+page / 0x00 / 0x10 / 128 个数据字节
//        128x64 的显存为 8 页 x 128 列 = 1024 字节
//     4. 刷新完停在 HOLD, 之后每收到一次 refresh_req 脉冲就重刷一遍
//
//  屏幕上的画面:
//     水平居中显示 3 个 8x16 的点阵数字, 最左边数字的第一列在 X0 列,
//     上半页在第 TOP_PAGE 页 (占两页 = 16 行高).
//     默认 X0=52, TOP_PAGE=3  =>  数字 123 居中显示在屏幕正中
//
//  注意: 本设计只写不读, 所以 SDIN 是单向的, 不需要 MISO.
//=============================================================================

`timescale 1ns / 1ps

module oled_ssd1306_ctrl #(
    //---------------- 时钟与 SPI 速率 ----------------
    parameter CLK_FREQ   = 27_000_000,  // 输入时钟频率 (Hz), Tang Primer 20K 板载 27MHz
    parameter SCLK_DIV   = 4,           // SCLK 半周期时钟数, SCLK = CLK_FREQ/(2*SCLK_DIV)

    //---------------- 显示内容 ----------------
    parameter [3:0] DIGIT0 = 4'd1,      // 最左边的数字
    parameter [3:0] DIGIT1 = 4'd2,      // 中间的数字
    parameter [3:0] DIGIT2 = 4'd3,      // 最右边的数字
    parameter [7:0] X0     = 8'd52,     // 第一个数字的起始列 (3*8=24 列, (128-24)/2 = 52)
    parameter [2:0] TOP_PAGE = 3'd3,    // 数字上半页所处页号 (16 行高, (64-16)/2/8 = 3)

    //---------------- 屏幕方向 ----------------
    //  0 = 正常方向 (段重映射 0xA1 + COM 扫描 0xC8)
    //  1 = 翻转 180 度 (0xA0 + 0xC0)
    //  如果显示出来是倒的/镜像的, 把这个参数改成 1 即可
    parameter ROTATE_180 = 0,

    //---------------- 复位时序 ----------------
    parameter RST_LOW_MS  = 100,
    parameter RST_HIGH_MS = 10,
    parameter integer EXTERNAL_PIXELS = 0
)(
    input  wire clk,
    input  wire rst_n,
    input  wire refresh_req,     // 单时钟脉冲, 请求重新刷新整屏 (不接就是刷一次)

    input wire [7:0] debug_pixel,
    output wire [2:0] pixel_page,
    output wire [6:0] pixel_col,
    output wire frame_start,
    output wire oled_sclk,
    output wire oled_sdin,
    output wire oled_res,
    output wire oled_dc
);

    //=====================================================================
    //  常量
    //=====================================================================
    localparam [4:0] INIT_LEN  = 5'd25;
    localparam [4:0] INIT_LAST = INIT_LEN - 5'd1;

    localparam [7:0] STR_W    = 8'd24;              // 3 个数字 x 8 列
    localparam [7:0] X_END    = X0 + STR_W;         // 数字区域右边界 (不含)
    localparam [2:0] BOT_PAGE = TOP_PAGE + 3'd1;    // 数字下半页

    // 复位延时 (单位: 时钟周期)
    localparam [31:0] RST_LOW_CYCLES  = (CLK_FREQ / 1000) * RST_LOW_MS;
    localparam [31:0] RST_HIGH_CYCLES = (CLK_FREQ / 1000) * RST_HIGH_MS;

    // 屏幕方向相关命令
    localparam [7:0] INIT_SEG_REMAP = (ROTATE_180 != 0) ? 8'hA0 : 8'hA1;  // 段重映射
    localparam [7:0] INIT_COM_SCAN  = (ROTATE_180 != 0) ? 8'hC0 : 8'hC8;  // COM 扫描方向

    // 状态机编码
    localparam [3:0] S_RST_LOW   = 4'd0,   // RES 保持低
                     S_RST_HIGH  = 4'd1,   // RES 拉高后等待
                     S_TX        = 4'd2,   // 启动一个字节的发送
                     S_WAIT      = 4'd3,   // 等这个字节发完
                     S_INIT_SEND = 4'd4,   // 取第 init_idx 条初始化命令
                     S_INIT_NEXT = 4'd5,   // 下一条 / 或转入刷新
                     S_PAGE_CMD  = 4'd6,   // 发 0xB0+page
                     S_COL_LO    = 4'd7,   // 发 0x00
                     S_COL_HI    = 4'd8,   // 发 0x10
                     S_DATA      = 4'd9,   // 发一个像素字节
                     S_ADV       = 4'd10,  // 列/页推进
                     S_HOLD      = 4'd11,
                     S_PIXEL_WAIT = 4'd12;  // 刷新完成, 等下一次刷新请求

    reg [3:0]  st;
    reg [3:0]  ret;         // 从 S_WAIT 返回哪个状态
    reg [31:0] dly;
    reg [4:0]  init_idx;
    reg [2:0]  page;
    reg [6:0]  col;
    reg        res_o;
    reg  [7:0] tx_data;
    reg        tx_dc;

    assign oled_res = res_o;

    //=====================================================================
    //  初始化命令表 —— 与 STM32 版 OLED_Init() 逐条对应
    //=====================================================================
    function [7:0] init_cmd;
        input [4:0] i;
        begin
            case (i)
                5'd0 : init_cmd = 8'hAE;   // 关闭显示
                5'd1 : init_cmd = 8'hD5;   // 设置时钟分频因子/振荡频率
                5'd2 : init_cmd = 8'h80;   // [3:0]分频  [7:4]振荡频率
                5'd3 : init_cmd = 8'hA8;   // 设置驱动路数 (Multiplex Ratio)
                5'd4 : init_cmd = 8'h3F;   // 1/64 duty
                5'd5 : init_cmd = 8'hD3;   // 设置显示偏移
                5'd6 : init_cmd = 8'h00;   // 偏移 = 0
                5'd7 : init_cmd = 8'h40;   // 设置显示起始行 = 0
                5'd8 : init_cmd = 8'h8D;   // 电荷泵设置
                5'd9 : init_cmd = 8'h14;   // bit2 = 1, 内部电荷泵开
                5'd10: init_cmd = 8'h20;   // 设置内存寻址模式
                5'd11: init_cmd = 8'h02;   // 10 = 页寻址模式
                5'd12: init_cmd = INIT_SEG_REMAP;   // 段重映射
                5'd13: init_cmd = INIT_COM_SCAN;    // COM 扫描方向
                5'd14: init_cmd = 8'hDA;   // 设置 COM 硬件引脚配置
                5'd15: init_cmd = 8'h12;   // 交替 COM 配置
                5'd16: init_cmd = 8'h81;   // 对比度设置
                5'd17: init_cmd = 8'hFF;   // 0x00~0xFF, 越大越亮
                5'd18: init_cmd = 8'hD9;   // 设置预充电周期
                5'd19: init_cmd = 8'hF1;   // [3:0]PHASE1  [7:4]PHASE2
                5'd20: init_cmd = 8'hDB;   // 设置 VCOMH 电压倍率
                5'd21: init_cmd = 8'h30;   // 0.83 x Vcc
                5'd22: init_cmd = 8'hA4;   // 显示跟随 GDDRAM 内容
                5'd23: init_cmd = 8'hA6;   // 正常显示 (不反白)
                5'd24: init_cmd = 8'hAF;   // 打开显示
                default: init_cmd = 8'h00;
            endcase
        end
    endfunction

    //=====================================================================
    //  像素生成: 决定 "第 page 页 第 col 列" 应该写什么字节
    //=====================================================================
    wire [7:0] col8 = {1'b0, col};

    wire       in_x = (col8 >= X0) && (col8 < X_END);
    wire       in_y = (page == TOP_PAGE) || (page == BOT_PAGE);

    wire [7:0] rel   = col8 - X0;                                       // 数字区域内的列偏移 0~23
    wire [1:0] sel   = rel[4:3];                                        // 第几个数字 0/1/2
    wire [3:0] faddr = { (page == BOT_PAGE) ? 1'b1 : 1'b0, rel[2:0] };  // 字库地址 0~15

    wire [3:0] which = (sel == 2'd0) ? DIGIT0 :
                       (sel == 2'd1) ? DIGIT1 : DIGIT2;

    wire [7:0] font_data;
    wire [7:0] pixel_byte = (EXTERNAL_PIXELS!=0) ? debug_pixel : ((in_x && in_y) ? font_data : 8'h00);
    assign pixel_page=page;
    assign pixel_col=col;
    // 首帧或HOLD接受刷新时，仅持续一拍；三个地址命令为BCD转换预留时间。
    assign frame_start=(st==S_INIT_NEXT && init_idx==INIT_LAST) || (st==S_HOLD && refresh_req);

    oled_font_8x16 u_font (
        .clk   (clk),
        .digit ({4'h3,which}), // 实际字库是ASCII；数字参数仍是0..9
        .addr  (faddr),
        .data  (font_data)
    );

    //=====================================================================
    //  SPI 字节发送器
    //=====================================================================
    wire tx_done;
    wire tx_busy;
    wire tx_start = (st == S_TX);

    oled_spi_byte #(
        .DIV (SCLK_DIV)
    ) u_spi (
        .clk   (clk),
        .rst_n (rst_n),
        .start (tx_start),
        .dc    (tx_dc),
        .data  (tx_data),
        .busy  (tx_busy),
        .done  (tx_done),
        .sclk  (oled_sclk),
        .sdin  (oled_sdin),
        .dc_o  (oled_dc)
    );

    //=====================================================================
    //  主状态机
    //=====================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st       <= S_RST_LOW;
            ret      <= S_INIT_SEND;
            dly      <= 32'd0;
            init_idx <= 5'd0;
            page     <= 3'd0;
            col      <= 7'd0;
            tx_data  <= 8'h00;
            tx_dc    <= 1'b0;
            res_o    <= 1'b0;
        end else begin
            case (st)

                //---------------------------------------------------------
                // RES 拉低
                S_RST_LOW: begin
                    res_o <= 1'b0;
                    if (dly >= RST_LOW_CYCLES) begin
                        dly   <= 32'd0;
                        res_o <= 1'b1;
                        st    <= S_RST_HIGH;
                    end else begin
                        dly <= dly + 1'b1;
                    end
                end

                //---------------------------------------------------------
                // RES 已拉高, 等 OLED 内部稳定后开始发初始化命令
                S_RST_HIGH: begin
                    res_o <= 1'b1;
                    if (dly >= RST_HIGH_CYCLES) begin
                        dly      <= 32'd0;
                        init_idx <= 5'd0;
                        st       <= S_INIT_SEND;
                    end else begin
                        dly <= dly + 1'b1;
                    end
                end

                //---------------------------------------------------------
                // 发送一个字节: 参数先摆好, 下一个周期进入 S_TX 拉高 start
                S_INIT_SEND: begin
                    tx_dc   <= 1'b0;                 // 初始化命令都是命令
                    tx_data <= init_cmd(init_idx);
                    ret     <= S_INIT_NEXT;
                    st      <= S_TX;
                end

                S_INIT_NEXT: begin
                    if (init_idx == INIT_LAST) begin
                        page <= 3'd0;
                        col  <= 7'd0;
                        st   <= S_PAGE_CMD;          // 初始化结束, 开始刷屏
                    end else begin
                        init_idx <= init_idx + 1'b1;
                        st       <= S_INIT_SEND;
                    end
                end

                //---------------------------------------------------------
                // 页刷新: 0xB0+page, 0x00, 0x10, 然后 128 个数据字节
                S_PAGE_CMD: begin
                    tx_dc   <= 1'b0;
                    // 0xB0 | page。注意这里必须拼成 8 位:
                    //   {4'b1011, page} 只有 4+3 = 7 位, 赋值给 8 位的 tx_data 会
                    //   在高位补 0, 结果是 0x58+page = "Set Display Start Line = 24+p",
                    //   页地址根本没设, 8 页数据全写进第 0 页 -> 花屏!
                    //   所以中间要补一位 1'b0, 凑满 4+1+3 = 8 位。
                    tx_data <= {4'b1011, 1'b0, page};
                    ret     <= S_COL_LO;
                    st      <= S_TX;
                end

                S_COL_LO: begin
                    tx_dc   <= 1'b0;
                    tx_data <= 8'h00;                // 列地址低 4 位 = 0
                    ret     <= S_COL_HI;
                    st      <= S_TX;
                end

                S_COL_HI: begin
                    tx_dc   <= 1'b0;
                    tx_data <= 8'h10;                // 列地址高 4 位 = 0
                    ret     <= S_DATA;
                    st      <= S_TX;
                end

                S_PIXEL_WAIT: st <= S_DATA;

                S_DATA: begin
                    tx_dc   <= 1'b1;                 // 像素数据
                    tx_data <= pixel_byte;
                    ret     <= S_ADV;
                    st      <= S_TX;
                end

                S_ADV: begin
                    if (col == 7'd127) begin
                        col <= 7'd0;
                        if (page == 3'd7) begin
                            st <= S_HOLD;            // 8 页全部刷完
                        end else begin
                            page <= page + 1'b1;
                            st   <= S_PAGE_CMD;
                        end
                    end else begin
                        col <= col + 1'b1;
                        st  <= S_PIXEL_WAIT;
                    end
                end

                //---------------------------------------------------------
                S_HOLD: begin
                    if (refresh_req) begin
                        page <= 3'd0;
                        col  <= 7'd0;
                        st   <= S_PAGE_CMD;
                    end
                end

                //---------------------------------------------------------
                // 公共的 "启动发送 / 等待完成" 状态
                S_TX: begin
                    st <= S_WAIT;
                end

                S_WAIT: begin
                    if (tx_done) begin
                        st <= ret;
                    end
                end

                default: st <= S_RST_LOW;
            endcase
        end
    end

    // tx_busy 仅用于仿真观察, 不参与逻辑
    wire unused_busy = tx_busy;

endmodule
