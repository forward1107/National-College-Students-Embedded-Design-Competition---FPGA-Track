// 按 SSD1306 四线 SPI 时序发送一个字节，完成后给出发送结束信号。
//=============================================================================
//  文件名   : oled_spi_byte.v
//  功能     : SPI 主机字节发送器 (SSD1306 4 线 SPI 时序)
//
//  时序 (对应 STM32 版 hspi1 的 CPOL=0 / CPHA=1EDGE, 即 SPI Mode 0):
//    * SCLK 空闲为低
//    * 数据在 SCLK 上升沿被 OLED 采样, 所以本模块在 SCLK 为低的时候
//      就把 SDIN 准备好, 然后才把 SCLK 拉高
//    * MSB 先行
//
//  SCLK 频率 = CLK / (2 * DIV)
//    27MHz / (2*4) = 3.375 MHz   (SSD1306 写操作上限 10MHz, 很安全)
//
//  用法:
//    1) 保持 data / dc 稳定, 给 start 一个时钟的高电平
//    2) busy 拉高期间不要改动 data / dc
//    3) done 会给出一个时钟宽度的高电平脉冲, 表示这个字节发完了
//=============================================================================

`timescale 1ns / 1ps

module oled_spi_byte #(
    parameter DIV = 4               // SCLK 半周期 = DIV 个 clk
)(
    input  wire       clk,
    input  wire       rst_n,
    // ---- 用户接口 ----
    input  wire       start,        // 单时钟脉冲, 启动一次发送
    input  wire       dc,           // 1 = 数据, 0 = 命令 (与 start 同时给出)
    input  wire [7:0] data,         // 要发送的字节
    output wire       busy,         // 正在发送
    output reg        done,         // 发送完成 (单时钟脉冲)
    // ---- OLED 接口 ----
    output reg        sclk,
    output reg        sdin,
    output reg        dc_o
);

    localparam S_IDLE = 2'd0,
               S_LOW  = 2'd1,
               S_HIGH = 2'd2;

    reg [1:0]  st;
    reg [7:0]  sh;      // 移位寄存器, sh[7] 是当前要发的位
    reg [2:0]  bitcnt;  // 已发/正在发的位数
    reg [15:0] cnt;     // 半周期计数器

    assign busy = (st != S_IDLE);

    // 防止 DIV 被写成 0 导致计数器下溢
    wire [15:0] div_m1 = (DIV < 1) ? 16'd0 : (DIV - 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st     <= S_IDLE;
            sclk   <= 1'b0;
            sdin   <= 1'b0;
            dc_o   <= 1'b1;
            done   <= 1'b0;
            sh     <= 8'h00;
            bitcnt <= 3'd0;
            cnt    <= 16'd0;
        end else begin
            done <= 1'b0;

            case (st)
                //---------------------------------------------------------
                S_IDLE: begin
                    sclk <= 1'b0;
                    if (start) begin
                        sh     <= data;
                        dc_o   <= dc;       // DC 必须在第一个上升沿之前就稳定
                        sdin   <= data[7];  // 先摆好最高位
                        bitcnt <= 3'd0;
                        cnt    <= div_m1;
                        st     <= S_LOW;
                    end
                end

                //---------------------------------------------------------
                // SCLK 保持低, SDIN 已经稳定, 等够半个周期后拉高
                S_LOW: begin
                    sclk <= 1'b0;
                    if (cnt == 16'd0) begin
                        sclk <= 1'b1;       // 上升沿, OLED 在此采样 SDIN
                        cnt  <= div_m1;
                        st   <= S_HIGH;
                    end else begin
                        cnt <= cnt - 1'b1;
                    end
                end

                //---------------------------------------------------------
                // SCLK 保持高半个周期, 然后拉低并准备下一位
                S_HIGH: begin
                    if (cnt == 16'd0) begin
                        sclk <= 1'b0;
                        if (bitcnt == 3'd7) begin
                            // 8 位发完
                            done <= 1'b1;
                            st   <= S_IDLE;
                        end else begin
                            bitcnt <= bitcnt + 1'b1;
                            sh     <= {sh[6:0], 1'b0};
                            sdin   <= sh[6];    // 下一位, 在 SCLK 低电平期间变化
                            cnt    <= div_m1;
                            st     <= S_LOW;
                        end
                    end else begin
                        cnt <= cnt - 1'b1;
                    end
                end

                default: st <= S_IDLE;
            endcase
        end
    end

endmodule
