`timescale 1ns / 1ps
// F10（板上 KEY1）短按停止，长按触发内部复位。
// 按键低有效，先经过两级同步；短按要求保持至少 DEBOUNCE_MS。
// 长按达到 LONG_MS 时只输出一拍 reset_pulse，松开前不会重复触发。
// D11 负责启动与轨迹切换，EC11 按键负责启动或提交位置目标。
module ph_key_mode #(
    parameter integer CLK_HZ = 50_000_000,
    parameter integer DEBOUNCE_MS = 20,
    parameter integer LONG_MS = 1500,
    parameter integer MODE_COUNT = 3
)(
    input  wire clk,
    input  wire rst_n,
    input  wire key_n,          // 按键低有效，板上上拉
    output reg  stop_pulse,     // 短按停车请求，持续一个时钟
    output reg  reset_pulse     // 长按复位请求，持续一个时钟
);
    localparam integer DEB  = CLK_HZ / 1000 * DEBOUNCE_MS;
    localparam integer LONG = CLK_HZ / 1000 * LONG_MS;

    (* ASYNC_REG = "TRUE" *) reg meta, sync;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin meta <= 1'b1; sync <= 1'b1; end
        else        begin meta <= key_n; sync <= meta; end

    localparam IDLE = 2'd0, DOWN = 2'd1, HELD = 2'd2, WAIT = 2'd3;
    reg [1:0]  state;
    reg [31:0] cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE; cnt <= 32'd0;
            stop_pulse <= 1'b0; reset_pulse <= 1'b0;
        end else begin
            stop_pulse  <= 1'b0;
            reset_pulse <= 1'b0;
            case (state)
            IDLE: begin
                cnt <= 32'd0;
                if (!sync) state <= DOWN;
            end
            DOWN: begin
                if (sync) begin
                    // 长按门限前松开，且已通过消抖门限，产生短按脉冲
                    state <= IDLE;
                    if (cnt >= DEB) stop_pulse <= 1'b1;
                end else if (cnt >= LONG - 1) begin
                    state <= HELD;
                    reset_pulse <= 1'b1;
                end else begin
                    cnt <= cnt + 32'd1;
                end
            end
            HELD: begin
                // 等待松开，同一次长按只发出一个复位脉冲
                if (sync) state <= WAIT;
            end
            WAIT: begin
                if (!sync) state <= IDLE;
            end
            default: state <= IDLE;
            endcase
        end
    end
endmodule
