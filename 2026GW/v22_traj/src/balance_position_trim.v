// 累加 EC11 旋钮给出的位置目标偏移，按键提交过程由上层处理。
`timescale 1ns / 1ps

// Volatile user set-point trim for the upright target.  One EC11 detent adds
// STEP_CDEG (centi-degrees). The user selects a horizontal target before
// starting motion. The push switch is handled by the supervisor as a start
// command and therefore does not clear the selected target. LIMIT_CDEG is
// retained only as a source-compatible parameter for older test benches. A
// 32-bit signed guard prevents numerical wraparound at the representable
// endpoint.
module balance_position_trim #(
    parameter integer STEP_CDEG = 10,
    parameter integer LIMIT_CDEG = 1500
)(
    input wire clk,
    input wire rst_n,
    input wire next_pulse,
    input wire prev_pulse,
    input wire press_pulse,
    output reg signed [31:0] trim_cdeg
);
    wire signed [31:0] step = STEP_CDEG;
    localparam signed [31:0] MAX_CDEG = 32'sh7fffffff;
    localparam signed [31:0] MIN_CDEG = 32'sh80000000;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            trim_cdeg <= 0;
        end else if (next_pulse && !prev_pulse) begin
            if (trim_cdeg > MAX_CDEG - step) trim_cdeg <= MAX_CDEG;
            else trim_cdeg <= trim_cdeg + step;
        end else if (prev_pulse && !next_pulse) begin
            if (trim_cdeg < MIN_CDEG + step) trim_cdeg <= MIN_CDEG;
            else trim_cdeg <= trim_cdeg - step;
        end
    end
endmodule

