`timescale 1ns / 1ps
// EC11 提交的位置目标经本模块整形后送入位置控制环。
// DIR：目标直通；TRAP：按加速、匀速、减速过程逼近目标；
// SINE：围绕已提交目标产生余弦往返轨迹。
// 位置单位为 0.01°，更新周期为 1 ms；内部位置保留 8 位小数，
// 以支持每毫秒不足 1 个百分之一度的速度增量。
// 余弦查表复用起摆模块的函数；改动查表逻辑时需同时检查资源占用。
module ph_traj_ref #(
    parameter integer VMAX_Q8 = 384,          // 最大 1.5 cdeg/ms，即 15°/s
    parameter integer ACC_Q8 = 3,             // 每毫秒速度增加 3/256 cdeg/ms，约 11.7°/s²
    parameter integer BRAKE_MS = 100,
    parameter signed [31:0] SINE_AMP_CDEG = 32'sd6000,    // 轨迹幅值 ±60°
    parameter [31:0] SINE_INC = 32'd429497,               // 1 kHz 更新时为 0.10 Hz，周期 10 s
    parameter integer DEADBAND_CDEG = 50
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 tick,
    input  wire                 enable,
    input  wire [1:0]           mode,
    input  wire                 relock,
    input  wire signed [31:0]   target,
    output reg  signed [31:0]   ref_out,
    output reg  signed [31:0]   ref_vel,     // 预留速度观测接口；当前工程版未驱动
    output reg                  busy
);
    `include "swing_cosine.vh"

    reg  signed [39:0] ref_q8;
    reg  signed [15:0] v_q8;
    reg  [31:0]        phase;

    wire signed [39:0] target_q8 = {target, 8'b0};
    wire signed [31:0] ref_cur   = ref_q8[39:8];
    wire signed [31:0] err       = target - ref_cur;
    wire signed [31:0] abs_err   = err[31] ? -err : err;
    wire signed [31:0] brake_dist = ($signed(v_q8) * $signed(BRAKE_MS)) >>> 8;

    // 相位映射到 0～359° 后沿 180° 折叠，使余弦表的 0～180° 覆盖整圈。
    wire [8:0]  raw_deg9 = phase[31:23];                 // 一圈量化为 512 格
    wire [15:0] deg_mult = raw_deg9 * 9'd45;             // 乘 45/64，将 512 格换算为 360°
    wire [8:0]  deg0     = deg_mult[14:6];               // 角度范围 0～359°
    wire [8:0]  deg_fold = (deg0 >= 9'd180) ? (9'd360 - deg0) : deg0;
    // 查表角度向下取 4° 的整数倍，以减少综合后的查表逻辑。
    wire signed [15:0] cos_q14  = cosine_q14({deg_fold[7:2], 2'b00});
    // 余弦轨迹：参考位置 = 目标 + 幅值 × cos(相位)。
    wire signed [31:0] sine_off = (SINE_AMP_CDEG * cos_q14) >>> 14;

    // 按当前速度沿误差方向更新梯形轨迹位置；速度在下方时序块中调整
    wire signed [39:0] trap_inc = {{24{v_q8[15]}}, v_q8};
    wire signed [39:0] trap_q8  = err[31] ? (ref_q8 - trap_inc) : (ref_q8 + trap_inc);
    wire signed [31:0] trap_ref = trap_q8 >>> 8;

    wire signed [31:0] sine_ref = target + sine_off;

    // 根据剩余误差与预留制动距离选择加速或减速
    wire signed [15:0] v_acc = (v_q8 < VMAX_Q8 - ACC_Q8) ? (v_q8 + ACC_Q8) : VMAX_Q8;
    wire signed [15:0] v_dec = (v_q8 > ACC_Q8) ? (v_q8 - ACC_Q8) : ACC_Q8;

    reg signed [31:0] ref_next;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ref_q8  <= 40'sd0;
            v_q8    <= 16'sd0;
            phase   <= 32'd0;
            ref_out <= 32'sd0;
            busy    <= 1'b0;
        end else if (!enable) begin
            ref_q8  <= target_q8;
            v_q8    <= 16'sd0;
            phase   <= 32'd0;
            ref_out <= target;
            busy    <= 1'b0;
        end else if (relock) begin
            if (mode == 2'd0) ref_q8 <= target_q8;
            v_q8    <= 16'sd0;
            phase   <= 32'd0;
            busy    <= 1'b1;
        end else if (tick) begin
            if (mode == 2'd0) begin
                ref_out <= target;
                    ref_q8  <= target_q8;
                v_q8    <= 16'sd0;
                busy    <= 1'b0;
            end else if (mode == 2'd2) begin
                phase   <= phase + SINE_INC;
                ref_out <= sine_ref;
                    ref_q8  <= target_q8 + (sine_off <<< 8);
                busy    <= 1'b1;
            end else begin
                if (abs_err <= DEADBAND_CDEG) begin
                    ref_out <= target;
                            ref_q8  <= target_q8;
                    v_q8    <= 16'sd0;
                    busy    <= 1'b0;
                end else begin
                    v_q8    <= (abs_err <= brake_dist) ? v_dec : v_acc;
                    ref_out <= trap_ref;
                            ref_q8  <= trap_q8;
                    busy    <= 1'b1;
                end
            end
        end
    end
endmodule
