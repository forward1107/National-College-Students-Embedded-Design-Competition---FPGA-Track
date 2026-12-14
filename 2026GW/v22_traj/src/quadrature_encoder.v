// 同步并联合过滤 A/B 正交相位，完成四倍频计数。
// A/B 正交编码器：双触发器同步 + 双相联合稳定滤波 + 四倍频解码。
// FPGA 输入必须已完成 5V->3.3V 转换。本模块不负责电压转换。
module quadrature_encoder #(
    parameter integer FILTER_CYCLES = 8,
    parameter integer INVERT_DIRECTION = 0
)(
    input wire clk, input wire rst_n,
    input wire enc_a, input wire enc_b, input wire sample_tick,
    output reg signed [31:0] position,
    output reg signed [31:0] delta_count,
    output reg sample_valid,
    output reg [31:0] invalid_count,
    output reg invalid_pulse
);
    (* ASYNC_REG = "TRUE" *) reg [1:0] ab_meta, ab_sync;
    reg [1:0] candidate, filtered, previous;
    reg [31:0] stable_count;
    reg signed [31:0] last_sample;
    reg signed [2:0] step;
    reg illegal;
    reg phase_initialized;
    reg [1:0] sync_valid;
    // 正方向：00 -> 01 -> 11 -> 10 -> 00，交换 A/B 或置 INVERT_DIRECTION 可反转。
    always @* begin
        step=0; illegal=0;
        if(phase_initialized) case ({previous,filtered})
            4'b0001,4'b0111,4'b1110,4'b1000: step=1;
            4'b0010,4'b1011,4'b1101,4'b0100: step=-1;
            4'b0011,4'b1100,4'b0110,4'b1001: illegal=1;
            default: step=0;
        endcase
    end
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ab_meta<=0; ab_sync<=0; candidate<=0; filtered<=0; previous<=0;
            stable_count<=0; position<=0; last_sample<=0; delta_count<=0;
            sample_valid<=0; invalid_count<=0; invalid_pulse<=0; phase_initialized<=0; sync_valid<=0;
        end else begin
            ab_meta<={enc_a,enc_b}; ab_sync<=ab_meta;
            sync_valid<={sync_valid[0],1'b1};
            // 同步器填满以后才建立首相基准，支持FILTER=1/2及初始AB=11。
            if(sync_valid[1]) begin
            previous<=filtered;
            if (ab_sync != candidate) begin
                candidate<=ab_sync; stable_count<=1;
                if (FILTER_CYCLES <= 1) begin
                    filtered<=ab_sync;
                    if(!phase_initialized) begin previous<=ab_sync;phase_initialized<=1;end
                end
            end else if (stable_count < FILTER_CYCLES) begin
                stable_count<=stable_count+1;
                if (stable_count >= FILTER_CYCLES-1) begin
                    filtered<=candidate;
                    if(!phase_initialized) begin previous<=candidate;phase_initialized<=1;end
                end
            end
            end
            invalid_pulse<=illegal;
            if (illegal) invalid_count<=invalid_count+1;
            if (step != 0) begin
                if (INVERT_DIRECTION != 0) position<=position-$signed(step);
                else position<=position+$signed(step);
            end
            // 非阻塞赋值使恰好同拍到来的边沿归入下一采样窗口，不会漏计。
            // 32bit 模减允许位置自然环绕，要求单次采样增量远小于 2^31。
            sample_valid<=sample_tick;
            if (sample_tick) begin
                delta_count<=position-last_sample;
                last_sample<=position;
            end
        end
    end
endmodule
