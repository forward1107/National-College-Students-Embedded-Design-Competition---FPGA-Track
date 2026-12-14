// 上电静止采样下垂角，检查采样跨度并提交标定结果。
// ============================================================================
// 上电静止自校准：与陀螺仪“先静止采样，再估计基准”的流程相似，但本机测量
// 是摆杆绝对角度，不是陀螺仪角速度。只学习自然下垂DOWN，不改ADC ZERO/ADIR，
// 不改OLED/串口原角度，不自动HOME，不使能电机，也不在启摆/PID中持续追踪零点。
//
// 默认连续4096个真实新转换样本（860SPS约4.76s，不含传感器预热）：
// 1) IDLE、CAL0、无故障、无盲区；缺样/故障导致ready撤销时重新计时。
// 2) 样本在原DOWN提示±15度内，防止把静止直立/任意姿态误当自然下垂。
// 3) 原始角度圆周展开后全窗峰峰值<=CALSPAN（默认2度），前后半窗均值差<=0.20度。
// 4) 全窗编码器累计计数必须不变，仅检查静止；不要求臂回中、不执行HOME。
// 5) 统计通过后保持PENDING，等参数银行确认提交DOWN才置READY。
//
// 使用诊断区的未滤波原角度，不能依赖强低通把真实运动/跳变“滤成静止”。
// 圆周展开避免+180/-180平均出0度。累加只需32位，加减/比较分拍；不使用除法器。
// STATIC_LOG2只允许3..12；缩短采样窗口仅用于仿真，不代表实物标定通过。
// ============================================================================
module rotary_startup_calibration #(
    parameter integer STATIC_LOG2=12,
    MAX_DRIFT_CDEG=20, HINT_WINDOW_CDEG=1500
)(
    input wire clk,rst_n,restart,sample_valid,sensor_ready,gap,
    input wire [2:0] mode,
    input wire [31:0] fault,
    input wire calibration_enabled,input wire [31:0] max_span_cdeg,
    input wire signed [31:0] raw_angle,encoder_position,expected_down,
    input wire apply_ack,
    output wire result_pending,calibration_ready,
    output reg signed [31:0] calibrated_down,
    output wire [351:0] status
);
    localparam integer SAMPLES=1<<STATIC_LOG2;
    localparam [31:0] SAMPLE_COUNT=SAMPLES;
    localparam [1:0] WAITING=0,COLLECTING=1,PENDING=2,READY=3;
    reg [1:0] state;
    reg [2:0] stage;
    reg [31:0] count,rejected_windows,reason,span;
    reg signed [31:0] anchor,encoder_anchor,sum,half_sum,low,high;
    reg signed [31:0] offset,encoder_snap,low_next,high_next,hint_error;
    reg signed [31:0] raw_capture,encoder_capture,hint_difference,raw_difference;
    reg signed [31:0] mean_delta,first_mean,second_mean,drift;
    function signed [31:0] wrap;
        input signed [31:0] x;
        begin wrap=x>18000 ? x-36000:(x< -18000 ? x+36000:x);end
    endfunction
    function [31:0] magnitude;
        input signed [31:0] x;begin magnitude=x<0 ? -x:x;end
    endfunction
    function signed [31:0] full_mean;
        input signed [31:0] x;
        begin full_mean=x>=0 ? (x+(1<<(STATIC_LOG2-1)))>>>STATIC_LOG2:
            -((-x+(1<<(STATIC_LOG2-1)))>>>STATIC_LOG2);end
    endfunction
    function signed [31:0] half_mean;
        input signed [31:0] x;
        begin half_mean=x>=0 ? (x+(1<<(STATIC_LOG2-2)))>>>(STATIC_LOG2-1):
            -((-x+(1<<(STATIC_LOG2-2)))>>>(STATIC_LOG2-1));end
    endfunction
    assign result_pending=state==PENDING;
    assign calibration_ready=state==READY;
    // 内部诊断快照：低32位版本、[63:32]状态、[95:64]采样计数。
    assign status={expected_down,SAMPLE_COUNT,max_span_cdeg,rejected_windows,reason,drift,
                   span,calibrated_down,count,{30'd0,state},32'd1};
    always @(posedge clk or negedge rst_n)begin
        if(!rst_n)begin
            state<=WAITING;stage<=0;count<=0;rejected_windows<=0;reason<=1;span<=0;
            anchor<=0;encoder_anchor<=0;sum<=0;half_sum<=0;low<=0;high<=0;
            offset<=0;encoder_snap<=0;low_next<=0;high_next<=0;hint_error<=0;
            raw_capture<=0;encoder_capture<=0;hint_difference<=0;raw_difference<=0;
            mean_delta<=0;first_mean<=0;second_mean<=0;drift<=0;calibrated_down<=-8850;
        end else if(restart)begin
            state<=WAITING;stage<=0;count<=0;sum<=0;half_sum<=0;span<=0;drift<=0;reason<=0;
        end else if(state==READY)begin
            // 成功后锁住基准；摆杆后来运动绝不能让DOWN/UP随摆杆漂移。
            stage<=0;
        end else if(mode!=0 || calibration_enabled || fault!=0 || !sensor_ready || gap)begin
            if(count!=0)rejected_windows<=rejected_windows+1'b1;
            count<=0;stage<=0;sum<=0;half_sum<=0;state<=WAITING;
            reason<=fault!=0 ? 2:(!sensor_ready ? 1:(gap ? 4:8));
        end else if(state==PENDING)begin
            if(apply_ack)begin state<=READY;reason<=0;end
        end else case(stage)
            0:if(sample_valid)begin
                raw_capture<=raw_angle;encoder_capture<=encoder_position;
                hint_difference<=raw_angle-expected_down;raw_difference<=raw_angle-anchor;
                stage<=6;
            end
            6:begin hint_error<=wrap(hint_difference);offset<=wrap(raw_difference);stage<=7;end
            7:begin
                stage<=0;
                if(count==0)begin
                    if(magnitude(hint_error)>HINT_WINDOW_CDEG)begin
                        reason<=16;rejected_windows<=rejected_windows+1'b1;
                    end else begin
                        anchor<=raw_capture;encoder_anchor<=encoder_capture;
                        sum<=0;half_sum<=0;low<=0;high<=0;span<=0;drift<=0;
                        count<=1;state<=COLLECTING;reason<=0;
                    end
                end else begin encoder_snap<=encoder_capture;stage<=1;end
            end
            1:begin
                low_next<=offset<low ? offset:low;
                high_next<=offset>high ? offset:high;stage<=2;
            end
            2:begin
                span<=high_next-low_next;
                if(encoder_snap!=encoder_anchor || magnitude(hint_error)>HINT_WINDOW_CDEG ||
                   high_next-low_next>max_span_cdeg)begin
                    reason<=encoder_snap!=encoder_anchor ? 32:
                            (magnitude(hint_error)>HINT_WINDOW_CDEG ? 16:64);
                    rejected_windows<=rejected_windows+1'b1;
                    count<=0;sum<=0;half_sum<=0;state<=WAITING;stage<=0;
                end else begin
                    low<=low_next;high<=high_next;sum<=sum+offset;count<=count+1'b1;
                    if(count==SAMPLES/2-1)half_sum<=sum+offset;
                    stage<=count==SAMPLES-1 ? 3:0;
                end
            end
            3:begin
                mean_delta<=full_mean(sum);first_mean<=half_mean(half_sum);
                second_mean<=half_mean(sum-half_sum);stage<=4;
            end
            4:begin drift<=second_mean-first_mean;stage<=5;end
            5:begin
                stage<=0;
                if(magnitude(drift)>MAX_DRIFT_CDEG)begin
                    reason<=128;rejected_windows<=rejected_windows+1'b1;
                    count<=0;sum<=0;half_sum<=0;state<=WAITING;
                end else begin
                    calibrated_down<=wrap(anchor+mean_delta);state<=PENDING;
                end
            end
            default:stage<=0;
        endcase
    end
endmodule
