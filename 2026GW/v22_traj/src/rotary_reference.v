// 由标定后的下垂角计算直立目标，保留原角度显示坐标。
`include "rotary_defs.vh"
// ============================================================================
// 保留原角度坐标：A是ADC标定后的原读数，下垂-88.50°，直立目标+91.50°。
// DOWN+180°只用于反推目标；不会把OLED/串口A改成直立0°或下垂180°。
// angle_error是控制误差wrap(A-UP)，只是目标比较量；速度不受恒定偏置影响。
// 目标及盲区安全检查逐拍流水，禁止在参数银行后接长乘法/除法组合链。
// 16/17位截取以前置参数范围和传感器±18000输出为依据，不截断任意输入。
// ============================================================================
module rotary_reference(
    input wire clk,rst_n,cfg_changed,input wire [`CFG_BITS-1:0] cfg,
    input wire signed [31:0] measured_angle,
    output reg signed [31:0] target_angle,output wire signed [31:0] angle_error,
    output reg upright_safe,output wire reference_ready
);
    reg signed [16:0] target_work,base_target;reg signed [15:0] target_short;
    reg [16:0] width,gap_margin;reg [4:0] settle;
    reg signed [31:0] offset_num;reg [31:0] zero_num,low_num,high_num,circle_num,margin_num;
    reg signed [32:0] adc_num,normalized_num;
    // 先减再圆周限幅，17位保留±36000差值，避免16位减法溢出。
    wire signed [16:0] difference=$signed({measured_angle[15],measured_angle[15:0]})-
                                 $signed({target_angle[15],target_angle[15:0]});
    wire signed [16:0] wrapped=difference>17'sd18000 ? difference-17'sd36000:
                               (difference< -17'sd18000 ? difference+17'sd36000:difference);
    assign angle_error={{15{wrapped[16]}},wrapped};
    assign reference_ready=settle==0;
    wire signed [16:0] target_wrapped=target_work>17'sd18000 ? target_work-17'sd36000:(target_work< -17'sd18000 ? target_work+17'sd36000:target_work);
    always @(posedge clk or negedge rst_n)begin
        if(!rst_n)begin
            target_work<=0;base_target<=0;target_short<=0;target_angle<=0;width<=0;gap_margin<=0;
            offset_num<=0;zero_num<=0;low_num<=0;high_num<=0;circle_num<=0;margin_num<=0;
            adc_num<=0;normalized_num<=0;upright_safe<=0;settle<=16;
        end else begin
            if(cfg_changed)settle<=16;else if(settle!=0)settle<=settle-1'b1;
            base_target<=$signed({cfg[`P_DOWN*32+15],cfg[`P_DOWN*32+:16]})+17'sd18000;
            target_work<=base_target+$signed({cfg[`P_UPTRIM*32+15],cfg[`P_UPTRIM*32+:16]});
            target_short<=target_wrapped[15:0];
            target_angle<={{16{target_short[15]}},target_short};
            width<={1'b0,cfg[`P_AMAX*32+:16]}-{1'b0,cfg[`P_AMIN*32+:16]};
            gap_margin<=(width>>3)+(width>>4);
            offset_num<=$signed({1'b0,width})*$signed(target_short);
            zero_num<={16'd0,cfg[`P_ZERO*32+:16]}*{16'd0,cfg[`P_SPAN*32+:16]};
            low_num<={16'd0,cfg[`P_AMIN*32+:16]}*{16'd0,cfg[`P_SPAN*32+:16]};
            high_num<={16'd0,cfg[`P_AMAX*32+:16]}*{16'd0,cfg[`P_SPAN*32+:16]};
            circle_num<={15'd0,width}*32'd36000;
            // 启用GAP时留约64°直立有效区；否则至少留EXIT窗口+32个ADC码。
            margin_num<=cfg[`P_GAP*32+:32]!=0 ? {15'd0,gap_margin}*{16'd0,cfg[`P_SPAN*32+:16]}:
                        cfg[`P_EXIT*32+:32]*{15'd0,width}+32'd32*{16'd0,cfg[`P_SPAN*32+:16]};
            adc_num<=$signed({1'b0,zero_num})+(cfg[`P_ADIR*32+31] ? -$signed({offset_num[31],offset_num}):$signed({offset_num[31],offset_num}));
            // 原ADC标定可能跨±180°，在等价±360°分支中选择电气行程内的解。
            normalized_num<=adc_num>$signed({1'b0,high_num}) ? adc_num-$signed({1'b0,circle_num}):
                            (adc_num<$signed({1'b0,low_num}) ? adc_num+$signed({1'b0,circle_num}):adc_num);
            upright_safe<=normalized_num>$signed({1'b0,low_num})+$signed({1'b0,margin_num}) &&
                          normalized_num<$signed({1'b0,high_num})-$signed({1'b0,margin_num});
        end
    end
endmodule
