// 保留的参数渐变模块；当前顶层将配置直接送入控制器。
`include "rotary_defs.vh"
// Single shared ramp lane. Every exposed tuning parameter is sampled live.
// No sensor reset, reference recapture, RUN write, or integrator clear here.
module ph_live_config(input wire clk,rst_n,running,sample_tick,
 input wire[`CFG_BITS-1:0]cfg,output wire[`CFG_BITS-1:0]effective_cfg);
 `include "rotary_parameters.vh"
 reg active;reg[5:0]index;reg[3:0]decimator;reg trim_tick;
 wire[1151:0]values,targets;
 wire signed[17:0]current=values[index*18+:18],target=targets[index*18+:18];
 wire signed[18:0]difference=$signed(target)-$signed(current);
 wire signed[18:0]step=(index==12 || index==41)?19'sd16:
       (index==13 || index==15 || index==42 || index==59)?19'sd2:19'sd1;
 wire signed[18:0]wide_next=difference>step?current+step:
                                  difference< -step?current-step:target;
 // Validated endpoints fit signed18; the bounded step cannot overshoot them.
 wire signed[17:0]next_value=wide_next[17:0];
 always @(posedge clk or negedge rst_n)
 if(!rst_n)begin active<=0;index<=0;decimator<=0;trim_tick<=0;end
 else if(!running)begin active<=0;index<=0;decimator<=0;trim_tick<=0;end
 else if(sample_tick)begin active<=1;index<=0;trim_tick<=decimator==9;decimator<=decimator==9?4'd0:decimator+4'd1;end
 else if(active)begin if(index==63)active<=0;else index<=index+1'b1;end
 genvar i;
 generate for(i=0;i<64;i=i+1)begin:bank
  if(i==10 || i==11 || i==12 || i==13 || i==14 || i==15 || i==17 ||
     i==33 || i==41 || i==42 || i==51 || i==54 || i==55 || i==59 || i==63)begin:live
   localparam signed[31:0]DEFAULT=cfg_default(i);
   reg signed[17:0]value;
   assign values[i*18+:18]=value;assign targets[i*18+:18]=cfg[i*32+:18];
   assign effective_cfg[i*32+:32]={{14{value[17]}},value};
   always @(posedge clk or negedge rst_n)
    if(!rst_n)value<=DEFAULT[17:0];
    else if(!running)value<=cfg[i*32+:18];
    else if(active && index==i && (i!=51 || trim_tick))begin
     if(i==33)value<=target;else value<=next_value;
    end
  end else begin:fixed
   assign values[i*18+:18]=0;assign targets[i*18+:18]=0;
   assign effective_cfg[i*32+:32]=cfg[i*32+:32];
  end
 end endgenerate
endmodule
