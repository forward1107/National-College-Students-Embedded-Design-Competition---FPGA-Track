// AT8236 电机桥驱动：限幅、唤醒、换向制动及 PWM 输出。
// AT8236-S409-V1.1 pp5-6: 00=coast/sleep, 10=forward, 01=reverse, 11=brake.
// Fixed slow-decay PWM; startup wakes in 11 for 2ms, direction changes brake.
// applied_duty is commanded differential duty, NOT measured motor current.
module at8236_bridge #(
 parameter integer CLK_HZ=50_000_000,PWM_HZ=20_000,MAX_DUTY=1250,
 WAKE_CYCLES=CLK_HZ/500,REVERSAL_CYCLES=CLK_HZ/20000
)(
 input wire clk,rst_n,enable,input wire signed[15:0]duty_cmd,
 output wire in1,in2,output wire signed[15:0]applied_duty,output wire blanking
);
 localparam integer PERIOD=CLK_HZ/PWM_HZ;
 localparam integer PHASE_W=PERIOD<2?1:$clog2(PERIOD);
 localparam integer LONG_WAIT=WAKE_CYCLES>REVERSAL_CYCLES?WAKE_CYCLES:REVERSAL_CYCLES;
 localparam integer WAIT_W=LONG_WAIT<2?1:$clog2(LONG_WAIT);
 localparam[15:0]CAP=(MAX_DUTY>PERIOD)?PERIOD:MAX_DUTY;
 localparam[2:0]DISABLED=0,WAKING=1,WAIT_DIR=2,WAIT_FRAME=3,ACTIVE=4;
 reg[2:0]state;reg[PHASE_W-1:0]phase;reg[WAIT_W-1:0]wait_count;
 reg direction,next_direction,in1_registered,in2_registered;
 reg[15:0]active_magnitude;
 wire[PHASE_W:0]phase_increment={1'b0,phase}+1'b1;
 wire[WAIT_W:0]wait_increment={1'b0,wait_count}+1'b1;
 wire frame_end=phase==PERIOD-1;
 wire[16:0]magnitude=duty_cmd[15]?-{duty_cmd[15],duty_cmd}:{1'b0,duty_cmd};
 wire[15:0]limited=magnitude>{1'b0,CAP}?CAP:magnitude[15:0];
 wire active=rst_n&&enable&&state==ACTIVE;
 assign in1=rst_n&&enable&&in1_registered;
 assign in2=rst_n&&enable&&in2_registered;
 assign blanking=enable&&(state==WAKING||state==WAIT_DIR||state==WAIT_FRAME);
 assign applied_duty=!active?16'sd0:(direction?-$signed(active_magnitude):$signed(active_magnitude));
 // synthesis translate_off
 initial if(PERIOD<2||PERIOD>32767||MAX_DUTY<0||WAKE_CYCLES<1||REVERSAL_CYCLES<1)
  $fatal(1,"invalid AT8236 PWM/wait parameters");
 // synthesis translate_on
 always @(posedge clk or negedge rst_n)begin
  if(!rst_n)begin
   state<=DISABLED;phase<=0;wait_count<=0;direction<=0;next_direction<=0;
   active_magnitude<=0;in1_registered<=0;in2_registered<=0;
  end else begin
   phase<=frame_end?0:phase_increment[PHASE_W-1:0];
   // Wake, reversal blanking, PWM off-time and enabled zero command use brake.
   in1_registered<=1;in2_registered<=1;
   if(!enable)begin
    state<=DISABLED;wait_count<=0;active_magnitude<=0;in1_registered<=0;in2_registered<=0;
   end else case(state)
    DISABLED:begin next_direction<=duty_cmd[15];wait_count<=0;state<=WAKING;end
    WAKING:begin
     next_direction<=duty_cmd[15];
     if(wait_count>=WAKE_CYCLES-1)begin wait_count<=0;state<=WAIT_FRAME;end
     else wait_count<=wait_increment[WAIT_W-1:0];
    end
    WAIT_DIR:begin
     if(limited!=0&&next_direction!=duty_cmd[15])begin next_direction<=duty_cmd[15];wait_count<=0;end
     else if(wait_count>=REVERSAL_CYCLES-1)begin wait_count<=0;state<=WAIT_FRAME;end
     else wait_count<=wait_increment[WAIT_W-1:0];
    end
    WAIT_FRAME:begin
     if(limited!=0&&next_direction!=duty_cmd[15])begin next_direction<=duty_cmd[15];wait_count<=0;state<=WAIT_DIR;end
     else if(frame_end)begin
      direction<=next_direction;active_magnitude<=limited;state<=ACTIVE;
      if(limited!=0)begin in1_registered<=!next_direction;in2_registered<=next_direction;end
     end
    end
    ACTIVE:begin
     if(limited!=0&&direction!=duty_cmd[15])begin
      next_direction<=duty_cmd[15];active_magnitude<=0;wait_count<=0;state<=WAIT_DIR;
     end else if(frame_end)begin
      active_magnitude<=limited;
      if(limited!=0)begin in1_registered<=!direction;in2_registered<=direction;end
     end else if(phase_increment<active_magnitude)begin in1_registered<=!direction;in2_registered<=direction;end
    end
    default:begin state<=DISABLED;active_magnitude<=0;in1_registered<=0;in2_registered<=0;end
   endcase
  end
 end
endmodule
