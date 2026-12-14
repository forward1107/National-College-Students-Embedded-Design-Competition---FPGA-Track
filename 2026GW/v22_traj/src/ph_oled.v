// 组合 OLED 状态页所需的数据，并在显示周期更新状态快照。
// L20 OLED: state, selected horizontal target, PWM and angle/warnings;
// 10Hz snapshot.
// 第一行状态CAL/OK/WAIT/LIFT/SWING/PID/HOLD；M=1..5，R=手动RUN。
// W低16位十六进制：传感器bit0..7，运算bit14/15。历史可CLEAR，当前异常仍显示。
module ph_oled #(parameter integer CLK_HZ=50000000,RST_LOW_MS=100,RST_HIGH_MS=10)(
 input wire clk,rst_n,running,calibrated,fresh,lqr_enabled,motor_reverse,encoder_reverse,input wire[2:0]selected,input wire[2:0]phase,
 input wire[7:0]start_denied,pwm_percent,input wire[15:0]warnings,
 input wire[31:0]energy_percent,energy_target,input wire signed[31:0]alpha,applied_pwm,target_offset,
 output wire oled_sclk,oled_sdin,oled_res,oled_dc);
 reg[31:0]timer;wire refresh=timer>=CLK_HZ/10-1;
 always @(posedge clk or negedge rst_n)if(!rst_n)timer<=0;else timer<=refresh?0:timer+1'b1;
 wire[2:0]page;wire[6:0]col;wire frame_start;wire[7:0]pixels;
 wire[39:0]abcd,pbcd,tbcd;
 wire[31:0]amag=alpha[31]?-alpha:alpha;
 wire[9:0]usmall=applied_pwm[31]?-applied_pwm[9:0]:applied_pwm[9:0];
 wire[31:0]tmag=target_offset[31]?-target_offset:target_offset;
 oled_bin32_bcd aa(.clk(clk),.rst_n(rst_n),.start(frame_start),.value(amag),.digits(abcd),.busy(),.done());
 oled_bin32_bcd pp(.clk(clk),.rst_n(rst_n),.start(frame_start),.value({24'd0,pwm_percent}),.digits(pbcd),.busy(),.done());
 oled_bin32_bcd tt(.clk(clk),.rst_n(rst_n),.start(frame_start),.value(tmag),.digits(tbcd),.busy(),.done());
 reg r,an,un,mrev,erev,tneg;reg[2:0]m;reg[15:0]w;reg[39:0]status;
 always @(posedge clk or negedge rst_n)
  if(!rst_n)begin r<=0;an<=0;un<=0;mrev<=1;erev<=1;tneg<=0;m<=0;w<=0;status<="CAL  ";end
  else if(frame_start)begin
   r<=running;an<=alpha[31];un<=applied_pwm[31];mrev<=motor_reverse;erev<=encoder_reverse;tneg<=target_offset[31];m<=selected;w<=warnings;
   if(!calibrated)status<="CAL  ";else if(running&&!fresh)status<="HOLD ";
   else if(running)status<=phase==3?"LQR  ":(phase==4?"CATCH":(phase==2?"SWING":"WAIT "));
   else if(start_denied==1)status<="LIFT ";else if(!fresh||start_denied==2)status<="WAIT ";else status<="SET  ";
  end
 function[7:0]dec;input[39:0]b;input[3:0]n;begin dec={4'h3,b[n*4+:4]};end endfunction
 function[7:0]hex;input[3:0]n;begin hex=n<10?48+n:55+n;end endfunction
 wire[3:0]x=col[6:3];reg[7:0]ascii;
 always @*begin ascii=" ";case(page[2:1])
  0:case(x)
   0:ascii="L";1:ascii="2";2:ascii="0";3,4,5,6,7:ascii=status[(7-x)*8+:8];
   9:ascii="M";10:ascii=":";11:ascii=49+{5'd0,m};13:ascii="R";14:ascii=":";15:ascii=r?"1":"0";
  endcase
  1:case(x)
   0:ascii="T";1:ascii=":";2:ascii=tneg?"-":"+";
   3,4,5:ascii=dec(tbcd,7-x);6:ascii=".";7,8:ascii=dec(tbcd,8-x);
   10:ascii="S";11:ascii=":";12:ascii=r?"R":"S";
   13:ascii=mrev?"-":"+";14:ascii="E";15:ascii=erev?"-":"+";
  endcase
  2:case(x)
   0:ascii="P";1:ascii="W";2:ascii="M";3:ascii=":";4,5,6:ascii=dec(pbcd,6-x);7:ascii="%";
   // Keep the compact U field without a fourth 32-bit BCD converter. The
   // signed drive direction remains visible; the exact PWM percentage is
   // already shown by the PWM field on this row.
   9:ascii="U";10:ascii=":";11:ascii=un?"-":"+";12,13:ascii="-";14:ascii="-";15:ascii="%";
  endcase
  3:case(x)
   0:ascii="A";1:ascii=":";2:ascii=an?"-":"+";3,4,5:ascii=dec(abcd,7-x);6:ascii=".";7,8:ascii=dec(abcd,8-x);
   10:ascii="W";11:ascii=":";12:ascii=hex(w[15:12]);13:ascii=hex(w[11:8]);14:ascii=hex(w[7:4]);15:ascii=hex(w[3:0]);
  endcase
 endcase end
 // The font is a synchronous BSRAM ROM.  The controller has a FETCH/WAIT
 // slot before every data byte, so the current page/column address is
 // presented directly and the registered ROM output is valid for S_DATA.
 oled_ascii_8x16 font(.clk(clk),.ascii(ascii),.addr({page[0],col[2:0]}),.data(pixels));
 oled_ssd1306_ctrl #(.CLK_FREQ(CLK_HZ),.SCLK_DIV(4),.EXTERNAL_PIXELS(1),.RST_LOW_MS(RST_LOW_MS),.RST_HIGH_MS(RST_HIGH_MS)) display(
 .clk(clk),.rst_n(rst_n),.refresh_req(refresh),.debug_pixel(pixels),.pixel_page(page),.pixel_col(col),.frame_start(frame_start),
 .oled_sclk(oled_sclk),.oled_sdin(oled_sdin),.oled_res(oled_res),.oled_dc(oled_dc));
endmodule

