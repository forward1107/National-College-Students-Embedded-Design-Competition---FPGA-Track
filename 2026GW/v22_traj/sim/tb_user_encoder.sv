`timescale 1ns/1ps
module tb_user_encoder;
 reg clk=0; always #5 clk=~clk;
 reg rst_n=0, a=1, b=1, d=1;
 wire next_pulse,prev_pulse,press_pulse;
 integer next_seen=0,prev_seen=0,press_seen=0;
 // Exercise the v22 top-level direction mapping: the physical sequence that
 // was "next" in the source decoder is intentionally reported as prev.
 ec11_input #(.CLK_FREQ(1_000_000),.ROTARY_FILTER_US(1),.BUTTON_FILTER_US(1),.DETENT_EDGES(4),.REVERSE(1)) dut(
   .clk(clk),.rst_n(rst_n),.a(a),.b(b),.d(d),.next_pulse(next_pulse),.prev_pulse(prev_pulse),.press_pulse(press_pulse));
 always @(posedge clk) begin
   if(next_pulse) next_seen=next_seen+1;
   if(prev_pulse) prev_seen=prev_seen+1;
   if(press_pulse) press_seen=press_seen+1;
 end
 task wait_state(input [1:0] s); begin a=s[0]; b=s[1]; repeat(8) @(posedge clk); end endtask
 task fast_state(input [1:0] s); begin a=s[0]; b=s[1]; repeat(5) @(posedge clk); end endtask
 task forward_cycle(input integer k);
   begin
     case(k)
       0: begin wait_state(2'b10); wait_state(2'b11); wait_state(2'b01); wait_state(2'b00); end
       1: begin wait_state(2'b00); wait_state(2'b10); wait_state(2'b11); wait_state(2'b01); end
       2: begin wait_state(2'b11); wait_state(2'b01); wait_state(2'b00); wait_state(2'b10); end
       default: begin wait_state(2'b01); wait_state(2'b00); wait_state(2'b10); wait_state(2'b11); end
     endcase
   end
 endtask
 task check_no_pulse(input integer old_next,input integer old_prev,input string msg);
   begin
     if(next_seen!=old_next || prev_seen!=old_prev) $fatal(1,"unexpected pulse: %s next=%0d prev=%0d",msg,next_seen,prev_seen);
   end
 endtask
 initial begin
   repeat(4) @(posedge clk); rst_n=1; repeat(8) @(posedge clk);
   // B-leads-A sequence used by the OLED encoder source: one detent forward.
   wait_state(2'b01); wait_state(2'b00); wait_state(2'b10); wait_state(2'b11);
   if(next_seen!=0 || prev_seen!=1) $fatal(1,"v22 forward decode next=%0d prev=%0d",next_seen,prev_seen);
   d=0; repeat(8) @(posedge clk); d=1; repeat(4) @(posedge clk);
   if(press_seen!=1) $fatal(1,"press decode=%0d",press_seen);
   // Reverse one detent.
   wait_state(2'b10); wait_state(2'b00); wait_state(2'b01); wait_state(2'b11);
   if(next_seen!=1 || prev_seen!=1) $fatal(1,"v22 reverse decode next=%0d prev=%0d",next_seen,prev_seen);

   // Fast rotation: two clocks per phase is accepted with the 1-us test
   // filter, so the shorter hardware filter does not lose a quick turn.
   fast_state(2'b01); fast_state(2'b00); fast_state(2'b10); fast_state(2'b11);
   if(next_seen!=1 || prev_seen!=2) $fatal(1,"fast detent next=%0d prev=%0d",next_seen,prev_seen);

   // A contact bounce that never leaves a phase stable for the filter time
   // must not create a pulse or a partial-detent lock-up.
   begin : bounce
     integer n0, p0;
     n0=next_seen; p0=prev_seen;
     repeat(4) begin
       @(negedge clk); a=0; b=0;
       @(negedge clk); a=1; b=1;
       @(negedge clk); a=0; b=1;
       @(negedge clk); a=1; b=0;
     end
     repeat(8) @(posedge clk);
     check_no_pulse(n0,p0,"contact bounce");
   end

   // Power-up in every legal phase must establish a reference only.  This
   // catches the old fixed-11 assumption that generated one phantom step.
   begin : startup_phase
     integer k;
     for(k=0;k<4;k=k+1) begin
       rst_n=0; a=k[0]; b=k[1]; d=1; next_seen=0; prev_seen=0;
       repeat(5) @(posedge clk); rst_n=1; repeat(12) @(posedge clk);
       if(next_seen!=0 || prev_seen!=0) $fatal(1,"startup phase %0d generated pulse",k);
       forward_cycle(k);
       repeat(3) @(posedge clk);
       if(next_seen!=0 || prev_seen!=1) begin
         $fatal(1,"startup phase %0d decode next=%0d prev=%0d",k,next_seen,prev_seen);
       end
     end
   end

   // Illegal two-bit jumps are discarded and the next valid phase sequence
   // is able to recover without producing a runaway stream of pulses.
   rst_n=0; a=1; b=1; repeat(5) @(posedge clk); rst_n=1; repeat(12) @(posedge clk);
   next_seen=0; prev_seen=0;
   wait_state(2'b00); check_no_pulse(0,0,"illegal diagonal");
   wait_state(2'b10); wait_state(2'b11); wait_state(2'b01);
   check_no_pulse(0,0,"recovery partial cycle");
   wait_state(2'b00);
   if(next_seen!=0 || prev_seen!=1) $fatal(1,"valid recovery detent next=%0d prev=%0d",next_seen,prev_seen);

   $display("PASS tb_user_encoder next=%0d prev=%0d press=%0d (startup/bounce/fast/invalid covered)",next_seen,prev_seen,press_seen);
   $finish;
 end
 initial begin #1000000; $fatal(1,"encoder timeout"); end
endmodule

