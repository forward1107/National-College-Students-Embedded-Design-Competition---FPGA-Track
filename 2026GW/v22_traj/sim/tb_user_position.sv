`timescale 1ns/1ps

module tb_user_position;
  reg clk=0, rst_n=0;
  always #5 clk=~clk;
  reg next_pulse=0, prev_pulse=0, press_pulse=0;
  wire signed [31:0] trim;
  // LIMIT_CDEG is intentionally set small here to prove v22 no longer
  // saturates at a user travel limit.
  balance_position_trim #(.STEP_CDEG(500),.LIMIT_CDEG(300)) dut(
    .clk(clk),.rst_n(rst_n),.next_pulse(next_pulse),.prev_pulse(prev_pulse),
    .press_pulse(press_pulse),.trim_cdeg(trim));
  task pulse_next; begin @(negedge clk); next_pulse=1; @(negedge clk); next_pulse=0; end endtask
  task pulse_prev; begin @(negedge clk); prev_pulse=1; @(negedge clk); prev_pulse=0; end endtask
  task pulse_press; begin @(negedge clk); press_pulse=1; @(negedge clk); press_pulse=0; end endtask
  initial begin
    repeat(2) @(negedge clk); rst_n=1;
    if (trim !== 0) $fatal(1,"initial trim");
    pulse_next; pulse_next; pulse_next; pulse_next;
    if (trim !== 2000) $fatal(1,"positive accumulation: %0d",trim);
    pulse_next; pulse_next;
    if (trim !== 3000) $fatal(1,"continued positive accumulation: %0d",trim);
    pulse_prev;
    if (trim !== 2500) $fatal(1,"negative step: %0d",trim);
    // The EC11 push switch is now the motion-start command; it does not
    // erase the target selected with the knob.
    pulse_press;
    if (trim !== 2500) $fatal(1,"press changed target: %0d",trim);
    pulse_prev; pulse_prev;
    if (trim !== 1500) $fatal(1,"negative direction after retained target: %0d",trim);
    $display("PASS tb_user_position trim=%0d",trim);
    $finish;
  end
endmodule

