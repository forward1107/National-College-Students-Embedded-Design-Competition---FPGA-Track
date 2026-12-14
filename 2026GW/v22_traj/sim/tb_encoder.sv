`timescale 1ns/1ps
module tb_encoder;
    reg clk=0;always #5 clk=~clk;
    reg rst_n=0,a=0,b=0,sample=0;
    wire signed [31:0] pos,delta;
    wire valid,bad;wire [31:0] errors;
    quadrature_encoder #(.FILTER_CYCLES(3)) dut(.clk(clk),.rst_n(rst_n),.enc_a(a),.enc_b(b),
        .sample_tick(sample),.position(pos),.delta_count(delta),.sample_valid(valid),.invalid_count(errors),.invalid_pulse(bad));
    task check(input bit ok,input string msg);if(!ok)$fatal(1,"encoder: %s",msg);endtask
    task clocks(input integer n);repeat(n)begin @(posedge clk);#1;end endtask
    task ab(input [1:0] v);@(negedge clk);{a,b}=v;clocks(12);endtask
    task take_sample;@(negedge clk);sample=1;clocks(1);check(valid,"sample_valid");@(negedge clk);sample=0;clocks(1);endtask
    initial begin
        clocks(3);rst_n=1;clocks(6);
        ab(1);ab(3);ab(2);ab(0);check(pos==4,"forward x4");take_sample;check(delta==4,"first sample");
        ab(2);ab(3);ab(1);ab(0);check(pos==0,"reverse x4");take_sample;check(delta==-4,"signed speed");
        @(negedge clk);b=1;clocks(1);@(negedge clk);b=0;clocks(12);
        check(pos==0&&errors==0,"short glitch rejected");
        ab(3);check(pos==0&&errors==1,"illegal two-bit jump counted, not integrated");
        ab(2);check(pos==1&&errors==1,"resynchronization after invalid jump");
        @(negedge clk);dut.position=32'sh7fffffff;dut.last_sample=32'sh7ffffffe;
        ab(0);check(pos==32'sh80000000,"position wraps modulo 32 bits");take_sample;check(delta==2,"wrap-safe delta");
        $display("PASS tb_encoder");$finish;
    end
    initial begin #1000000;$fatal(1,"encoder timeout");end
endmodule
