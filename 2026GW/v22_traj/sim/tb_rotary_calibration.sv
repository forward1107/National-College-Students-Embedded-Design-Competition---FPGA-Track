`timescale 1ns/1ps
module tb_rotary_calibration;
    reg clk=0;always #10 clk=~clk;
    reg rst_n=0,restart=0,sample_valid=0,sensor_ready=1,gap=0,calibration_enabled=0,apply_ack=0;
    reg [31:0] max_span_cdeg=100;reg [2:0] mode=0;reg [31:0] fault=0;
    reg signed [31:0] raw_angle=-8850,encoder_position=0,expected_down=-8850;
    wire result_pending,calibration_ready;wire signed [31:0] calibrated_down;wire [351:0] status;
    rotary_startup_calibration #(.STATIC_LOG2(3)) dut(.*);
    task check(input bit b,input string m);if(!b)$fatal(1,"calibration: %s",m);endtask
    task fresh;begin @(negedge clk);restart=1;@(negedge clk);restart=0;repeat(2)@(negedge clk);end endtask
    task sample(input integer angle,input integer enc);begin
        @(negedge clk);raw_angle=angle;encoder_position=enc;sample_valid=1;
        @(negedge clk);sample_valid=0;repeat(10)@(negedge clk);
    end endtask
    task accept;begin @(negedge clk);apply_ack=1;@(negedge clk);apply_ack=0;repeat(2)@(negedge clk);end endtask
    reg prod_sample=0,prod_ack=0;reg signed [31:0] prod_angle=-8793;
    wire prod_pending,prod_ready;wire signed [31:0] prod_down;wire [351:0] prod_status;
    rotary_startup_calibration production(.clk(clk),.rst_n(rst_n),.restart(1'b0),.sample_valid(prod_sample),
        .max_span_cdeg(32'd100),.sensor_ready(1'b1),.gap(1'b0),.mode(3'd0),.fault(32'd0),.calibration_enabled(1'b0),
        .raw_angle(prod_angle),.encoder_position(32'sd0),.expected_down(-32'sd8850),.apply_ack(prod_ack),
        .result_pending(prod_pending),.calibration_ready(prod_ready),.calibrated_down(prod_down),.status(prod_status));
    integer j;
    initial begin
        repeat(5)@(negedge clk);rst_n=1;
        for(j=0;j<8;j++)sample(-8850+(j%2 ? 2:-2),0);
        check(result_pending && !calibration_ready,"must wait for parameter-bank acknowledgment");
        check(calibrated_down==-8850 && status[2*32+:32]==8,"noisy static mean includes every sample");
        accept;check(calibration_ready,"ack publishes READY");
        for(j=0;j<10;j++)sample(9000,j);check(calibrated_down==-8850 && calibration_ready,"no retarget during subsequent motion");
        fresh;check(!calibration_ready && !result_pending,"restart revokes readiness");
        sample(-8850,0);sample(-8850,1);check(status[2*32+:32]==0 && status[6*32+:32]==32,"arm encoder movement resets window");
        fresh;sample(-8850,0);sample(-8600,0);check(status[6*32+:32]==64 && !result_pending,"raw span rejects motion, not filtered away");
        fresh;for(j=0;j<8;j++)sample(-8850+j*10,0);check(status[6*32+:32]==128 && !result_pending,"slow drift rejected even inside span limit");
        fresh;sample(9150,0);check(status[6*32+:32]==16 && !result_pending,"stationary upright is not DOWN");
        fresh;sample(-8850,0);gap=1;sample(-8850,0);check(status[2*32+:32]==0 && !result_pending,"no blind-zone calibration");gap=0;
        fault=4;sample(-8850,0);check(status[6*32+:32]==2,"sensor fault invalidates calibration window");fault=0;
        fresh;sample(-8850,0);sensor_ready=0;repeat(5)@(negedge clk);check(status[2*32+:32]==0,"stale or warm-up cancels contiguity");sensor_ready=1;
        mode=2;for(j=0;j<8;j++)sample(-8850,0);check(!result_pending,"SWING cannot learn a zero");mode=0;
        calibration_enabled=1;sample(-8850,0);check(!result_pending,"CAL1 cannot learn a zero");calibration_enabled=0;
        fresh;max_span_cdeg=100;sample(-8930,0);sample(-8770,0);
        check(status[6*32+:32]==64 && !result_pending,"1.6deg raw noise fails original 1deg threshold");
        fresh;max_span_cdeg=200;for(j=0;j<8;j++)sample(-8850+(j%2 ? 80:-80),0);
        check(result_pending && calibrated_down==-8850,"2deg threshold admits symmetric 1.6deg noise without shifting mean");
        fresh;for(j=0;j<8;j++)sample(-8850+j*10,0);
        check(status[6*32+:32]==128 && !result_pending,"wider span still rejects slow mean drift");
        max_span_cdeg=100;
        fresh;expected_down=18000;
        for(j=0;j<8;j++)sample(j%2 ? -17998:17998,0);
        check(result_pending && (calibrated_down==18000 || calibrated_down==-18000),"circular mean at +/-180 must not become 0");
        check(status[4*32+:32]==4,"circular span is 0.04deg, not 359.96deg");
        accept;check(calibration_ready,"circular result commits");
        for(j=0;j<4096;j++)begin
            @(negedge clk);prod_angle=-8793+(j%2 ? 2:-2);prod_sample=1;
            @(negedge clk);prod_sample=0;repeat(10)@(negedge clk);
            if(j==4094)check(!prod_pending && !prod_ready,"production requires all 4096 samples");
        end
        check(prod_pending && !prod_ready && prod_down==-8793 && prod_status[2*32+:32]==4096 && prod_status[9*32+:32]==4096,"full production window and signed mean");
        @(negedge clk);prod_ack=1;@(negedge clk);prod_ack=0;repeat(2)@(negedge clk);check(prod_ready,"production ACK commits");
        $display("PASS tb_rotary_calibration (static/circular/drift/encoder/fault/ack/locked baseline)");$finish;
    end
    initial begin #2000000;$fatal(1,"calibration timeout");end
endmodule
