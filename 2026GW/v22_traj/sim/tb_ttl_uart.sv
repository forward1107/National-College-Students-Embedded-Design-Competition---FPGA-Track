`timescale 1ns/1ps
module tb_ttl_uart;
    reg clk=0;always #10 clk=~clk;reg rst_n=0;
    reg valid=0;reg [7:0] data=0;wire ready,tx;
    reg manual=0,manual_rx=1;wire rx=manual ? manual_rx:tx;
    wire [7:0] rx_data;wire rx_valid,frame_error;
    uart_tx tx_dut(.clk(clk),.rst_n(rst_n),.valid(valid),.data(data),.ready(ready),.tx(tx));
    uart_rx rx_dut(.clk(clk),.rst_n(rst_n),.rx(rx),.data(rx_data),.valid(rx_valid),.frame_error(frame_error));
    localparam DIV=434;
    integer received=0,errors=0;reg [7:0] expected[0:11];
    always @(posedge clk) begin
        #1;
        if(rx_valid)begin
            if(received>=12 || rx_data!==expected[received])$fatal(1,"UART byte %0d actual=%h expected=%h",received,rx_data,expected[received]);
            received=received+1;
        end
        if(frame_error)errors=errors+1;
    end
    task send_tx(input reg [7:0] d);
        integer i;
        begin
            while(!ready)@(negedge clk);
            data=d;valid=1;@(negedge clk);valid=0;
            repeat(DIV/2)@(negedge clk);if(tx!==0)$fatal(1,"start bit");
            for(i=0;i<8;i=i+1)begin repeat(DIV)@(negedge clk);if(tx!==d[i])$fatal(1,"independent TX bit check");end
            repeat(DIV)@(negedge clk);if(tx!==1)$fatal(1,"stop bit");
            while(!ready)@(negedge clk);
        end
    endtask
    task send_manual(input reg [7:0] d,input integer clocks);
        integer i;
        begin
            manual_rx=0;repeat(clocks)@(negedge clk);
            for(i=0;i<8;i=i+1)begin manual_rx=d[i];repeat(clocks)@(negedge clk);end
            manual_rx=1;repeat(clocks)@(negedge clk);
        end
    endtask
    initial begin
        expected[0]=0;expected[1]=255;expected[2]='h55;expected[3]='haa;
        expected[4]='h23;expected[5]='h80;expected[6]='h7e;expected[7]='h01;
        expected[8]='h39;expected[9]='h42;expected[10]='h58;expected[11]='h71;
        repeat(5)@(negedge clk);rst_n=1;
        for(integer k=0;k<8;k=k+1)send_tx(expected[k]);
        repeat(DIV)@(negedge clk);manual=1;
        // Short false start must not emit a byte or an error.
        manual_rx=0;repeat(DIV/4)@(negedge clk);manual_rx=1;repeat(DIV*11)@(negedge clk);
        if(received!=8 || errors!=0)$fatal(1,"false start");
        send_manual(expected[8],425);send_manual(expected[9],443);send_manual(expected[10],434);
        // Break: one error, not an endless stream of fake zeros.
        manual_rx=0;repeat(DIV*25)@(negedge clk);manual_rx=1;repeat(DIV*2)@(negedge clk);
        if(errors!=1 || received!=11)$fatal(1,"break recovery");
        send_manual(expected[11],434);repeat(DIV)@(negedge clk);
        if(received!=12)$fatal(1,"missing byte");
        rst_n=0;#1;if(tx!==1)$fatal(1,"reset idle");
        $display("PASS tb_ttl_uart (115200, independent TX bits, +/-2%% RX, false start/break)");$finish;
    end
    initial begin #2000000;$fatal(1,"UART timeout");end
endmodule
