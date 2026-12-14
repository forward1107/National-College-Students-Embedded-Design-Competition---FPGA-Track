// UART 8N1 发送器：ready/valid 握手，使用系统时钟完成位时序。
// 8N1 transmitter, ready/valid handshake. One clock domain; no derived clocks.
module uart_tx #(parameter integer CLK_HZ=50_000_000,BAUD=115200)(
    input wire clk,rst_n,input wire valid,input wire [7:0] data,
    output wire ready,output reg tx
);
    localparam integer DIV=(CLK_HZ+BAUD/2)/BAUD;
    localparam integer CW=(DIV<2)?1:$clog2(DIV);
    reg [CW-1:0] timer;reg [9:0] shift;reg [3:0] bit_index;reg busy;
    assign ready=!busy;
    // synthesis translate_off
    initial if(DIV<8) $fatal(1,"UART divisor must be >=8");
    // synthesis translate_on
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin timer<=0;shift<=10'h3ff;bit_index<=0;busy<=0;tx<=1;end
        else if(!busy) begin
            tx<=1;
            if(valid) begin shift<={1'b1,data,1'b0};tx<=0;busy<=1;bit_index<=0;timer<=DIV-1;end
        end else if(timer!=0) timer<=timer-1'b1;
        else if(bit_index==9) begin busy<=0;tx<=1;end
        else begin shift<={1'b1,shift[9:1]};tx<=shift[1];bit_index<=bit_index+1'b1;timer<=DIV-1;end
    end
endmodule
