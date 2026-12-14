// UART 8N1 接收器：输入同步、起始位确认、停止位检查及断线恢复。
// 8N1 receiver: synchronized input, half-bit start check, stop check, break recovery.
module uart_rx #(parameter integer CLK_HZ=50_000_000,BAUD=115200)(
    input wire clk,rst_n,input wire rx,
    output reg [7:0] data,output reg valid,output reg frame_error
);
    localparam integer DIV=(CLK_HZ+BAUD/2)/BAUD;
    localparam integer CW=(DIV<2)?1:$clog2(DIV);
    localparam IDLE=0,START=1,BITS=2,STOP=3,RECOVER=4;
    // The SDC cuts only rx pad -> rx_meta. Inter-stage timing remains checked.
    (* syn_preserve=1 *) reg rx_meta,rx_sync;
    reg [2:0] state,bit_index;reg [CW-1:0] timer;reg [7:0] shift;
    // synthesis translate_off
    initial if(DIV<8) $fatal(1,"UART divisor must be >=8");
    // synthesis translate_on
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin rx_meta<=1;rx_sync<=1;end
        else begin rx_meta<=rx;rx_sync<=rx_meta;end
    end
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin state<=IDLE;timer<=0;bit_index<=0;shift<=0;data<=0;valid<=0;frame_error<=0;end
        else begin
            valid<=0;frame_error<=0;
            case(state)
                IDLE: if(!rx_sync) begin timer<=DIV/2-1;state<=START;end
                START: if(timer!=0) timer<=timer-1'b1;
                    else if(rx_sync) state<=IDLE;
                    else begin bit_index<=0;timer<=DIV-1;state<=BITS;end
                BITS: if(timer!=0) timer<=timer-1'b1;
                    else begin
                        shift[bit_index]<=rx_sync;timer<=DIV-1;
                        if(bit_index==7) state<=STOP;else bit_index<=bit_index+1'b1;
                    end
                STOP: if(timer!=0) timer<=timer-1'b1;
                    else if(rx_sync) begin data<=shift;valid<=1;state<=IDLE;end
                    else begin frame_error<=1;timer<=0;state<=RECOVER;end
                RECOVER: if(!rx_sync) timer<=0;
                    else if(timer==DIV-1) begin timer<=0;state<=IDLE;end
                    else timer<=timer+1'b1;
                default:state<=IDLE;
            endcase
        end
    end
endmodule
