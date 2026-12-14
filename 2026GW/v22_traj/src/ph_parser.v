// 按 CR/LF 解析 ASCII 调参指令，验证参数值和允许写入的状态。
// P3严格ASCII命令：CR/LF完整行、整数及范围检查；没有串口启动命令。
`include "ph_defs.vh"
`include "rotary_defs.vh"
module ph_parser #(parameter integer CLK_HZ=50_000_000)(
    input wire clk,rst_n,input wire [7:0] data,input wire valid,frame_error,
    output reg request_valid,output reg [4:0] command,
    output reg signed [31:0] arg1,arg2,output reg [7:0] error
);
    reg [63:0] word;reg [3:0] word_length;reg [5:0] line_length;
    reg in_word,number_started,digit_seen,negative;reg [1:0] number_count;
    reg [32:0] magnitude;reg signed [31:0] first,second;reg [7:0] bad;
    reg [31:0] age;
    function [7:0] upper;
        input [7:0] c;begin upper=(c>=97 && c<=122) ? c-8'd32:c;end
    endfunction
    wire [32:0] next_magnitude=(magnitude<<3)+(magnitude<<1)+data-48;
    wire signed [31:0] current_value=negative ? -$signed(magnitude[31:0]):$signed(magnitude[31:0]);
    wire [2:0] complete_count={1'b0,number_count}+(number_started ? 1:0);
    wire signed [31:0] complete_first=number_started && number_count==0 ? current_value:first;
    wire signed [31:0] complete_second=number_started && number_count==1 ? current_value:second;
    reg[4:0]decoded;reg[1:0]required;reg[5:0]decoded_id;reg decoded_fine;
    always @*begin decoded=`H_BAD;required=0;decoded_id=0;decoded_fine=0;
      case(word)
       "PING":decoded=`H_PING;"GET":decoded=`H_GET;"HELP":decoded=`H_HELP;
       "STOP":decoded=`H_STOP;"CLEAR":decoded=`H_CLEAR;"CALIB":decoded=`H_CALIB;
       "MODE":begin decoded=`H_MODE;required=1;end
       "READ":begin decoded=`H_READ;required=1;end
       "MDIR":begin decoded=`H_WRITE;required=1;decoded_id=8;end
       "EDIR":begin decoded=`H_WRITE;required=1;decoded_id=7;end
       "KP":begin decoded=`H_WRITE;required=1;decoded_id=12;end
       "KD":begin decoded=`H_WRITE;required=1;decoded_id=13;end
       "KV":begin decoded=`H_WRITE;required=1;decoded_id=15;end
       "LKP":begin decoded=`H_WRITE;required=1;decoded_id=59;end
       "LKI":begin decoded=`H_WRITE;required=1;decoded_id=61;end
       "ILIM":begin decoded=`H_WRITE;required=1;decoded_id=61;end
       "IZONE":begin decoded=`H_WRITE;required=1;decoded_id=61;end
       "DZPWM":begin decoded=`H_WRITE;required=1;decoded_id=14;end
       "LPWM":begin decoded=`H_WRITE;required=1;decoded_id=63;end
       "PWM":begin decoded=`H_WRITE;required=1;decoded_id=10;end
       "SLEW":begin decoded=`H_WRITE;required=1;decoded_id=11;end
       "UPTRIM":begin decoded=`H_WRITE;required=1;decoded_id=51;end
       "ABALPHA":begin decoded=`H_WRITE;required=1;decoded_id=54;end
       "ABBETA":begin decoded=`H_WRITE;required=1;decoded_id=55;end
       "EFILT":begin decoded=`H_WRITE;required=1;decoded_id=9;end
       "EASHIFT":begin decoded=`H_WRITE;required=1;decoded_id=43;end
       "EBSHIFT":begin decoded=`H_WRITE;required=1;decoded_id=60;end
       "VSHIFT":begin decoded=`H_WRITE;required=1;decoded_id=33;end
       "GATE":begin decoded=`H_WRITE;required=1;decoded_id=17;end
       "AW":begin decoded=`H_WRITE;required=1;decoded_id=61;end
       "AWDB":begin decoded=`H_WRITE;required=1;decoded_id=61;end
       "IMODE":begin decoded=`H_WRITE;required=1;decoded_id=61;end
       "ITRACK":begin decoded=`H_WRITE;required=1;decoded_id=61;end
       "BRAKEA":begin decoded=`H_WRITE;required=1;decoded_id=46;end
       "BRAKEV":begin decoded=`H_WRITE;required=1;decoded_id=47;end
       "CATCHMS":begin decoded=`H_WRITE;required=1;decoded_id=48;end
       "HOLDMS":begin decoded=`H_WRITE;required=1;decoded_id=61;end
       "KICKDIR":begin decoded=`H_WRITE;required=1;decoded_id=50;end
       "BLINDMS":begin decoded=`H_WRITE;required=1;decoded_id=35;end
       "SETA":begin decoded=`H_WRITE;required=1;decoded_id=34;end
       "SETV":begin decoded=`H_WRITE;required=1;decoded_id=36;end
       "SETW":begin decoded=`H_WRITE;required=1;decoded_id=37;end
       "SETP":begin decoded=`H_WRITE;required=1;decoded_id=38;end
       "SETMS":begin decoded=`H_WRITE;required=1;decoded_id=52;end
       "CAPW":begin decoded=`H_WRITE;required=1;decoded_id=56;end
       "CKP":begin decoded=`H_WRITE;required=1;decoded_id=41;end
       "CKD":begin decoded=`H_WRITE;required=1;decoded_id=42;end
       "POSR":begin decoded=`H_WRITE;required=1;decoded_id=19;end
       "CAPVC":begin decoded=`H_WRITE;required=1;decoded_id=21;decoded_fine=1;end
       "CAPWC":begin decoded=`H_WRITE;required=1;decoded_id=56;decoded_fine=1;end
       "BRAKEVC":begin decoded=`H_WRITE;required=1;decoded_id=47;decoded_fine=1;end
       "SETVC":begin decoded=`H_WRITE;required=1;decoded_id=36;decoded_fine=1;end
       "SETWC":begin decoded=`H_WRITE;required=1;decoded_id=37;decoded_fine=1;end
       "AUTO":begin decoded=`H_WRITE;required=1;decoded_id=16;end
       "SWPOS":begin decoded=`H_WRITE;required=1;decoded_id=18;end
       "SWLIM":begin decoded=`H_WRITE;required=1;decoded_id=49;end
       "RETRIES":begin decoded=`H_WRITE;required=1;decoded_id=57;end
       "CAPA":begin decoded=`H_WRITE;required=1;decoded_id=20;end
       "CAPV":begin decoded=`H_WRITE;required=1;decoded_id=21;end
       "EXIT":begin decoded=`H_WRITE;required=1;decoded_id=22;end
       "SWGAIN":begin decoded=`H_WRITE;required=1;decoded_id=23;end
       "SWDAMP":begin decoded=`H_WRITE;required=1;decoded_id=24;end
       "ECOEF":begin decoded=`H_WRITE;required=1;decoded_id=26;end
       "KICK":begin decoded=`H_WRITE;required=1;decoded_id=27;end
       "KICKMS":begin decoded=`H_WRITE;required=1;decoded_id=28;end
       "SWMS":begin decoded=`H_WRITE;required=1;decoded_id=29;end
       "RETRYMS":begin decoded=`H_WRITE;required=1;decoded_id=30;end
       "EXITMS":begin decoded=`H_WRITE;required=1;decoded_id=31;end
       "SWPWM":begin decoded=`H_WRITE;required=1;decoded_id=32;end
       "TARGET":begin decoded=`H_WRITE;required=1;decoded_id=44;end
       "CAPMS":begin decoded=`H_WRITE;required=1;decoded_id=45;end
      endcase
    end
    task clear_line;
        begin word<=0;word_length<=0;line_length<=0;in_word<=1;number_started<=0;
            digit_seen<=0;negative<=0;number_count<=0;magnitude<=0;first<=0;second<=0;bad<=0;age<=0;end
    endtask
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)begin clear_line;request_valid<=0;command<=0;arg1<=0;arg2<=0;error<=0;end
        else begin
            request_valid<=0;
            if(frame_error)begin bad<=4;age<=0;end
            else if(valid) begin
                age<=0;
                if(data==13 || data==10) begin
                    if(line_length!=0 || bad!=0)begin
                        request_valid<=1;arg1<=complete_first;arg2<={25'd0,decoded_fine,decoded_id};
                        if(bad!=0)begin command<=`H_BAD;error<=bad;end
                        else if(decoded==`H_BAD)begin command<=`H_BAD;error<=1;end
                        else if(complete_count!=required || (number_started && !digit_seen))begin command<=`H_BAD;error<=2;end
                        else begin command<=decoded;error<=0;end
                    end
                    clear_line;
                end else if(bad==0)begin
                    if(data<32 || data>126)bad<=3;
                    else if(line_length>=40)bad<=5;
                    else begin
                        line_length<=line_length+1'b1;
                        if(data==32)begin
                            if(in_word)begin if(word_length!=0)in_word<=0;end
                            else if(number_started)begin
                                if(!digit_seen || number_count>=2)bad<=2;
                                else begin
                                    if(number_count==0)first<=current_value;else second<=current_value;
                                    number_count<=number_count+1'b1;number_started<=0;digit_seen<=0;negative<=0;magnitude<=0;
                                end
                            end
                        end else if(in_word)begin
                            if(word_length>=8 || !(upper(data)>=65 && upper(data)<=90))bad<=1;
                            else begin word<={word[55:0],upper(data)};word_length<=word_length+1'b1;end
                        end else if(number_count>=2)bad<=2;
                        else if((data==43 || data==45) && !number_started)begin
                            number_started<=1;negative<=data==45;digit_seen<=0;magnitude<=0;
                        end else if(data>=48 && data<=57)begin
                            number_started<=1;digit_seen<=1;magnitude<=next_magnitude;
                            if(next_magnitude>(negative ? 33'd2147483648:33'd2147483647))bad<=6;
                        end else bad<=2;
                    end
                end
            end else if(line_length!=0 || bad!=0)begin
                if(age>=(CLK_HZ/1000)*250-1)begin
                    request_valid<=1;command<=`H_BAD;arg1<=0;arg2<=0;error<=7;clear_line;
                end else age<=age+1'b1;
            end
        end
    end
endmodule
