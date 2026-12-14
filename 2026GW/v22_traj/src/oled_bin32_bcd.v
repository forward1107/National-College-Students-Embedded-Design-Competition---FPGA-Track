// 采用逐位移位加三算法，将 32 位数转换为十进制显示位。
// 32位无符号转十位BCD：移位加3算法，每次转换32个系统时钟。
// 并行除以10会形成深组合路径；此模块有界多拍转换，不干扰电机1kHz控制。
// 输入幅值支持2147483648，故signed最小值-2147483648可正确显示。
module oled_bin32_bcd(input wire clk,input wire rst_n,input wire start,
    input wire [31:0] value,output reg [39:0] digits,output reg busy,output reg done);
    reg [31:0] shift;
    reg [5:0] count;
    reg [39:0] adjusted;
    integer i;
    always @* begin
        adjusted=digits;
        for(i=0;i<10;i=i+1)
            if(digits[i*4+:4]>=4'd5) adjusted[i*4+:4]=digits[i*4+:4]+4'd3;
    end
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)begin digits<=0;shift<=0;count<=0;busy<=0;done<=0;end
        else begin
            done<=0;
            if(start && !busy)begin digits<=0;shift<=value;count<=0;busy<=1;end
            else if(busy)begin
                digits<={adjusted[38:0],shift[31]};shift<={shift[30:0],1'b0};
                if(count==31)begin busy<=0;done<=1;end
                else count<=count+1'b1;
            end
        end
    end
endmodule
