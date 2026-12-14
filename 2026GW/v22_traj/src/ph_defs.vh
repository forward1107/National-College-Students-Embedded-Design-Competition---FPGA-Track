// 控制模式与状态常量；实体按键负责启停，串口命令不直接启动电机。
// P3：实体按键启停，三种闭环模式。没有串口启动命令。
`ifndef PH_DEFS
`define PH_DEFS
`define H_PING 5'd1
`define H_GET 5'd2
`define H_READ 5'd3
`define H_MODE 5'd4
`define H_STOP 5'd10
`define H_CLEAR 5'd11
`define H_HELP 5'd15
`define H_CALIB 5'd16
`define H_WRITE 5'd18
`define H_BAD 5'd31
`endif
