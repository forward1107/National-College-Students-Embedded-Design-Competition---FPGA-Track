# 50MHz真实系统时钟：内部运算只在此时钟域，不给内部慢逻辑加false_path。
create_clock -name sys_clk -period 20.000 [get_ports {sys_clk}]
set_clock_uncertainty -setup 0.200 -to [get_clocks {sys_clk}]
# F10 is asynchronous reset. ADS1115 uses synchronized I2C/RDY inputs.
set_false_path -from [get_ports {sys_rst_n}]
# OLED、电机停车输出为板级预算；不是声明外设以50MHz接收。
set_output_delay -clock sys_clk -max 5.000 [get_ports {oled_sclk oled_sdin oled_res oled_dc motor_in1 motor_in2}]
set_output_delay -clock sys_clk -min 0.000 [get_ports {oled_sclk oled_sdin oled_res oled_dc motor_in1 motor_in2}]

# Asynchronous UART input feeds ONLY rx_meta. A port-started false path ends at
# that first FF; the rx_meta -> rx_sync register-started path stays timed.
set_false_path -from [get_ports {uart_rx}]
set_output_delay -clock sys_clk -max 5.000 [get_ports {uart_tx}]
set_output_delay -clock sys_clk -min 0.000 [get_ports {uart_tx}]
# 仅豁免异步端口至第一同步触发器，同步器内部/控制器仍按50MHz检查。
set_false_path -from [get_ports {enc_a enc_b key_toggle_n}]
set_output_delay -clock sys_clk -max 5.000 [get_ports {led_fault_n led_run_n}]
set_output_delay -clock sys_clk -min 0.000 [get_ports {led_fault_n led_run_n}]
# Asynchronous ADS1115 pad inputs feed only their first synchronizer stages.
# Register-started paths inside the synchronizers remain timed at 50MHz.
set_false_path -from [get_ports {adc_scl adc_sda adc_alrt}]
set_output_delay -clock sys_clk -max 5.000 [get_ports {adc_scl adc_sda adc_addr}]
set_output_delay -clock sys_clk -min 0.000 [get_ports {adc_scl adc_sda adc_addr}]
