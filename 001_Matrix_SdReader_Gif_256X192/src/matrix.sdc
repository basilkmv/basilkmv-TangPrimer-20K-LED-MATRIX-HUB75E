//Copyright (C)2014-2026 GOWIN Semiconductor Corporation.
//All rights reserved.
//File Title: Timing Constraints file
//Tool Version: V1.9.12.01 (64-bit) 
//Created Time: 2026-11-27 09:57:47
create_clock -name I_clk -period 37.037 -waveform {0 18.518} [get_ports {I_clk}]
create_generated_clock -name memory_clk -source [get_ports {I_clk}] -master_clock I_clk -divide_by 5 -multiply_by 63 [get_pins {pll/rpll_inst/CLKOUT}]
create_generated_clock -name clk_x1 -source [get_nets {memory_clk}] -master_clock memory_clk -divide_by 4 -multiply_by 1 [get_nets {clk_x1}]
create_generated_clock -name matrix_clk -source [get_nets {clk_x1}] -master_clock clk_x1 -divide_by 4 -multiply_by 1 [get_pins {clock_div_0/CLKOUT}]

set_clock_groups -asynchronous -group [get_clocks {I_clk}] -group [get_clocks {memory_clk clk_x1 matrix_clk}]
set_false_path -from [get_ports {I_rst_n I_key}] 
set_false_path -to [get_ports {O_led[*]}] 
set_false_path -to [get_ports {O_line_0[*] O_oe_0 O_le_0 O_rgb0_0[*] O_rgb1_0[*] O_clk_0}]
set_false_path -to [get_ports {O_line_1[*] O_oe_1 O_le_1 O_rgb0_1[*] O_rgb1_1[*] O_clk_1}]
set_false_path -from [get_ports {IO_sdcmd I_sddat0 I_sddat1 I_sddat2 I_sddat3}] 
set_false_path -to [get_ports {O_sdclk IO_sdcmd}] 
