# =============================================================================
# snake_game.sdc
# Synopsys Design Constraints — Timing for DE10-Standard Snake Game
# ECE 2220 — University of Manitoba
# =============================================================================

# 50 MHz system clock (period = 20 ns)
create_clock -name clk_50 -period 20.000 [get_ports {CLOCK_50}]

# Derive PLL clocks automatically (if using Altera PLL IP)
derive_pll_clocks

# Derive clock uncertainty
derive_clock_uncertainty

# False paths on asynchronous inputs (buttons)
set_false_path -from [get_ports {KEY[*]}] -to [all_registers]

# False paths on output display pins (not timing-critical)
set_false_path -from [all_registers] -to [get_ports {HEX*}]
set_false_path -from [all_registers] -to [get_ports {VGA_*}]
