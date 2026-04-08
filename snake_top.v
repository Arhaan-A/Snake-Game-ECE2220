// =============================================================================
// snake_top.v
// Top-level module connecting all submodules
// Handles power-on reset, clock generation, VGA output, and score display
// SW[0] acts as manual reset: pull down to reset, release to play
// =============================================================================
module snake_top (
    input  wire        CLOCK_50,    // 50 MHz board oscillator
    input  wire [3:0]  KEY,         // Active-low pushbuttons (direction control)
    input  wire [9:0]  SW,          // Slide switches (SW[0] = manual reset)
    output wire [7:0]  VGA_R,       // VGA red channel
    output wire [7:0]  VGA_G,       // VGA green channel
    output wire [7:0]  VGA_B,       // VGA blue channel
    output wire        VGA_HS,      // VGA horizontal sync
    output wire        VGA_VS,      // VGA vertical sync
    output wire        VGA_CLK,     // VGA pixel clock (25 MHz)
    output wire        VGA_BLANK_N, // VGA blanking signal
    output wire        VGA_SYNC_N,  // VGA composite sync (unused, tied low)
    output wire [6:0]  HEX0,        // 7-segment units digit of score
    output wire [6:0]  HEX1,        // 7-segment tens digit of score
    output wire [6:0]  HEX2,        // Unused display (blanked)
    output wire [6:0]  HEX3,        // Unused display (blanked)
    output wire [6:0]  HEX4,        // Unused display (blanked)
    output wire [6:0]  HEX5,        // Unused display (blanked)
    output wire [9:0]  LEDR         // LEDs: [0]=wall hit debug, [1]=self hit debug
);
 
    // =========================================================================
    // Internal Wires
    // =========================================================================
    wire        clk_25;                           // 25 MHz pixel clock
    wire        game_tick;                        // Single-cycle pulse at game speed (8 Hz)
    wire [9:0]  pixel_x, pixel_y;               // Visible pixel coordinates from VGA controller
    wire [9:0]  counter_x, counter_y;           // Raw VGA counters for pattern generation
    wire        blank_n_int;                      // Internal blanking signal
    wire [7:0]  vga_r_int, vga_g_int, vga_b_int; // RGB from game logic
    wire [6:0]  score_wire;                       // Score from game logic to display
    wire        dbg_wall_wire;                    // Wall collision debug signal
    wire        dbg_self_wire;                    // Self collision debug signal
 
    // =========================================================================
    // Power-On and Manual Reset
    // SW[0] down (0) holds reset low immediately and clears the counter,
    // ensuring that when SW[0] is released the full debounce delay is always
    // observed before reset is de-asserted. SW[0] up (1) starts the counter
    // and releases reset after 2^20 cycles (~21 ms at 50 MHz), giving all
    // submodules time to reach a known initial state before gameplay begins.
    // =========================================================================
    reg [19:0] reset_cnt;
    reg        reset_n;
 
    always @(posedge CLOCK_50) begin
        if (!SW[0]) begin
            // SW[0] held down: hold in reset and clear counter so that
            // release always incurs the full debounce delay
            reset_cnt <= 20'd0;
            reset_n   <= 1'b0;
        end else if (reset_cnt != 20'hFFFFF) begin
            // Counting up: still inside the debounce window, stay in reset
            reset_cnt <= reset_cnt + 20'd1;
            reset_n   <= 1'b0;
        end else begin
            // Counter saturated: safe to release reset
            reset_n   <= 1'b1;
        end
    end
 
    // =========================================================================
    // Clock Divider - 50 MHz to 25 MHz
    // =========================================================================
    clk_divider u_clk_div (
        .clk_50  (CLOCK_50),
        .reset_n (reset_n),
        .clk_25  (clk_25)
    );
 
    // =========================================================================
    // Game Tick Generator - 25 MHz to 8 Hz
    // DIVISOR = 25,000,000 / 8 = 3,125,000
    // Outputs a single-cycle high pulse at 8 Hz to advance snake movement
    // =========================================================================
    game_clk_divider #(.DIVISOR(25'd3_125_000)) u_game_clk (
        .clk_25    (clk_25),
        .reset_n   (reset_n),
        .game_tick (game_tick)
    );
 
    // =========================================================================
    // VGA Controller
    // Generates sync signals and pixel/counter coordinates.
    // Uses the shared clk_25 to avoid any clock domain crossing issues.
    // pixel_x and pixel_y are valid (non-zero) only when blank_n_int is high.
    // =========================================================================
    vga_controller u_vga_ctrl (
        .clk_25    (clk_25),
        .reset_n   (reset_n),
        .h_sync    (VGA_HS),
        .v_sync    (VGA_VS),
        .blank_n   (blank_n_int),
        .sync_n    (VGA_SYNC_N),
        .counter_x (counter_x),
        .counter_y (counter_y),
        .pixel_x   (pixel_x),
        .pixel_y   (pixel_y)
    );
 
    // VGA clock and blanking passthrough to board pins
    assign VGA_CLK     = clk_25;
    assign VGA_BLANK_N = blank_n_int;
 
    // =========================================================================
    // Snake Game FSM
    // KEY[0]=right, KEY[1]=left, KEY[2]=up, KEY[3]=down (all active-low)
    // blank_n is passed in so the FSM can gate rendering and collision
    // detection correctly against the visible scan area
    // =========================================================================
    snake_fsm u_snake (
        .clk_25    (clk_25),
        .reset_n   (reset_n),
        .game_tick (game_tick),
        .key_right (KEY[0]),
        .key_left  (KEY[1]),
        .key_up    (KEY[2]),
        .key_down  (KEY[3]),
        .counter_x (counter_x),
        .counter_y (counter_y),
        .pixel_x   (pixel_x),
        .pixel_y   (pixel_y),
        .blank_n   (blank_n_int),
        .vga_r     (vga_r_int),
        .vga_g     (vga_g_int),
        .vga_b     (vga_b_int),
        .score     (score_wire),
        .dbg_wall  (dbg_wall_wire),
        .dbg_self  (dbg_self_wire)
    );
 
    // =========================================================================
    // VGA RGB Output
    // The game FSM already drives black during blanking, but we gate here
    // as a belt-and-suspenders safety net to guarantee no colour bleeds
    // through into the blanking interval regardless of FSM state.
    // =========================================================================
    assign VGA_R = blank_n_int ? vga_r_int : 8'h00;
    assign VGA_G = blank_n_int ? vga_g_int : 8'h00;
    assign VGA_B = blank_n_int ? vga_b_int : 8'h00;
 
    // =========================================================================
    // Score Display
    // HEX0 = units digit, HEX1 = tens digit
    // HEX2-5 are blanked (all segments off)
    // =========================================================================
    score_display u_score (
        .score     (score_wire),
        .hex_tens  (HEX1),
        .hex_units (HEX0)
    );
 
    hex_blank u_hex2 (.hex_out(HEX2));
    hex_blank u_hex3 (.hex_out(HEX3));
    hex_blank u_hex4 (.hex_out(HEX4));
    hex_blank u_hex5 (.hex_out(HEX5));
 
    // =========================================================================
    // Debug LED Assignments
    // LEDR[0] = wall collision fired this tick
    // LEDR[1] = self collision fired this tick
    // LEDR[9:2] tied low to avoid undriven output warnings
    // =========================================================================
    assign LEDR[0]   = dbg_wall_wire;
    assign LEDR[1]   = dbg_self_wire;
    assign LEDR[9:2] = 8'b0;
 
endmodule