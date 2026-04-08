// =============================================================================
// snake_fsm.v
// Snake game logic: movement, collision, food spawning, and VGA rendering.
//
// Architecture overview
// ---------------------
// Game state (head/body positions, score, FSM state) lives entirely in its
// own grid-coordinate registers. These registers are only ever updated on the
// slow game_tick pulse, keeping game logic completely decoupled from the VGA
// pixel clock.
//
// VGA rendering runs on every clk_25 cycle. It reads the game-state registers
// and maps each incoming pixel coordinate to a colour. Crucially, rendering
// decisions and collision detection NEVER use pixel_x/pixel_y as a proxy for
// the snake head position; pixel_x/pixel_y are used solely to identify which
// grid cell the VGA beam is currently drawing, so that the correct colour can
// be selected. This is the key architectural separation that prevents the
// blanking-interval (0,0) artefact from triggering false wall/self hits.
//
// Collision detection compares the snake's next head position (computed from
// the game-state head register and the buffered direction) against wall
// boundaries and stored body-segment coordinates. This check is performed
// combinatorially and its result is only acted upon at the next game_tick.
// =============================================================================
 
module snake_fsm (
    input  wire        clk_25,
    input  wire        reset_n,
    input  wire        game_tick,
    input  wire        key_right, key_left, key_up, key_down,
    input  wire [9:0]  counter_x,  // Raw horizontal VGA counter (0-799), used for pattern rendering
    input  wire [9:0]  counter_y,  // Raw vertical VGA counter   (0-524), used for pattern rendering
    input  wire [9:0]  pixel_x,    // Visible pixel X (0-639), used for cell mapping during rendering only
    input  wire [9:0]  pixel_y,    // Visible pixel Y (0-479), used for cell mapping during rendering only
    input  wire        blank_n,    // High = VGA beam is in the visible area; gates all rendering output
    output reg  [7:0]  vga_r,
    output reg  [7:0]  vga_g,
    output reg  [7:0]  vga_b,
    output reg  [6:0]  score,
 
    // Debug outputs - routed to LEDs in snake_top
    output wire        dbg_wall,
    output wire        dbg_self
);
 
    // =========================================================================
    // Game Parameters
    // =========================================================================
    parameter GRID_W  = 40;     // Grid width  in cells (includes border walls)
    parameter GRID_H  = 30;     // Grid height in cells (includes border walls)
    parameter CELL    = 16;     // Pixel size of each grid cell (16x16 pixels)
    parameter MAX_LEN = 64;     // Maximum snake length; must be a power of 2 so
                                // that circular-buffer masking with & (MAX_LEN-1)
                                // works correctly without a modulo operation
 
    // FSM states encoded as 2-bit Gray code to reduce output glitching
    // on state transitions (only one bit changes at a time)
    parameter IDLE      = 2'b00;  // Waiting for first keypress to start game
    parameter RUNNING   = 2'b01;  // Normal gameplay
    parameter EATEN     = 2'b11;  // Snake just ate food; grow on next tick
    parameter GAME_OVER = 2'b10;  // Collision detected; freeze display
 
    // Direction encoding
    parameter RIGHT = 2'b00;
    parameter LEFT  = 2'b01;
    parameter UP    = 2'b10;
    parameter DOWN  = 2'b11;
 
    // 24-bit RGB colour constants
    parameter [23:0] COL_BG      = 24'h1A1A2E;  // Dark navy background
    parameter [23:0] COL_GRID    = 24'h16213E;  // Slightly lighter grid line colour
    parameter [23:0] COL_SNAKE_H = 24'h00FF88;  // Bright green snake head
    parameter [23:0] COL_SNAKE_B = 24'h00CC66;  // Darker green snake body
    parameter [23:0] COL_FOOD    = 24'hFF4444;  // Red food pellet
    parameter [23:0] COL_BORDER  = 24'hE0E0E0;  // Light grey border wall
 
    // =========================================================================
    // Register Declarations
    // =========================================================================
    reg [1:0] state;    // Current FSM state
    reg [1:0] cur_dir;  // Direction the snake is currently moving
    reg [1:0] next_dir; // Buffered next direction from most recent keypress
 
    // Snake body stored as a circular buffer of grid-cell coordinates.
    // head_ptr always points to the most recently written head entry.
    // The tail entry is at index (head_ptr - snake_len + 1) mod MAX_LEN.
    // Because MAX_LEN is a power of two, masking with (MAX_LEN-1) implements
    // the modulo without any division hardware.
    reg [5:0] snake_x [0:MAX_LEN-1];
    reg [5:0] snake_y [0:MAX_LEN-1];
    reg [5:0] snake_len; // Current number of occupied cells in the buffer
    reg [5:0] head_ptr;  // Circular-buffer index of the current head
 
    // Food pellet grid position
    reg [5:0] food_x;
    reg [5:0] food_y;
 
    // Internal score register; the output port is updated from this each cycle
    // via a separate registered assignment to keep the output glitch-free
    reg [6:0] score_reg;
 
    // 16-bit Galois LFSR used for pseudo-random food placement.
    // Taps at bits 15, 14, 12, 3 produce a maximal-length sequence of 65535.
    reg [15:0] lfsr;
 
    // Two-stage synchroniser shift registers for each button (active-low).
    // Stage [0] is the raw sampled input; stage [1] is the stable output.
    reg [1:0] btn_r, btn_l, btn_u, btn_d;
    // Previous stable level, used to detect falling edges (button presses)
    reg btn_r_old, btn_l_old, btn_u_old, btn_d_old;
 
    // Loop-variable integers for synthesis-unrollable for-loops
    integer col_i;
    integer body_i;
    integer init_i;
 
    // =========================================================================
    // LFSR - Pseudo-random number generator for food placement
    // Runs on every clk_25 cycle so the output changes ~25 million times per
    // second, giving effectively random values at the moment food is consumed.
    // Taps at positions 15, 14, 12, 3 (Galois configuration).
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n)
            lfsr <= 16'hACE1;   // Non-zero seed (an all-zero LFSR locks up)
        else
            lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[14] ^ lfsr[12] ^ lfsr[3]};
    end
 
    // =========================================================================
    // Debug signal assignments
    // wall_hit and self_hit are declared further below; the assign statements
    // are placed here so the port wiring is visible near the top of the module.
    // =========================================================================
    assign dbg_wall = wall_hit;
    assign dbg_self = self_hit;
 
    // =========================================================================
    // Button Synchroniser - prevents metastability on asynchronous button inputs
    // Each button is passed through a 2-stage shift register clocked on clk_25.
    // After two cycles the stable value in [1] is safe to use as game input.
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n) begin
            // Initialise to 1 (unpressed) because buttons are active-low
            btn_r <= 2'b11; btn_l <= 2'b11;
            btn_u <= 2'b11; btn_d <= 2'b11;
            btn_r_old <= 1'b1; btn_l_old <= 1'b1;
            btn_u_old <= 1'b1; btn_d_old <= 1'b1;
        end else begin
            // Shift new raw sample into LSB; stable synchronised value rises to MSB
            btn_r <= {btn_r[0], key_right};
            btn_l <= {btn_l[0], key_left};
            btn_u <= {btn_u[0], key_up};
            btn_d <= {btn_d[0], key_down};
            // Capture previous stable value for edge detection on the next cycle
            btn_r_old <= btn_r[1];
            btn_l_old <= btn_l[1];
            btn_u_old <= btn_u[1];
            btn_d_old <= btn_d[1];
        end
    end
 
    // Falling-edge detect: press = 1 -> 0 transition (active-low buttons)
    wire key_r_press = (btn_r[1] == 1'b0 && btn_r_old == 1'b1);
    wire key_l_press = (btn_l[1] == 1'b0 && btn_l_old == 1'b1);
    wire key_u_press = (btn_u[1] == 1'b0 && btn_u_old == 1'b1);
    wire key_d_press = (btn_d[1] == 1'b0 && btn_d_old == 1'b1);
    wire any_key     = key_r_press || key_l_press || key_u_press || key_d_press;
 
    // =========================================================================
    // Direction Buffer
    // Latches the most recent valid keypress into next_dir.
    // Illegal 180-degree reversals are blocked (e.g. pressing LEFT while
    // moving RIGHT would immediately reverse the snake into itself).
    // next_dir is committed to cur_dir at the start of each game_tick so that
    // a direction change pressed between ticks is never missed or doubled.
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n) begin
            next_dir <= RIGHT;
        end else begin
            if (state == RUNNING || state == IDLE) begin
                if (key_r_press && cur_dir != LEFT)  next_dir <= RIGHT;
                if (key_l_press && cur_dir != RIGHT) next_dir <= LEFT;
                if (key_u_press && cur_dir != DOWN)  next_dir <= UP;
                if (key_d_press && cur_dir != UP)    next_dir <= DOWN;
            end
        end
    end
 
    // =========================================================================
    // Head Position Wires - combinatorial read from the circular buffer
    // These are wires, not registers, so they always reflect the current
    // head_ptr immediately, with no one-cycle pipeline lag. A registered
    // version would be stale for the entire cycle following a head_ptr update,
    // causing next_x, next_y, and all collision checks to use the wrong
    // position for a full game tick.
    // =========================================================================
    wire [5:0] head_x = snake_x[head_ptr];
    wire [5:0] head_y = snake_y[head_ptr];
 
    // =========================================================================
    // Next Head Position - combinatorial
    // Computes the cell the head will occupy on the next game_tick.
    // Uses 7-bit arithmetic so that underflow (LEFT at x=0) produces 127
    // rather than wrapping within 6 bits; the wall-hit check then catches
    // any value outside [1, GRID_W-2] x [1, GRID_H-2].
    // =========================================================================
    reg [6:0] next_x, next_y;
    always @(*) begin
        next_x = {1'b0, head_x};
        next_y = {1'b0, head_y};
        case (cur_dir)
            RIGHT: next_x = {1'b0, head_x} + 7'd1;
            LEFT:  next_x = {1'b0, head_x} - 7'd1;  // Underflows to 7'h7F if at 0
            UP:    next_y = {1'b0, head_y} - 7'd1;  // Underflows to 7'h7F if at 0
            DOWN:  next_y = {1'b0, head_y} + 7'd1;
        endcase
    end
 
    // =========================================================================
    // Collision Detection
    //
    // All collision logic operates entirely on game-state registers (head_x,
    // head_y, snake_x[], snake_y[]) and the derived next_x/next_y values.
    // pixel_x and pixel_y are never used here. During the blanking interval
    // pixel_x/pixel_y are driven to (0,0) by the VGA controller, and if
    // collision were based on those signals it would fire a spurious wall hit
    // on every single scan line. By keeping collision purely in grid-coordinate
    // space and only sampling the result at game_tick, this problem cannot occur.
    // =========================================================================
 
    // Wall hit: playable cells are 1..GRID_W-2 horizontally and 1..GRID_H-2
    // vertically. Cells 0 and GRID_W-1 / GRID_H-1 are the drawn border walls.
    // Underflow (LEFT at x=1 -> next_x=0) and overflow (RIGHT at x=38 ->
    // next_x=39) are both caught correctly by these boundary comparisons.
    wire wall_hit = (next_x == 7'd0)          ||  // Hit left border
                    (next_x >= 7'd39) ||  // Hit right border
                    (next_y == 7'd0)          ||  // Hit top border
                    (next_y >= 7'd29);   // Hit bottom border
 
    // Food hit: next head position coincides with the food cell
    wire food_hit = (next_x[5:0] == food_x) && (next_y[5:0] == food_y);
 
    // Self collision: walk the circular buffer backwards from the head,
    // comparing each stored body segment to next_x/next_y.
    // Start at offset 1 to skip the head itself.
    // Stop one before the tail (col_i < snake_len - 1) because the tail cell
    // will have vacated that position by the time the head arrives there.
    reg self_hit;
    always @(*) begin
        self_hit = 1'b0;
        for (col_i = 1; col_i < MAX_LEN; col_i = col_i + 1) begin
            if (col_i < snake_len - 1) begin
                if (snake_x[(head_ptr - col_i) & (MAX_LEN-1)] == next_x[5:0] &&
                    snake_y[(head_ptr - col_i) & (MAX_LEN-1)] == next_y[5:0]) begin
                    self_hit = 1'b1;
                end
            end
        end
    end
 
    // Combined collision flag consumed by FSM and datapath
    wire collision = wall_hit || self_hit;
 
    // =========================================================================
    // FSM State Register
    // Controls game flow: IDLE -> RUNNING <-> EATEN, RUNNING -> GAME_OVER
    // Any state transitions to IDLE when reset_n de-asserts.
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n)
            state <= IDLE;
        else begin
            case (state)
                // Idle: display the board but do not move the snake.
                // Transition to RUNNING on the first keypress.
                IDLE: begin
                    if (any_key) state <= RUNNING;
                end
 
                // Running: advance the snake on each game_tick.
                // A collision ends the game; eating food grows the snake.
                RUNNING: begin
                    if (game_tick) begin
                        if (collision)     state <= GAME_OVER;
                        else if (food_hit) state <= EATEN;
                    end
                end
 
                // Eaten: single-cycle state that grows the snake, then
                // immediately returns to RUNNING on the following cycle.
                EATEN: begin
                    state <= RUNNING;
                end
 
                // Game Over: hold until the player resets with SW[0].
                // The reset_n branch at the top of this always block handles
                // the actual return to IDLE; nothing needs to be done here.
                GAME_OVER: begin
                end
            endcase
        end
    end
 
    // =========================================================================
    // Game Datapath
    // Handles snake movement, growth, score, and food respawning.
    // Only updated on game_tick (inside RUNNING) or on the single EATEN cycle.
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n) begin
            // Place a 3-cell snake horizontally in the centre of the grid.
            // Indices 0-2 hold the initial body; head_ptr = 2 means snake_x[2]
            // is the head. The snake faces RIGHT so it moves toward x=22 first.
            head_ptr  <= 6'd2;
            snake_len <= 6'd3;
            cur_dir   <= RIGHT;
            score_reg <= 7'd0;
 
            snake_x[0] <= 6'd19; snake_y[0] <= 6'd14; // Tail
            snake_x[1] <= 6'd20; snake_y[1] <= 6'd14; // Body
            snake_x[2] <= 6'd21; snake_y[2] <= 6'd14; // Head
 
            // Pre-fill unused buffer slots with a safe interior cell (1, 1).
            // Using (0,0) here would cause the self-collision loop to fire
            // immediately on startup because the wall also uses cell 0.
            for (init_i = 3; init_i < MAX_LEN; init_i = init_i + 1) begin
                snake_x[init_i] <= 6'd1;
                snake_y[init_i] <= 6'd1;
            end
 
            // Place initial food away from the snake's starting position
            food_x <= 6'd30;
            food_y <= 6'd15;
        end else begin
            case (state)
                // IDLE: No datapath updates; game state is frozen at reset values
                IDLE: begin
                end
 
                // RUNNING: Advance the snake by one cell on each game_tick
                RUNNING: begin
                    if (game_tick && !collision && !food_hit) begin
                        cur_dir  <= next_dir;       // Commit buffered direction
                        head_ptr <= head_ptr + 6'd1; // Advance head pointer
 
                        // Write the new head position into the next buffer slot.
                        // The mask (MAX_LEN-1) wraps the index, implementing the
                        // circular buffer without division hardware.
                        snake_x[(head_ptr + 6'd1) & (MAX_LEN-1)] <= next_x[5:0];
                        snake_y[(head_ptr + 6'd1) & (MAX_LEN-1)] <= next_y[5:0];
 
                        // The tail implicitly advances because head_ptr increases
                        // while snake_len stays the same, shifting the window
                        // forward through the circular buffer by one position.
                    end
                end
 
                // EATEN: Grow the snake by placing the new head directly onto
                // the food cell. snake_len increases so the tail does NOT move
                // this tick, giving the snake one extra cell of length.
                EATEN: begin
                    cur_dir  <= next_dir;
                    head_ptr <= head_ptr + 6'd1;
                    snake_x[(head_ptr + 6'd1) & (MAX_LEN-1)] <= food_x;
                    snake_y[(head_ptr + 6'd1) & (MAX_LEN-1)] <= food_y;
                    if (snake_len < MAX_LEN) snake_len <= snake_len + 6'd1;
                    if (score_reg  < 7'd99)  score_reg  <= score_reg  + 7'd1;
 
                    // Sample LFSR bits to generate the new food position.
                    // Modulo introduces a small bias but is acceptable here.
                    // lfsr[5:0]  -> X axis;  lfsr[11:6] -> Y axis
                    food_x <= (lfsr[5:0]  % (GRID_W - 2'd2));
                    food_y <= (lfsr[11:6] % (GRID_H - 2'd2));
                end
 
                // GAME_OVER: All state frozen; wait for SW[0] reset
                GAME_OVER: begin
                end
            endcase
        end
    end
 
    // =========================================================================
    // Score Output Register
    // Registered separately from score_reg so the score output port never
    // shows a combinatorial glitch mid-cycle as score_reg is being updated.
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n)
            score <= 7'd0;
        else
            score <= score_reg;
    end
 
    // =========================================================================
    // VGA Rendering - Grid-cell to colour mapping
    //
    // pixel_x and pixel_y (valid only when blank_n is high) are divided by
    // CELL (16) to produce the grid-cell indices cell_x and cell_y. Because
    // CELL is a power of two, division is a simple right-shift: pixel_x[9:4]
    // is equivalent to pixel_x / 16 with no remainder hardware needed.
    //
    // The is_* signals compare cell_x/cell_y against stored game-state
    // coordinates to decide what is being drawn at the current pixel location.
    // These comparisons are safe during blanking because the output is gated
    // by the blank_n check at the top of the colour-select always block, so
    // any spurious (0,0) values from the VGA controller during blanking are
    // masked before they can reach the VGA output pins.
    // =========================================================================
    wire [5:0] cell_x = pixel_x[9:4]; // Horizontal grid cell index (0-39)
    wire [5:0] cell_y = pixel_y[9:4]; // Vertical   grid cell index (0-29)
 
    // Border: the outermost row and column on each edge
    wire is_wall = (cell_x == 6'd0)        || (cell_x == 6'd39) ||
                   (cell_y == 6'd0)        || (cell_y == 6'd29);
 
    // Head: current pixel cell matches the stored head position
    wire is_head = (cell_x == snake_x[head_ptr]) &&
                   (cell_y == snake_y[head_ptr]);
 
    // Food: current pixel cell matches the food pellet position
    wire is_food = (cell_x == food_x) && (cell_y == food_y);
 
    // Body: current pixel cell matches any body segment behind the head.
    // Walks backwards through the circular buffer from the head (offset 1)
    // to the tail (offset snake_len-1), the same traversal order used by
    // the self-collision check above.
    reg is_body;
    always @(*) begin
        is_body = 1'b0;
        for (body_i = 1; body_i < MAX_LEN; body_i = body_i + 1) begin
            if (body_i < snake_len) begin
                if (snake_x[(head_ptr - body_i) & (MAX_LEN-1)] == cell_x &&
                    snake_y[(head_ptr - body_i) & (MAX_LEN-1)] == cell_y) begin
                    is_body = 1'b1;
                end
            end
        end
    end
 
    // =========================================================================
    // RGB Output - Combinatorial colour selection
    // Evaluated every pixel clock cycle; blank_n gates all output to black
    // during the horizontal and vertical blanking intervals, preventing any
    // game-element colour from appearing outside the visible frame area.
    // Priority within the visible area: wall > head > body > food > background
    // =========================================================================
    always @(*) begin
        // Drive black during blanking (VGA beam outside visible area).
        // This is the primary gate that prevents pixel_x/pixel_y == (0,0)
        // during blanking from producing visible artefacts on screen.
        if (!blank_n) begin
            vga_r = 8'd0;
            vga_g = 8'd0;
            vga_b = 8'd0;
        end else begin
            case (state)
                // IDLE: Show the border with a dark checkerboard interior.
                // counter_x[4] and counter_y[4] toggle every 16 raw scan
                // pixels, producing a 16-cell-wide checker pattern without
                // any division. XOR of the two bits selects the tile colour.
                IDLE: begin
                    if (is_wall) begin
                        vga_r = COL_BORDER[23:16];
                        vga_g = COL_BORDER[15:8];
                        vga_b = COL_BORDER[7:0];
                    end else begin
                        if ((counter_x[4] ^ counter_y[4]) == 1'b1) begin
                            vga_r = 8'h22; vga_g = 8'h22; vga_b = 8'h44;
                        end else begin
                            vga_r = 8'h11; vga_g = 8'h11; vga_b = 8'h33;
                        end
                    end
                end
 
                // RUNNING / EATEN: Full gameplay rendering.
                // Priority: wall > head > body > food > background grid
                RUNNING, EATEN: begin
                    if (is_wall) begin
                        vga_r = COL_BORDER[23:16];
                        vga_g = COL_BORDER[15:8];
                        vga_b = COL_BORDER[7:0];
                    end else if (is_head) begin
                        vga_r = COL_SNAKE_H[23:16];
                        vga_g = COL_SNAKE_H[15:8];
                        vga_b = COL_SNAKE_H[7:0];
                    end else if (is_body) begin
                        vga_r = COL_SNAKE_B[23:16];
                        vga_g = COL_SNAKE_B[15:8];
                        vga_b = COL_SNAKE_B[7:0];
                    end else if (is_food) begin
                        vga_r = COL_FOOD[23:16];
                        vga_g = COL_FOOD[15:8];
                        vga_b = COL_FOOD[7:0];
                    end else begin
                        // Background with subtle grid lines every 16 pixels.
                        // counter bit 3 is 0 for 8 consecutive raw scan pixels,
                        // so checking either counter[3] == 0 draws a 1-pixel-wide
                        // line at every cell boundary (every 8th raw pixel).
                        if ((counter_x[3] == 1'b0) || (counter_y[3] == 1'b0)) begin
                            vga_r = COL_GRID[23:16];
                            vga_g = COL_GRID[15:8];
                            vga_b = COL_GRID[7:0];
                        end else begin
                            vga_r = COL_BG[23:16];
                            vga_g = COL_BG[15:8];
                            vga_b = COL_BG[7:0];
                        end
                    end
                end
 
                // GAME_OVER: Red tint overlay signals death to the player.
                // Snake body turns red, walls turn solid red, background
                // goes dark red. Player must toggle SW[0] to restart.
                GAME_OVER: begin
                    if (is_head || is_body) begin
                        vga_r = 8'hFF; vga_g = 8'h44; vga_b = 8'h44;
                    end else if (is_wall) begin
                        vga_r = 8'hFF; vga_g = 8'h00; vga_b = 8'h00;
                    end else begin
                        vga_r = 8'h44; vga_g = 8'h00; vga_b = 8'h00;
                    end
                end
 
                // Default: black for any undefined state encoding
                default: begin
                    vga_r = 8'd0; vga_g = 8'd0; vga_b = 8'd0;
                end
            endcase
        end
    end
 
endmodule