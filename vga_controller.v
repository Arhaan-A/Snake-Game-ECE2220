// =============================================================================
// vga_controller.v
// VGA Controller using counter-based architecture
// Generates standard 640x480 @ 60Hz VGA timing signals
// Outputs raw counters for pattern generation and pixel coordinates
// for game element rendering
// =============================================================================
module vga_controller (
    input  wire        clk_25,     // 25 MHz pixel clock
    input  wire        reset_n,    // Active-low reset
    output reg         h_sync,     // Horizontal sync (active-low)
    output reg         v_sync,     // Vertical sync (active-low)
    output reg         blank_n,    // Blanking signal (high = visible area)
    output reg         sync_n,     // Composite sync (tied low, not used)
    output reg  [9:0]  counter_x,  // Raw horizontal counter for pattern gen
    output reg  [9:0]  counter_y,  // Raw vertical counter for pattern gen
    output reg  [9:0]  pixel_x,    // Visible pixel X coordinate (0-639)
    output reg  [9:0]  pixel_y     // Visible pixel Y coordinate (0-479)
);

    // =========================================================================
    // Horizontal Counter (0-799)
    // Full line = 96 sync + 48 back porch + 640 active + 16 front porch
    // =========================================================================
    reg [9:0] h_count;

    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n)
            h_count <= 10'd0;
        else if (h_count < 10'd799)
            h_count <= h_count + 10'd1;
        else
            h_count <= 10'd0;
    end

    // =========================================================================
    // Vertical Counter (0-524)
    // Full frame = 2 sync + 33 back porch + 480 active + 10 front porch
    // Increments once per full horizontal line
    // =========================================================================
    reg [9:0] v_count;

    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n)
            v_count <= 10'd0;
        else if (h_count == 10'd799) begin
            if (v_count < 10'd524)
                v_count <= v_count + 10'd1;
            else
                v_count <= 10'd0;
        end
    end

    // =========================================================================
    // Horizontal Sync - active-low pulse for first 96 pixels of each line
    // Reset initializes to inactive state (high) to avoid false sync on startup
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n)
            h_sync <= 1'b1;     // Inactive state is high (active-low sync)
        else
            h_sync <= (h_count < 10'd96) ? 1'b0 : 1'b1;
    end

    // =========================================================================
    // Vertical Sync - active-low pulse for first 2 lines of each frame
    // Reset initializes to inactive state (high) to avoid false sync on startup
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n)
            v_sync <= 1'b1;     // Inactive state is high (active-low sync)
        else
            v_sync <= (v_count < 10'd2) ? 1'b0 : 1'b1;
    end

    // =========================================================================
    // Visible Area Detection
    // Active region starts after sync + back porch on both axes:
    // Horizontal: 96 sync + 48 back porch = active from 144 to 783 (640px)
    // Vertical:   2 sync  + 33 back porch = active from 35  to 514 (480px)
    // =========================================================================
    wire visible = (h_count >= 10'd144 && h_count <= 10'd783 &&
                    v_count >= 10'd35  && v_count <= 10'd514);

    // =========================================================================
    // Registered Output Assignments
    // All outputs registered on clk_25 to maintain consistent pipeline latency
    // pixel_x/y are zeroed during blanking to prevent out-of-range rendering
    // =========================================================================
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n) begin
            blank_n   <= 1'b0;
            counter_x <= 10'd0;
            counter_y <= 10'd0;
            pixel_x   <= 10'd0;
            pixel_y   <= 10'd0;
            sync_n    <= 1'b0;
        end else begin
            blank_n   <= visible ? 1'b1 : 1'b0;
            counter_x <= h_count;
            counter_y <= v_count;
            // Subtract porch offsets to give 0-based pixel coordinates
            pixel_x   <= visible ? (h_count - 10'd144) : 10'd0;
            pixel_y   <= visible ? (v_count - 10'd35)  : 10'd0;
            sync_n    <= 1'b0;  // Composite sync not used, held low
        end
    end

endmodule
