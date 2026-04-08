 
// game_clk_divider.v
// Divides the 25 MHz pixel clock down to a slow game-tick pulse for snake
// movement. Default parameterisation: 25,000,000 / 3,125,000 = 8 Hz,
// so the snake advances one grid cell eight times per second.
// Outputs a single clk_25-wide high pulse on game_tick each period.

module game_clk_divider #(
    parameter DIVISOR = 25'd3_125_000  // Tick rate = 25 MHz / DIVISOR
)(
    input  wire clk_25,    // 25 MHz input clock
    input  wire reset_n,   // Active-low reset
    output reg  game_tick  // Single-cycle high pulse at tick rate
);
 
    // Tick Counter
    // Counts from 0 to DIVISOR-1, then asserts game_tick for one cycle and
    // wraps back to 0. A 25-bit counter supports divisors up to 33,554,431,
    // giving a minimum achievable tick rate of ~0.75 Hz.

    reg [24:0] counter;
 
    always @(posedge clk_25 or negedge reset_n) begin
        if (!reset_n) begin
            counter   <= 25'd0;
            game_tick <= 1'b0;
        end else if (counter == DIVISOR - 25'd1) begin
            counter   <= 25'd0;  // Wrap counter to start next period
            game_tick <= 1'b1;   // Assert tick for exactly one clk_25 cycle
        end else begin
            counter   <= counter + 25'd1;
            game_tick <= 1'b0;   // Tick is low for all other cycles
        end
    end
 
endmodule