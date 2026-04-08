// clk_divider.v
// Divides the 50 MHz board oscillator by 2 to produce a 25 MHz pixel clock.
// A toggle flip-flop changes state on every rising edge of clk_50, producing
// a 50 % duty-cycle square wave at exactly half the input frequency.

module clk_divider (
    input  wire clk_50,  // 50 MHz system clock from board oscillator
    input  wire reset_n, // Active-low reset
    output reg  clk_25   // 25 MHz pixel clock output
);
 
    always @(posedge clk_50 or negedge reset_n) begin
        if (!reset_n)
            clk_25 <= 1'b0;   // Hold low during reset
        else
            clk_25 <= ~clk_25; // Toggle every cycle: 50 MHz / 2 = 25 MHz
    end
 
endmodule
 