
// score_display.v
// Converts a 7-bit binary score (0-99) to two 7-segment display patterns.
// Uses combinatorial BCD conversion and active-low segment encoding.
// Tens digit is blanked when score is below 10 for a cleaner appearance.

module score_display (
    input  wire [6:0] score,    // Binary score input (0-99)
    output wire [6:0] hex_tens, // Tens digit 7-segment output
    output wire [6:0] hex_units // Units digit 7-segment output
);
 
    // BCD Conversion
    // Synthesis tools implement integer division/modulo on a constant as a
    // combinatorial lookup table, so no divider hardware is inferred.
    // bcd_tens == 0 when score < 10, which is used to blank the tens digit.

    wire [3:0] bcd_tens  = score / 4'd10;
    wire [3:0] bcd_units = score % 4'd10;
 
    // Tens Digit Decoder
    // Segment mapping: bit6=g, bit5=f, bit4=e, bit3=d, bit2=c, bit1=b, bit0=a
    // Active-low encoding: 0 = segment lit, 1 = segment off
    // The tens digit is fully blanked (7'b1111111) when score is 0-9 so
    // single-digit scores appear as a clean single character on HEX1.

    reg [6:0] seg_tens;
    always @(*) begin
        case (bcd_tens)
            4'd0:    seg_tens = 7'b1111111;   // Blank: score is 0-9, no tens digit needed
            4'd1:    seg_tens = ~7'b0000110;  // 1
            4'd2:    seg_tens = ~7'b1011011;  // 2
            4'd3:    seg_tens = ~7'b1001111;  // 3
            4'd4:    seg_tens = ~7'b1100110;  // 4
            4'd5:    seg_tens = ~7'b1101101;  // 5
            4'd6:    seg_tens = ~7'b1111101;  // 6
            4'd7:    seg_tens = ~7'b0000111;  // 7
            4'd8:    seg_tens = ~7'b1111111;  // 8
            4'd9:    seg_tens = ~7'b1101111;  // 9
            default: seg_tens = 7'b1111111;   // Blank for any out-of-range value
        endcase
    end
 
    
    // Units Digit Decoder
    // Always active; displays 0-9 for every possible score value.
    
    reg [6:0] seg_units;
    always @(*) begin
        case (bcd_units)
            4'd0:    seg_units = ~7'b0111111; // 0
            4'd1:    seg_units = ~7'b0000110; // 1
            4'd2:    seg_units = ~7'b1011011; // 2
            4'd3:    seg_units = ~7'b1001111; // 3
            4'd4:    seg_units = ~7'b1100110; // 4
            4'd5:    seg_units = ~7'b1101101; // 5
            4'd6:    seg_units = ~7'b1111101; // 6
            4'd7:    seg_units = ~7'b0000111; // 7
            4'd8:    seg_units = ~7'b1111111; // 8
            4'd9:    seg_units = ~7'b1101111; // 9
            default: seg_units = 7'b1111111;  // Blank for any out-of-range value
        endcase
    end
 
    assign hex_tens  = seg_tens;
    assign hex_units = seg_units;
 
endmodule
 
 

// hex_blank.v
// Drives all segments of a 7-segment display off.
// Used for unused HEX displays (HEX2-HEX5) to prevent garbage output.
// Active-low encoding: all 1s = all segments off.

module hex_blank (
    output wire [6:0] hex_out
);
    assign hex_out = 7'b1111111; // All segments off
endmodule