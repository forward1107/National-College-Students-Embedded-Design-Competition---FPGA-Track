// 对 EC11 的 A/B 相位与按键同步、消抖，再输出方向和按下脉冲。
`timescale 1ns / 1ps

// EC11 user encoder: synchronized A/B/D inputs with joint debounce and
// full quadrature decoding.  The A/B pair is filtered as one two-bit phase;
// filtering the channels independently can briefly create a diagonal phase
// and make a knob appear to jump or reverse when its contacts bounce.
module ec11_input #(
    parameter integer CLK_FREQ = 50_000_000,
    // 400 us is long enough to reject ordinary EC11 contact bounce while
    // allowing a fast turn (roughly 2.5 kHz phase bandwidth).
    parameter integer ROTARY_FILTER_US = 400,
    parameter integer BUTTON_FILTER_US = 1000,
    parameter integer DETENT_EDGES = 4,
    parameter integer REVERSE = 0
)(
    input wire clk,
    input wire rst_n,
    input wire a,
    input wire b,
    input wire d,
    output reg next_pulse,
    output reg prev_pulse,
    output reg press_pulse
);
    localparam integer AB_FILTER = ((CLK_FREQ / 1000) * ROTARY_FILTER_US / 1000 < 1)
                                 ? 1 : (CLK_FREQ / 1000) * ROTARY_FILTER_US / 1000;
    localparam integer D_FILTER = ((CLK_FREQ / 1000) * BUTTON_FILTER_US / 1000 < 1)
                                ? 1 : (CLK_FREQ / 1000) * BUTTON_FILTER_US / 1000;

    (* ASYNC_REG = "TRUE" *) reg [2:0] meta = 3'b111, sync = 3'b111;
    reg [1:0] ab_candidate = 2'b00;
    reg [1:0] ab_stable = 2'b00;
    reg [1:0] previous = 2'b00;
    reg [31:0] ab_count = 0, count_d = 0;
    reg phase_initialized = 1'b0;
    reg d_stable = 1'b1;
    reg [1:0] sync_valid = 2'b00;
    reg signed [3:0] travel_signed = 0;

    // Decode a single accepted phase transition.  A diagonal transition is
    // ignored and the reference is re-synchronised to the new phase, so a
    // missed edge cannot leave the decoder producing a stream of false steps.
    task automatic accept_phase;
        input [1:0] phase;
        reg signed [3:0] t;
        begin
            t = travel_signed;
            case ({previous, phase})
                // B leads A: 11 -> 01 -> 00 -> 10 -> 11.
                4'b1101, 4'b0100, 4'b0010, 4'b1011: begin
                    if (t == DETENT_EDGES-1) begin
                        if (REVERSE == 0) next_pulse <= 1'b1;
                        else prev_pulse <= 1'b1;
                        t = 0;
                    end else if (t < DETENT_EDGES) t = t + 1'b1;
                end
                // Reverse phase sequence.
                4'b1110, 4'b1000, 4'b0001, 4'b0111: begin
                    if (t == -(DETENT_EDGES-1)) begin
                        if (REVERSE == 0) prev_pulse <= 1'b1;
                        else next_pulse <= 1'b1;
                        t = 0;
                    end else if (t > -DETENT_EDGES) t = t - 1'b1;
                end
                // Two-bit jump or an impossible transition: lose only the
                // partial detent, then start cleanly from the new phase.
                default: t = 0;
            endcase
            travel_signed <= t;
            previous <= phase;
        end
    endtask

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            meta <= 3'b111;
            sync <= 3'b111;
            ab_candidate <= 2'b00;
            ab_stable <= 2'b00;
            previous <= 2'b00;
            ab_count <= 0;
            count_d <= 0;
            phase_initialized <= 1'b0;
            d_stable <= 1'b1;
            sync_valid <= 2'b00;
            travel_signed <= 0;
            next_pulse <= 1'b0;
            prev_pulse <= 1'b0;
            press_pulse <= 1'b0;
        end else begin
            meta <= {d,b,a};
            sync <= meta;
            sync_valid <= {sync_valid[0],1'b1};
            next_pulse <= 1'b0;
            prev_pulse <= 1'b0;
            press_pulse <= 1'b0;

            // Two synchronizer clocks must pass before the first A/B phase
            // is accepted.  The first stable phase becomes the reference;
            // therefore power-up at 00, 01, 10, or 11 never creates a step.
            if (sync_valid[1]) begin
                if (sync[1:0] != ab_candidate) begin
                    ab_candidate <= sync[1:0];
                    ab_count <= 1;
                end else if (ab_count < AB_FILTER) begin
                    ab_count <= ab_count + 1'b1;
                end else if (!phase_initialized) begin
                    // Also initialize when the first phase happens to equal
                    // the reset value (00); otherwise power-up in 00 would
                    // never generate the initial reference event.
                    ab_stable <= ab_candidate;
                    previous <= ab_candidate;
                    travel_signed <= 0;
                    ab_count <= 0;
                    phase_initialized <= 1'b1;
                end else if (ab_stable != ab_candidate) begin
                    ab_stable <= ab_candidate;
                    ab_count <= 0;
                    accept_phase(ab_candidate);
                end
            end

            // The push switch remains independently debounced and active
            // low.  It clears the volatile arm-position target in v22.
            if (sync[2] == d_stable) begin
                count_d <= 0;
            end else if (count_d < D_FILTER) begin
                count_d <= count_d + 1'b1;
            end else begin
                d_stable <= sync[2];
                count_d <= 0;
                if (!sync[2]) press_pulse <= 1'b1;
            end
        end
    end
endmodule

