module matrix_dp3364s_oe
#(
    parameter N_LINES_ON_CHIP = 32
)
(
    input clk,
    input rstn,
    input start,
    input stop,

    output logic pwm_cycle_finished,
    output logic [ADR_WIDTH-1:0]     ADDR,
    output logic OE
);

localparam PULS_DELAY           = 4;
localparam FIRST_PULS           = 12 + PULS_DELAY;
localparam SECOND_PULS          = 4 + PULS_DELAY;
localparam PWM_HI               = PULS_DELAY;
localparam CLK_PERIOD           = 200;

localparam ADR_WIDTH            = $clog2(N_LINES_ON_CHIP);


assign OE = oe_o;
assign ADDR = line_cnt;
assign pwm_cycle_finished = state == OFF;

enum logic[1:0] {
    OFF,
    ON,
    FINISHING
} state;

always_ff @(posedge clk) begin
    if(!rstn)begin
        state <= OFF;
    end
    else
        case(state)
            OFF: if(start) state <= ON;
            ON:  if(stop) state <= FINISHING;
            FINISHING: if(line_cnt == N_LINES_ON_CHIP-1 && clk_cnt == CLK_PERIOD - 1) state <= OFF; 
        endcase
end 

reg [7:0] clk_cnt = 0;
reg [7:0] out_top = 0;
reg oe_o = 0;
reg [ADR_WIDTH-1:0] line_cnt = 0;

always @(posedge clk) begin
    case(state)
        OFF: begin 
            clk_cnt <= 0;
            out_top <= FIRST_PULS;
            oe_o <= 0;
            line_cnt <= 0;
        end
        ON,FINISHING: begin
            clk_cnt <= clk_cnt +1'b1;
            if(clk_cnt == CLK_PERIOD - 1) begin
                clk_cnt <= 0;
                out_top <= SECOND_PULS;
                oe_o <= 0;
                line_cnt <= line_cnt + 1'b1;
            end
        end
    endcase
    if(clk_cnt == PWM_HI)
        oe_o <= 1'b1;
    if(clk_cnt == out_top-1)
        oe_o <= 1'b0;
end
endmodule

