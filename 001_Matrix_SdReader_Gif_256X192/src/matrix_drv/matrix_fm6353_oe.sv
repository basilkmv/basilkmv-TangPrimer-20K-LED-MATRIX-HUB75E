module matrix_fm6353_oe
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

localparam PWM_EN               = 4;
localparam PWM_N                = 138;
localparam PWM_DIS              = PWM_EN + PWM_N;
localparam CLK_PERIOD           = PWM_DIS + 10;// 8 bit

localparam ADR_WIDTH            = $clog2(N_LINES_ON_CHIP);


assign OE = clk & out_en;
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
            OFF:       if(start) state <= ON;
            ON:        if(stop)  state <= FINISHING;
            FINISHING: if(line_cnt == N_LINES_ON_CHIP-1 && clk_cnt == CLK_PERIOD - 1) state <= OFF; 
        endcase
end 

reg [7:0] clk_cnt = 0;
reg out_en;
reg [ADR_WIDTH-1:0] line_cnt = 0;

always @(posedge clk) begin
    case(state)
        OFF: begin 
            clk_cnt <= 0;
            out_en <= 0;
            line_cnt <= 0;
        end
        ON,FINISHING: begin
            clk_cnt <= clk_cnt +1'b1;
            if(clk_cnt == CLK_PERIOD - 1) begin
                clk_cnt <= 0;
                out_en <= 0;
                line_cnt <= line_cnt + 1'b1;
            end
        end
    endcase
    if(clk_cnt == PWM_EN-1)
        out_en <= 1'b1;
    if(clk_cnt == PWM_DIS-1)
        out_en <= 1'b0;
end
endmodule