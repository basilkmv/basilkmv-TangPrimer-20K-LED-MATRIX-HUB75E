module matrix_fm6353_drv
#(
    parameter MATRIX_WIDTH = 128,
    parameter MATRIX_HIGHT = 64,
    parameter PIXEL_WIDTH = 16,
    parameter BRIGHTNESS  = 0

)
(
    input wire                                  clk,
    input wire                                  rstn,
    input wire                                  I_frame_start,      // Запрос на обновление кадра
    output wire                                 O_mem_busy,         // 1: драйвер занимает шину памяти (ожидание конца S-PWM или запись)

    output                                      O_mem_read_en,
    output                                      O_mem_read_line,
    input                                       I_mem_buff_ready,

    output wire [PIXEL_ADR_WIDTH-1:0]           mem_read_adr,
    input  wire [PIXEL_WIDTH-1:0]               mem_read_top_data,
    input  wire [PIXEL_WIDTH-1:0]               mem_read_low_data,
   
    output wire [4:0]                           matix_line,         // A,B,C,D,E
    output wire                                 matrix_clk,         // DCLK
    output wire                                 matrix_oe,          // GCLK
    output wire                                 matrix_le,          // LATCH 
    output wire [2:0]                           matrix_rgb0,        // R0, G0 and B0 pins - Top part of matrix
    output wire [2:0]                           matrix_rgb1         // R1, G1 and B1 pins - Low part of matrix
);

//Chip's parameters
localparam RESULUTION           = 16;    //16-bit on pixel (grayscale)      
localparam N_LINES_ON_CHIP      = 32;    //number line on any out of chip(ICND1065 - 32)
localparam N_COLUMN_ON_CHIP     = 16;    //number out of chip (16)
localparam N_CFG                = 4;
//Matrix's parameters 
localparam N_CHIPS              = MATRIX_WIDTH/N_COLUMN_ON_CHIP;
localparam N_PIXEL_ON_CHIP      = N_LINES_ON_CHIP*N_COLUMN_ON_CHIP;

localparam CHIP_CNT_WIDTH       = $clog2(N_CHIPS);
localparam OUT_CNT_WIDTH        = $clog2(N_COLUMN_ON_CHIP);
localparam LINE_ON_CHIP_WIDTH   = $clog2(N_LINES_ON_CHIP);
localparam PIXEL_ADR_WIDTH      = $clog2(MATRIX_WIDTH*N_LINES_ON_CHIP);

localparam CLK_ON_WRITE         = 16*N_CHIPS;
localparam CLK_ON_WRITE_W       = $clog2(CLK_ON_WRITE);

localparam N_WRITE_ON_LINE      = N_COLUMN_ON_CHIP;
localparam N_WRITE_ON_LINE_W    = $clog2(N_WRITE_ON_LINE);

localparam N_WRITE              = N_LINES_ON_CHIP * N_COLUMN_ON_CHIP;
localparam N_WRITE_W            = $clog2(N_WRITE);

localparam N_CFG_W              = $clog2(N_CFG);
localparam BIT_CNT_W            = $clog2(RESULUTION);

localparam cfgLatLo             = (CLK_ON_WRITE - 1);
localparam dataLatHi            = (CLK_ON_WRITE - 1) - 1;
localparam dataLatLo            = (CLK_ON_WRITE - 1);
          
reg read_next_line;
reg read_pixel_en;
reg [1:0] buff_ready_sync;
reg       wait_ack;

assign O_mem_read_line = read_next_line;
assign O_mem_read_en   = read_pixel_en;

always_ff @(posedge clk) begin
    if (!rstn)
        buff_ready_sync <= 2'b00;
    else
        buff_ready_sync <= {buff_ready_sync[0], I_mem_buff_ready};
end
wire data_ready = buff_ready_sync[1];

typedef struct packed{
    logic [15:0] r;
    logic [15:0] g;
    logic [15:0] b;
    logic [CLK_ON_WRITE_W-1:0] lat;   
} cfgRegType;

//green blue
localparam logic [15:0] BR = (BRIGHTNESS == 0) ? 16'h00f0 : // 10%
                             (BRIGHTNESS == 1) ? 16'H0200 : // 50%
                                                16'h03ff;  // 100% (по умолчанию)
//red 
localparam logic [15:0] BR_RED = (BRIGHTNESS == 0) ? 16'h00fe : // 10%
                             (BRIGHTNESS == 1) ? 16'H0200 : // 50%
                                                 16'h03ff;  // 100% (по умолчанию)


localparam cfgRegType cfgRegs[N_CFG] = '{
   '{r: 16'H1fb8, g: 16'H1fb8, b: 16'H1fb8, lat: dataLatLo - 4}, //0 
   '{r: 16'H4000|BR_RED, g: 16'H4800|BR, b: 16'H4000|BR, lat: dataLatLo - 6}, //1 britnetgh[9:0]
   '{r: 16'H60d6, g: 16'H60d6, b: 16'H60d6, lat: dataLatLo - 8}, //2
   '{r: 16'H0a70, g: 16'H0a70, b: 16'H0a70, lat: dataLatLo - 10} //3
};

enum logic[2:0]{
    S_IDEL,
    S_CMD,
    S_CFG,
    S_DATA,
    S_WATING
} state, nextState;

/* matrix CLK */
assign matrix_clk = ~clk;   
/*___________ */

logic [CLK_ON_WRITE_W-1:0] clkCnt;
logic [N_WRITE_W-1:0]      dataWriteCnt;
logic [N_CFG_W-1:0]        cfgCnt;

logic lat;
logic update_req;
logic pwm_cycle_finished;
logic pwm_start;
logic pwm_stop;

assign O_mem_busy = (state != S_IDEL) || I_frame_start || update_req;
assign pwm_start  = (state == S_DATA);
assign pwm_stop   = (state == S_IDEL) && (I_frame_start || update_req);

always_ff @(posedge clk) begin
    if (!rstn) begin
        update_req <= 1'b0;
    end else begin
        if (state == S_IDEL && I_frame_start)
            update_req <= 1'b1;
        else if (state != S_IDEL)
            update_req <= 1'b0;
    end
end

always_ff @(posedge clk) begin
    if(!rstn) begin
        state          <= S_IDEL;
        clkCnt         <= 0;
        dataWriteCnt   <= 0;
        cfgCnt         <= 0;
        read_pixel_en  <= 1'b0;
        read_next_line <= 1'b0;
        wait_ack       <= 1'b0;
    end
    else begin
        if(read_next_line == 1'b1)
           read_next_line <= 1'b0;

        case(state)
            S_IDEL: begin 
                clkCnt   <= 0;
                wait_ack <= 1'b0;
                if((I_frame_start || update_req) && pwm_cycle_finished) 
                    state <= S_CMD; 
            end
            S_CMD: begin
                clkCnt <= clkCnt + 1'b1;    
                if(clkCnt == 63) begin
                    clkCnt <= 0;
                    state  <= S_CFG;
                end
            end
            S_CFG: begin
                clkCnt <= clkCnt + 1'b1;    
                if(clkCnt == cfgLatLo) begin
                    clkCnt         <= 0;
                    state          <= S_WATING;
                    read_next_line <= 1'b1;
                    wait_ack       <= 1'b1; 

                    if (cfgCnt == N_CFG - 1)
                        cfgCnt <= 0;
                    else
                        cfgCnt <= cfgCnt + 1'b1;
                end
                if(clkCnt == cfgLatLo-1)
                    read_pixel_en <= 1'b1;
            end
            S_DATA: begin
                clkCnt <= clkCnt + 1'b1;    
                if(clkCnt == dataLatLo) begin
                    clkCnt       <= 0;
                    dataWriteCnt <= dataWriteCnt + 1'b1;
                    if (dataWriteCnt == N_WRITE-1) begin
                        dataWriteCnt  <= 0;   
                        state         <= S_IDEL;
                        read_pixel_en <= 1'b0;
                    end else if (dataWriteCnt[N_WRITE_ON_LINE_W-1:0] == N_WRITE_ON_LINE-1) begin
                        state          <= S_WATING;
                        read_next_line <= 1'b1;
                        wait_ack       <= 1'b1; 
                    end
                end
            end
            S_WATING: begin
                if (wait_ack) begin
                    if (!data_ready)
                        wait_ack <= 1'b0;
                end else if (data_ready) begin
                    state <= S_DATA;
                end
            end
        endcase
    end
end
/*___________*/

/* lat generator */
assign matrix_le = lat;

logic [CLK_ON_WRITE_W-1:0] cfgLatHi;
assign cfgLatHi = cfgRegs[cfgCnt].lat; 

always_ff @(posedge clk) begin
    if(!rstn)
        lat <= 0;
    else
    case(state)
        S_IDEL:
            lat <= lat;
        S_CMD:
            case(clkCnt)
                'd1:  lat <= 1'b1; // Pre cmd up
                'd15: lat <= 1'b0; // Pre cmd down 

                'd19: lat <= 1'b1; // On 12 lat up
                'd31: lat <= 1'b0; // On 12 lat down
           
                'd44: lat <= 1'b1; // Vsync 3 up
                'd47: lat <= 1'b0; // down

                'd49: lat <= 1'b1; // Pre cmd up   
                'd63: lat <= 1'b0; // Pre cmd down  
                default: lat <= lat;
            endcase
        S_CFG: 
            case(clkCnt)
                cfgLatHi: lat <= 1'b1;
                cfgLatLo: lat <= 1'b0;    
                default:  lat <= lat;
            endcase
        S_DATA:
            case(clkCnt)
                dataLatHi: lat <= 1'b1;
                dataLatLo: lat <= 1'b0;    
                default:   lat <= lat;
            endcase
    endcase
end
/*___________*/

/* memory address generator */
logic [CHIP_CNT_WIDTH-1:0]     chips_cnt;
logic [OUT_CNT_WIDTH-1:0]      outs_cnt;
logic [LINE_ON_CHIP_WIDTH-1:0] line_cnt;
logic [BIT_CNT_W-1:0]          bit_cnt;

assign mem_read_adr = {line_cnt[LINE_ON_CHIP_WIDTH-1:0], chips_cnt[CHIP_CNT_WIDTH-1:0], outs_cnt[OUT_CNT_WIDTH-1:0]};

always @(posedge clk) begin
    if(!rstn) begin
        outs_cnt  <= 0;
        chips_cnt <= 0;
        line_cnt  <= 0;
        bit_cnt   <= 0;
    end
    else begin
        if (state == S_DATA) begin
            bit_cnt <= bit_cnt + 1'b1;
            if(bit_cnt == RESULUTION-1) begin
                bit_cnt   <= 0;
                chips_cnt <= chips_cnt + 1'b1;
                if(chips_cnt == N_CHIPS-1) begin
                    chips_cnt <= 0;
                    outs_cnt  <= outs_cnt + 1'b1;
                    if (outs_cnt == N_COLUMN_ON_CHIP-1) begin
                        outs_cnt <= 0;
                        line_cnt <= line_cnt + 1'b1;
                    end
                end
            end
        end
        else if (state != S_WATING) begin
            bit_cnt   <= 0; 
            chips_cnt <= 0;
            outs_cnt  <= 0;
            line_cnt  <= 0;
        end
    end
end  
/*___________*/

/* rgb top & low output generator */
logic [2:0] rgb_top_o;
logic [2:0] rgb_low_o;

assign matrix_rgb0 = rgb_top_o;
assign matrix_rgb1 = rgb_low_o;

logic [15:0] cfg_r, cfg_g, cfg_b;
logic [15:0] r0_16, g0_16, b0_16;
logic [15:0] r1_16, g1_16, b1_16;
logic [3:0]  bitNum;

assign bitNum = 4'd15 - bit_cnt;
assign cfg_r  = cfgRegs[cfgCnt].r,
       cfg_g  = cfgRegs[cfgCnt].g,
       cfg_b  = cfgRegs[cfgCnt].b;

rgb565_to_rgb rgb565_to_rgb_inst0 (
    mem_read_top_data,
    r0_16,
    g0_16,
    b0_16
);

rgb565_to_rgb rgb565_to_rgb_inst1 (
    mem_read_low_data,
    r1_16,
    g1_16,
    b1_16
);

always_comb begin
    case(state)
        S_IDEL, S_CMD, S_WATING: begin
            rgb_top_o = 3'b000;
            rgb_low_o = 3'b000;
        end
        S_CFG: begin
            rgb_top_o[0] = cfg_r[~clkCnt];
            rgb_low_o[0] = cfg_r[~clkCnt];
            rgb_top_o[1] = cfg_g[~clkCnt];
            rgb_low_o[1] = cfg_g[~clkCnt];
            rgb_top_o[2] = cfg_b[~clkCnt];
            rgb_low_o[2] = cfg_b[~clkCnt];
        end
        S_DATA: begin
            rgb_top_o[0] = r0_16[bitNum];
            rgb_top_o[1] = g0_16[bitNum];
            rgb_top_o[2] = b0_16[bitNum];
            rgb_low_o[0] = r1_16[bitNum];
            rgb_low_o[1] = g1_16[bitNum];
            rgb_low_o[2] = b1_16[bitNum];
        end
        default: begin
            rgb_top_o = 3'b000;
            rgb_low_o = 3'b000;
        end
    endcase
end
//___________/
/*
oe
*/
matrix_fm6353_oe #(.N_LINES_ON_CHIP(N_LINES_ON_CHIP))
    matrix_oe_inst(
        .clk                (clk),
        .rstn               (rstn),
        .start              (pwm_start),
        .stop               (pwm_stop),
        .pwm_cycle_finished (pwm_cycle_finished),
        .ADDR               (matix_line),
        .OE                 (matrix_oe)
);
/*___________*/
endmodule
