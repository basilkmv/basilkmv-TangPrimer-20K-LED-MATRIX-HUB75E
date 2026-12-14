module top(
    input               I_clk,   
    input               I_rst_n, // KEY1
    input               I_key,   // Пауза / Старт воспроизведения

    // Matrix 0 (верхняя: x=0..255, y=0..63)
    output wire[4:0]    O_line_0,
    output wire         O_oe_0,
    output wire         O_le_0,
    output wire[2:0]    O_rgb0_0,
    output wire[2:0]    O_rgb1_0,
    output wire         O_clk_0,

    // Matrix 1 (нижняя: x=0..255, y=64..127)
    output wire[4:0]    O_line_1,
    output wire         O_oe_1,
    output wire         O_le_1,
    output wire[2:0]    O_rgb0_1,
    output wire[2:0]    O_rgb1_1,
    output wire         O_clk_1,

    // Matrix 3 (нижняя: x=0..255, y=64..127)
    output wire[4:0]    O_line_2,
    output wire         O_oe_2,
    output wire         O_le_2,
    output wire[2:0]    O_rgb0_2,
    output wire[2:0]    O_rgb1_2,
    output wire         O_clk_2,

    // DDR3
    output [14-1:0]     ddr_addr,
    output [3-1:0]      ddr_bank,
    output              ddr_cs,
    output              ddr_ras,
    output              ddr_cas,
    output              ddr_we,
    output              ddr_clk,
    output              ddr_clk_n,
    output              ddr_cke,
    output              ddr_odt,
    output              ddr_reset_n,
    output [2-1:0]      ddr_dm,
    inout  [16-1:0]     ddr_dq,
    inout  [2-1:0]      ddr_dqs,
    inout  [2-1:0]      ddr_dqs_n,

    // LED
    output [1:0]        O_led,

    // SD CARD
    output wire         O_sdclk,
    inout               IO_sdcmd,
    input  wire         I_sddat0,
    input  wire         I_sddat1,
    input  wire         I_sddat2,
    input  wire         I_sddat3  
);

parameter MATRIX_WIDTH  = 256;
parameter MATRIX_HIGHT  = 64;
parameter DISP_WIDTH    = 256;
parameter DISP_HIGHT    = MATRIX_HIGHT * 3; // 128 строк

parameter PIXEL_WIDTH   = 16;
parameter TOTAL_FRAMES  = 57;//250;
parameter MAX_FRAMES    = 256;
parameter TARGET_FPS    = 15;
parameter CLK_X1_FREQ   = 85_050_000;

localparam FRAME_ADR_W        = $clog2(MAX_FRAMES);
localparam DATA_WIDTH         = PIXEL_WIDTH;
localparam MEM_READ_ADR_WIDTH = $clog2(MATRIX_WIDTH * 32);
localparam TICKS_PER_FRAME    = CLK_X1_FREQ / TARGET_FPS;

wire clk = I_clk;
wire memory_clk;
wire clk_x1;
wire matrix_clk;
wire pll_lock;
wire ddr_init;
wire ddr_rst;

// Безопасный сброс после захвата PLL
reg [15:0] rst_cnt = 16'd0;
always @(posedge I_clk or negedge I_rst_n) begin
    if (!I_rst_n)
        rst_cnt <= 16'd0;
    else if (!pll_lock)
        rst_cnt <= 16'd0;
    else if (rst_cnt != 16'hFFFF)
        rst_cnt <= rst_cnt + 16'd1;
end

wire rst_n     = (rst_cnt == 16'hFFFF);
wire sys_rst_n = ddr_init & (~ddr_rst);

// ===================================================
// Логика переключения кадров с заданным FPS
// ===================================================
wire                   sd_load_done;
wire [FRAME_ADR_W:0]   sd_loaded_frames;
reg  [FRAME_ADR_W-1:0] read_frame_adr;
reg  [31:0]            fps_cnt;

reg [1:0]  key_sync;
reg [20:0] deb_cnt;
reg        key_stable;
reg        key_stable_prev;
reg        play_en;

always @(posedge clk_x1) begin
    if (!sys_rst_n) begin
        key_sync        <= 2'b11;
        deb_cnt         <= 21'd0;
        key_stable      <= 1'b1;
        key_stable_prev <= 1'b1;
        play_en         <= 1'b1;
    end else begin
        key_sync        <= {key_sync[0], I_key};
        key_stable_prev <= key_stable;

        if (key_sync != key_stable) begin
            if (deb_cnt >= 21'd1_700_000) begin
                key_stable <= key_sync[0];
                deb_cnt    <= 21'd0;
            end else begin
                deb_cnt <= deb_cnt + 21'd1;
            end
        end else begin
            deb_cnt <= 21'd0;
        end

        if (!key_stable && key_stable_prev)
            play_en <= ~play_en;
    end
end

always @(posedge clk_x1) begin
    if (!sys_rst_n) begin
        fps_cnt        <= 32'd0;
        read_frame_adr <= 0;
    end else if (sd_load_done && play_en) begin
        if (fps_cnt >= TICKS_PER_FRAME - 1) begin
            fps_cnt <= 32'd0;
            if (read_frame_adr + 1'b1 >= TOTAL_FRAMES)
                read_frame_adr <= 0;
            else
                read_frame_adr <= read_frame_adr + 1'b1;
        end else begin
            fps_cnt <= fps_cnt + 32'd1;
        end
    end
end

// ===================================================
// Последовательный контроллер загрузки кадров в 3 матрицы
// 1. Матрица 0 (y = 0..63)
// 2. Матрица 1 (y = 64..127)
// 3. Матрица 2 (y = 128..191)
// ===================================================
wire busy_0, busy_1, busy_2;
wire read_en_0, read_en_1, read_en_2;
wire read_y_0,  read_y_1, ready_y_2;
wire [MEM_READ_ADR_WIDTH-1:0] mem_read_adr_0, mem_read_adr_1, mem_read_adr_2;

reg start_0, start_1, start_2;
//reg active_matrix; // 0: Матрица 0, 1: Матрица 1
enum logic [1:0] {
    MATRIX_0, //00
    MATRIX_1, //01
    MATRIX_2  //10  
} active_matrix;

enum logic [1:0] {
    M_IDLE,
    M_LOAD_0,
    M_LOAD_1,
    M_LOAD_2
} m_state;

always @(posedge matrix_clk or negedge sys_rst_n) begin
    if (!sys_rst_n) begin
        m_state       <= M_IDLE;
        start_0       <= 1'b0;
        start_1       <= 1'b0;
        start_2       <= 1'b0;
        active_matrix <= MATRIX_0;
    end else begin
        start_0 <= 1'b0;
        start_1 <= 1'b0;
        start_2 <= 1'b0;

        case (m_state)
            M_IDLE: begin
                if (sd_load_done) begin
                    active_matrix <= MATRIX_0;
                    start_0       <= 1'b1;
                    m_state       <= M_LOAD_0;
                end
            end

            M_LOAD_0: begin
                if (!start_0 && !busy_0) begin
                    active_matrix <= MATRIX_1;
                    start_1       <= 1'b1;
                    m_state       <= M_LOAD_1;
                end
            end

            M_LOAD_1: begin
                if (!start_1 && !busy_1) begin
                    active_matrix <=  MATRIX_2;
                    start_2       <= 1'b1;
                    m_state       <= M_LOAD_2;
                end
            end

            M_LOAD_2: begin
                if (!start_2 && !busy_2) begin
                    active_matrix <= MATRIX_0;
                    start_0       <= 1'b1;
                    m_state       <= M_LOAD_0;
                end
            end

            default: m_state <= M_IDLE;
        endcase
    end
end

// ===================================================
// Мультиплексирование 2 общих буферов чтения
// ===================================================
wire read_y;
wire read_en;
wire read_buff_ready;
wire [$clog2(MATRIX_HIGHT/2)-1:0] read_y_adr;
wire [$clog2(MATRIX_WIDTH)-1:0]   read_x_adr;

wire [DATA_WIDTH-1:0] read_data_top;
wire [DATA_WIDTH-1:0] read_data_low;

wire [MEM_READ_ADR_WIDTH-1:0] active_mem_adr = active_matrix == MATRIX_0 ? mem_read_adr_0 : 
                                               active_matrix == MATRIX_1 ? mem_read_adr_1 :
                                               mem_read_adr_2;                 

assign read_y     = active_matrix == MATRIX_0 ? read_y_0  : 
                    active_matrix == MATRIX_1 ? read_y_1  :
                    read_y_2;
assign read_en    = active_matrix == MATRIX_0 ? read_en_0 :
                    active_matrix == MATRIX_1 ? read_en_1 :
                    read_en_2;
assign read_y_adr = active_mem_adr[MEM_READ_ADR_WIDTH-1:$clog2(MATRIX_WIDTH)];
assign read_x_adr = active_mem_adr[$clog2(MATRIX_WIDTH)-1:0];

wire buff_ready_0 = (active_matrix == MATRIX_0) && read_buff_ready;
wire buff_ready_1 = (active_matrix == MATRIX_1) && read_buff_ready;
wire buff_ready_2 = (active_matrix == MATRIX_2) && read_buff_ready;


// Матрица №0: y = 0..63
matrix_icnd1065_drv #(
    .MATRIX_WIDTH (MATRIX_WIDTH),
    .MATRIX_HIGHT (MATRIX_HIGHT),
    .PIXEL_WIDTH  (PIXEL_WIDTH)
) matrix_drv_inst_0 (
    .clk               (matrix_clk),
    .rstn              (sys_rst_n),
    .I_frame_start     (start_0),
    .O_mem_busy        (busy_0),
    .O_mem_read_en     (read_en_0),
    .O_mem_read_line   (read_y_0),
    .I_mem_buff_ready  (buff_ready_0),
    .mem_read_adr      (mem_read_adr_0),
    .mem_read_top_data (read_data_top),
    .mem_read_low_data (read_data_low),
    .matix_line        (O_line_0),
    .matrix_clk        (O_clk_0),
    .matrix_oe         (O_oe_0),
    .matrix_le         (O_le_0),
    .matrix_rgb0       (O_rgb0_0),
    .matrix_rgb1       (O_rgb1_0)
);

// Матрица №1: y = 64..127
matrix_fm6353_drv #(
    .MATRIX_WIDTH (MATRIX_WIDTH),
    .MATRIX_HIGHT (MATRIX_HIGHT),
    .PIXEL_WIDTH  (PIXEL_WIDTH)
) matrix_drv_inst_1 (
    .clk               (matrix_clk),
    .rstn              (sys_rst_n),
    .I_frame_start     (start_1),
    .O_mem_busy        (busy_1),
    .O_mem_read_en     (read_en_1),
    .O_mem_read_line   (read_y_1),
    .I_mem_buff_ready  (buff_ready_1),
    .mem_read_adr      (mem_read_adr_1),
    .mem_read_top_data (read_data_top),
    .mem_read_low_data (read_data_low),
    .matix_line        (O_line_1),
    .matrix_clk        (O_clk_1),
    .matrix_oe         (O_oe_1),
    .matrix_le         (O_le_1),
    .matrix_rgb0       (O_rgb0_1),
    .matrix_rgb1       (O_rgb1_1)
);

// Матрица №3: y = 128..191
matrix_dp3364s_drv #(
    .MATRIX_WIDTH (MATRIX_WIDTH),
    .MATRIX_HIGHT (MATRIX_HIGHT),
    .PIXEL_WIDTH  (PIXEL_WIDTH)
) matrix_drv_inst_2 (
    .clk               (matrix_clk),
    .rstn              (sys_rst_n),
    .I_frame_start     (start_2),
    .O_mem_busy        (busy_2),
    .O_mem_read_en     (read_en_2),
    .O_mem_read_line   (read_y_2),
    .I_mem_buff_ready  (buff_ready_2),
    .mem_read_adr      (mem_read_adr_2),
    .mem_read_top_data (read_data_top),
    .mem_read_low_data (read_data_low),
    .matix_line        (O_line_2),
    .matrix_clk        (O_clk_2),
    .matrix_oe         (O_oe_2),
    .matrix_le         (O_le_2),
    .matrix_rgb0       (O_rgb0_2),
    .matrix_rgb1       (O_rgb1_2)
);

// ===================================================
// SD Frame Loader (загрузка кадров XSIZExYSYZE с SD в DDR3)
// ===================================================
wire write_y;
wire write_en;
wire write_buff_ready;
wire [FRAME_ADR_W-1:0]        write_frame_adr;
wire [$clog2(DISP_HIGHT)-1:0] write_y_adr;
wire [$clog2(DISP_WIDTH)-1:0] write_x_adr;
wire [DATA_WIDTH-1:0]         write_data;

sd_frame_writer #(
    .WIDTH        (DISP_WIDTH),
    .HIGHT        (DISP_HIGHT),
    .DATA_WIDTH   (PIXEL_WIDTH),
    .TOTAL_FRAMES (TOTAL_FRAMES),
    .MAX_FRAMES   (MAX_FRAMES)
) sd_frame_writer_inst (
    .clk              (clk_x1),
    .rstn             (sys_rst_n),
    .ddr_init         (ddr_init),
    .write_buff_ready (write_buff_ready),
    .write_frame_adr  (write_frame_adr),
    .write_y          (write_y),
    .y_adr            (write_y_adr),
    .write_en         (write_en),
    .x_adr            (write_x_adr),
    .data             (write_data),
    .O_load_done      (sd_load_done),
    .O_loaded_frames  (sd_loaded_frames),
    .O_sdclk          (O_sdclk),
    .IO_sdcmd         (IO_sdcmd),
    .I_sddat0         (I_sddat0),
    .I_sddat1         (I_sddat1),
    .I_sddat2         (I_sddat2),
    .I_sddat3         (I_sddat3)
);

// ===================================================
// Memory Controller (объём кадра DISP_WIDTH x DISP_HIGHT)
// ===================================================
mem_controller #(
    .DATA_WIDTH (PIXEL_WIDTH),
    .X_SIZE     (DISP_WIDTH),
    .Y_SIZE     (DISP_HIGHT),
    .MAX_FRAMES (MAX_FRAMES)
) mem_controller_instant (
    .clk             (clk),
    .memory_clk      (memory_clk),
    .pll_lock        (pll_lock),
    .rst_n           (rst_n),
    .ddr_init        (ddr_init),
    .clk_x1          (clk_x1),

    .write_frame_adr (write_frame_adr),
    .write_y         (write_y),
    .write_y_adr     (write_y_adr),
    .write_buff_ready(write_buff_ready),
    .write_x_adr     (write_x_adr),
    .write_en        (write_en),
    .write_data      (write_data),

    .read_frame_adr  (read_frame_adr),
    .read_matrix_sel (active_matrix),
    .read_y          (read_y),
    .read_y_adr      (read_y_adr),
    .read_buff_ready (read_buff_ready),
    .read_x_adr      (read_x_adr),
    .read_en         (read_en),
    .read_data_top   (read_data_top),
    .read_data_low   (read_data_low),

    .ddr_rst         (ddr_rst),
    .O_ddr_addr      (ddr_addr),
    .O_ddr_ba        (ddr_bank),
    .O_ddr_cs_n      (ddr_cs),
    .O_ddr_ras_n     (ddr_ras),
    .O_ddr_cas_n     (ddr_cas),
    .O_ddr_we_n      (ddr_we),
    .O_ddr_clk       (ddr_clk),
    .O_ddr_clk_n     (ddr_clk_n),
    .O_ddr_cke       (ddr_cke),
    .O_ddr_odt       (ddr_odt),
    .O_ddr_reset_n   (ddr_reset_n),
    .O_ddr_dqm       (ddr_dm),
    .IO_ddr_dq       (ddr_dq),
    .IO_ddr_dqs      (ddr_dqs),
    .IO_ddr_dqs_n    (ddr_dqs_n)
);
// ===================================================
// LED индикация
// ===================================================
assign O_led[1] = sd_load_done;
led_blink #(.PERIOD(1)) led0_blink_inst (
    .clk (clk_x1),
    .led (O_led[0])
);
// ===================================================
// Clocking
// ===================================================
wire matrix_clkX2;
Gowin_rPLL pll (
    .clkout (memory_clk),
    .lock   (pll_lock),
    .clkin  (clk),
    .reset  (~I_rst_n)
);
CLKDIV #(
    .DIV_MODE ("4"),
    .GSREN    ("false")
) clock_div_0 (
    .CLKOUT (matrix_clk),
    .HCLKIN (clk_x1),
    .RESETN (pll_lock),
    .CALIB  (1'b1)
);



endmodule