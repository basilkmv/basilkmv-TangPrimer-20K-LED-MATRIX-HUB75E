module mem_controller #(
    parameter DATA_WIDTH    = 16,
    parameter X_SIZE        = 256,
    parameter Y_SIZE        = 192, // Полная высота экрана (DISP_HIGHT = 192)
    parameter MAX_FRAMES    = 256
)(
    input                           clk,
    input                           memory_clk,
    input                           pll_lock,
    input                           rst_n,

    // Read interface (поочерёдно для Матриц 0, 1 и 2 через 2 общих буфера)
    input   [FRAME_ADR_W-1:0]       read_frame_adr,
    input   [1:0]                   read_matrix_sel, // 00: Матрица 0 (0..63), 01: Матрица 1 (64..127), 10: Матрица 2 (128..191)
    input                           read_y,
    input   [MATRIX_Y_ADR_W-1:0]    read_y_adr,      // 0..31 (индекс сканируемой строки в полуматрице)
    output  reg                     read_buff_ready,

    input                           read_en,
    input   [X_ADR_W-1:0]           read_x_adr,
    output  reg [DATA_WIDTH-1:0]    read_data_top,   // Верхняя полуматрица (0..31, 64..95 или 128..159)
    output  reg [DATA_WIDTH-1:0]    read_data_low,   // Нижняя полуматрица (32..63, 96..127 или 160..191)

    // Write interface (запись всего экрана 256x192)
    input   [FRAME_ADR_W-1:0]       write_frame_adr,
    input                           write_y,
    input   [Y_ADR_W-1:0]           write_y_adr,     // 0..191
    output                          write_buff_ready,

    input                           write_en,
    input   [X_ADR_W-1:0]           write_x_adr,
    input   [DATA_WIDTH-1:0]        write_data,

    output                          ddr_init,
    output                          clk_x1,

    // DDR3 Interface
    output                          ddr_rst,
    output [13:0]                   O_ddr_addr,
    output [2:0]                    O_ddr_ba,
    output                          O_ddr_cs_n,
    output                          O_ddr_ras_n,
    output                          O_ddr_cas_n,
    output                          O_ddr_we_n,
    output                          O_ddr_clk,
    output                          O_ddr_clk_n,
    output                          O_ddr_cke,
    output                          O_ddr_odt,
    output                          O_ddr_reset_n,
    output [1:0]                    O_ddr_dqm,
    inout  [15:0]                   IO_ddr_dq,
    inout  [1:0]                    IO_ddr_dqs,
    inout  [1:0]                    IO_ddr_dqs_n
);

localparam BL             = 8;
localparam WORD_W         = $clog2(BL);
localparam MEM_LEN        = X_SIZE / BL;          // 32 слова по 128 бит на одну строку
localparam MEM_ADR_W      = $clog2(MEM_LEN);
localparam DATA_128       = 128;

localparam Y_ADR_W        = $clog2(Y_SIZE);         // 8 бит для 192 строк (0..255)
localparam MATRIX_Y_ADR_W = 5;                      // 5 бит (0..31) для 1/32 сканирования
localparam X_ADR_W        = $clog2(X_SIZE);         // 8 бит для 256 пикселей
localparam FRAME_ADR_W    = $clog2(MAX_FRAMES);
localparam ADR_W          = Y_ADR_W + X_ADR_W;      // 16 бит на кадр
localparam FULL_ADR_W     = FRAME_ADR_W + ADR_W;

wire                        init_calib_complete;
wire                        cmd_ready;
wire                        cmd_en;
wire [2:0]                  cmd;
wire [27:0]                 adr;
wire [DATA_128-1:0]         rd_data;
wire                        rd_data_valid;
wire                        wr_data_rdy;
wire                        wr_data_end;
reg  [DATA_128-1:0]         wr_data;
wire                        wr_data_en;
wire                        burst   = 1'b1;
wire                        sr_req  = 1'b0;
wire                        ref_req = 1'b0;

assign ddr_init = init_calib_complete;

// ============================================================================
// RAM-буферы (1 буфер записи + 2 общих буфера чтения для всех 3 матриц)
// ============================================================================
reg [DATA_128-1:0] w_ram     [0:MEM_LEN-1];
reg [DATA_128-1:0] r_ram_top [0:MEM_LEN-1];
reg [DATA_128-1:0] r_ram_low [0:MEM_LEN-1];

wire [WORD_W-1:0] w_word_idx = write_x_adr[WORD_W-1:0];
wire [WORD_W-1:0] r_word_idx = read_x_adr[WORD_W-1:0];

always @(posedge clk_x1) begin
    if (write_en && write_buff_ready) begin
        w_ram[write_x_adr >> WORD_W][w_word_idx*DATA_WIDTH +: DATA_WIDTH] <= write_data;
    end
end

always @(posedge clk_x1) begin
    if (read_en && read_buff_ready) begin
        read_data_top <= r_ram_top[read_x_adr >> WORD_W][r_word_idx*DATA_WIDTH +: DATA_WIDTH];
        read_data_low <= r_ram_low[read_x_adr >> WORD_W][r_word_idx*DATA_WIDTH +: DATA_WIDTH];
    end
end

// ============================================================================
// FSM
// ============================================================================
typedef enum logic[1:0] {
    INIT,
    IDLE,
    READ,
    WRITE
} state_t;

state_t c_s, n_s;

always @(posedge clk_x1 or negedge rst_n) begin
    if (!rst_n)
        c_s <= INIT;
    else
        c_s <= n_s;
end

always_comb begin
    n_s = c_s;
    case (c_s)
        INIT:  n_s = init_calib_complete ? IDLE : INIT;
        IDLE: begin
            if (cmd_ready && wr_data_rdy && write_req)
                n_s = WRITE;
            else if (cmd_ready && read_req)
                n_s = READ;
            else
                n_s = IDLE;
        end
        READ:  n_s = read_complit ? IDLE : READ;
        WRITE: n_s = write_complit ? IDLE : WRITE;
        default: n_s = INIT;
    endcase
end

// ============================================================================
// READ PROCESS (чтение 2 строк за запрос: top и low для выбранной матрицы)
// ============================================================================
logic [MEM_ADR_W+1:0]   r_cmd_cnt;
logic [FULL_ADR_W-1:0]  r_adr;
logic                   r_en;
logic                   read_complit;
logic [MEM_ADR_W+1:0]   r_data_cnt;
logic                   read_req;
logic [1:0]             r_b_delay;

// Вычисление номера строки Y (0..191) для top и low полуматриц
wire [Y_ADR_W-1:0] matrix_y_base = {read_matrix_sel, 6'd0}; // 0, 64 или 128
wire [Y_ADR_W-1:0] read_y_top    = matrix_y_base + {3'd0, read_y_adr};
wire [Y_ADR_W-1:0] read_y_low    = matrix_y_base + {2'd0, 1'b1, read_y_adr}; // + 32

always @(posedge clk_x1 or negedge rst_n) begin
    if (!rst_n)
        read_buff_ready <= 1'b0;
    else
        read_buff_ready <= init_calib_complete && !read_req && (c_s != READ) && (r_b_delay == 2'b00);
end

always @(posedge clk_x1) begin
    if (!rst_n) begin
        read_req  <= 1'b0;
        r_b_delay <= 2'b00;
    end else begin
        r_b_delay <= {r_b_delay[0], read_y};
        if (r_b_delay == 2'b01)
            read_req <= 1'b1;
        if (c_s == READ)
            read_req <= 1'b0;
    end
end

always @(posedge clk_x1 or negedge rst_n) begin
    if (!rst_n) begin
        r_cmd_cnt <= 0;
        r_en      <= 0;
        r_adr     <= 0;
    end else begin
        if (c_s == READ && cmd_ready) begin
            if (r_cmd_cnt < MEM_LEN*2) begin
                if (r_cmd_cnt == 0)
                    r_adr <= {read_frame_adr, read_y_top, {X_ADR_W{1'b0}}}; // top: 0..31, 64..95 или 128..159
                else if (r_cmd_cnt == MEM_LEN)
                    r_adr <= {read_frame_adr, read_y_low, {X_ADR_W{1'b0}}}; // low: 32..63, 96..127 или 160..191
                else
                    r_adr <= r_adr + 4'd8;
                r_en      <= 1'b1;
                r_cmd_cnt <= r_cmd_cnt + 1'b1;
            end else begin
                r_en <= 1'b0;
            end
        end
        if (c_s != READ) begin
            r_cmd_cnt <= 0;
            r_en      <= 0;
        end
    end
end

always @(posedge clk_x1 or negedge rst_n) begin
    if (!rst_n) begin
        r_data_cnt   <= 0;
        read_complit <= 0;
    end else begin
        if (c_s == READ && rd_data_valid) begin
            if (r_data_cnt[MEM_ADR_W] == 1'b0)
                r_ram_top[r_data_cnt[MEM_ADR_W-1:0]] <= rd_data;
            else
                r_ram_low[r_data_cnt[MEM_ADR_W-1:0]] <= rd_data;

            if (r_data_cnt == MEM_LEN*2 - 1)
                read_complit <= 1'b1;
            else
                r_data_cnt <= r_data_cnt + 1'b1;
        end
        if (c_s != READ) begin
            r_data_cnt   <= 0;
            read_complit <= 0;
        end
    end
end

// ============================================================================
// WRITE PROCESS
// ============================================================================
logic [MEM_ADR_W:0]     w_cnt;
logic [FULL_ADR_W-1:0]  w_adr;
logic                   w_en;
logic                   write_complit;
logic                   write_req;
logic [1:0]             w_b_delay;

assign write_buff_ready = !(!init_calib_complete || write_req || c_s == WRITE);

always @(posedge clk_x1) begin
    if (!rst_n) begin
        write_req <= 1'b0;
        w_b_delay <= 2'b00;
    end else begin
        w_b_delay <= {w_b_delay[0], write_y};
        if (w_b_delay == 2'b01)
            write_req <= 1'b1;
        if (c_s == WRITE)
            write_req <= 1'b0;
    end
end

always @(posedge clk_x1 or negedge rst_n) begin
    if (!rst_n) begin
        w_cnt         <= 0;
        w_adr         <= 0;
        w_en          <= 0;
        write_complit <= 0;
        wr_data       <= 0;
    end else begin
        if (c_s == WRITE) begin
            if (cmd_ready && wr_data_rdy) begin
                if (w_cnt < MEM_LEN) begin
                    if (w_cnt == 0)
                        w_adr <= {write_frame_adr, write_y_adr, {X_ADR_W{1'b0}}};
                    else
                        w_adr <= w_adr + 4'd8;
                    wr_data <= w_ram[w_cnt];
w_en    <= 1'b1;
w_cnt   <= w_cnt + 1'b1;
end else begin
w_en          <= 0;
write_complit <= 1'b1;
end
end
end else begin
w_cnt         <= 0;
w_adr         <= 0;
w_en          <= 0;
write_complit <= 0;
end
end
end
assign cmd         = (c_s == WRITE) ? 3'b000 : 3'b001;
assign cmd_en      = (c_s == WRITE && cmd_ready && wr_data_rdy && w_en) ||
(c_s == READ  && cmd_ready && r_en);
assign wr_data_en  = (c_s == WRITE && cmd_ready && wr_data_rdy && w_en);
assign wr_data_end = wr_data_en;
assign adr         = {{(28-FULL_ADR_W){1'b0}}, {(c_s == READ) ? r_adr : w_adr}};
DDR3_Memory_Interface_Top u_ddr3 (
.clk                (clk),
.memory_clk         (memory_clk),
.pll_lock           (pll_lock),
.rst_n              (rst_n),
.cmd_ready          (cmd_ready),
.cmd                (cmd),
.cmd_en             (cmd_en),
.addr               (adr),
.wr_data_rdy        (wr_data_rdy),
.wr_data            (wr_data),
.wr_data_en         (wr_data_en),
.wr_data_end        (wr_data_end),
.wr_data_mask       (16'h0000),
.rd_data            (rd_data),
.rd_data_valid      (rd_data_valid),
.rd_data_end        (),
.sr_req             (sr_req),
.ref_req            (ref_req),
.sr_ack             (),
.ref_ack            (),
.init_calib_complete(init_calib_complete),
.clk_out            (clk_x1),
.burst              (burst),
.ddr_rst            (ddr_rst),
.O_ddr_addr         (O_ddr_addr),
.O_ddr_ba           (O_ddr_ba),
.O_ddr_cs_n         (O_ddr_cs_n),
.O_ddr_ras_n        (O_ddr_ras_n),
.O_ddr_cas_n        (O_ddr_cas_n),
.O_ddr_we_n         (O_ddr_we_n),
.O_ddr_clk          (O_ddr_clk),
.O_ddr_clk_n        (O_ddr_clk_n),
.O_ddr_cke          (O_ddr_cke),
.O_ddr_odt          (O_ddr_odt),
.O_ddr_reset_n      (O_ddr_reset_n),
.O_ddr_dqm          (O_ddr_dqm),
.IO_ddr_dq          (IO_ddr_dq),
.IO_ddr_dqs         (IO_ddr_dqs),
.IO_ddr_dqs_n       (IO_ddr_dqs_n)
);
endmodule