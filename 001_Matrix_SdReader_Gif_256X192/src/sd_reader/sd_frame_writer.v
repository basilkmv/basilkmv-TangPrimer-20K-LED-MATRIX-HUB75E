module sd_frame_writer #(
    parameter WIDTH        = 256,
    parameter HIGHT        = 128,
    parameter DATA_WIDTH   = 16,
    parameter TOTAL_FRAMES = 201,
    parameter MAX_FRAMES   = 256
) (
    input  wire                             clk,          // clk_x1 (85.05 МГц)
    input  wire                             rstn,
    input  wire                             ddr_init,

    // Интерфейс записи в mem_controller
    input  wire                             write_buff_ready,
    output reg  [$clog2(MAX_FRAMES)-1:0]    write_frame_adr,
    output reg                              write_y,
    output reg  [$clog2(HIGHT)-1:0]         y_adr,
    output reg                              write_en,
    output reg  [$clog2(WIDTH)-1:0]         x_adr,
    output reg  [DATA_WIDTH-1:0]            data,

    // Статус загрузки
    output reg                              O_load_done,
    output reg  [$clog2(MAX_FRAMES):0]      O_loaded_frames,

    // Пины SD-карты
    output wire                             O_sdclk,
    inout  wire                             IO_sdcmd,
    input  wire                             I_sddat0,
    input  wire                             I_sddat1,
    input  wire                             I_sddat2,
    input  wire                             I_sddat3
);

localparam FRAME_WORDS    = WIDTH * HIGHT;
localparam FRAME_SECTORS  = (FRAME_WORDS * 2) / 512;
localparam [31:0] TOTAL_SECTORS = TOTAL_FRAMES * FRAME_SECTORS;

wire        sd_rbusy;
wire        sd_rdone;
wire        sd_outen;
wire [8:0]  sd_outaddr;
wire [7:0]  sd_outbyte;

reg         sd_rstart;
reg         started_once;

sd_reader #(
    .CLK_DIV(3'd0) // 85.05 МГц / 6 = 14.175 МГц (максимальная стабильная скорость)
) u_sd_reader (
    .rstn     (rstn),
    .clk      (clk),
    .sdclk    (O_sdclk),
    .sdcmd    (IO_sdcmd),
    .sddat    ({I_sddat3, I_sddat2, I_sddat1, I_sddat0}),
    .card_stat(),
    .card_type(),
    .rstart   (sd_rstart),
    .rsector  (32'd0),
    .rnum     (TOTAL_SECTORS),
    .rbusy    (sd_rbusy),
    .rdone    (sd_rdone),
    .outen    (sd_outen),
    .outaddr  (sd_outaddr),
    .outbyte  (sd_outbyte)
);

// 1. Запуск однократного чтения всей анимации после инициализации DDR3
always @(posedge clk) begin
    if (!rstn) begin
        sd_rstart    <= 1'b0;
        started_once <= 1'b0;
        O_load_done  <= 1'b0;
    end else if (ddr_init && !O_load_done) begin
        if (sd_rdone) begin
            sd_rstart   <= 1'b0;
            O_load_done <= 1'b1;
        end else if (!started_once && !sd_rbusy) begin
            sd_rstart    <= 1'b1;
            started_once <= 1'b1;
        end else if (sd_rbusy) begin
            sd_rstart    <= 1'b0;
        end
    end
end

// 2. Потоковая распаковка байтов -> RGB565 -> DDR3 без пауз между кадрами
reg                             byte_toggle;
reg [7:0]                       low_byte_buf;
reg [$clog2(WIDTH)-1:0]         x_cnt;
reg [$clog2(HIGHT)-1:0]         y_cnt;
reg [$clog2(MAX_FRAMES)-1:0]    f_cnt;
reg                             line_flush_pending;
reg [$clog2(HIGHT)-1:0]         pending_y;
reg [$clog2(MAX_FRAMES)-1:0]    pending_f;

always @(posedge clk) begin
    if (!rstn) begin
        byte_toggle        <= 1'b0;
        low_byte_buf       <= 8'd0;
        write_en           <= 1'b0;
        x_adr              <= 0;
        y_adr              <= 0;
        write_frame_adr    <= 0;
        data               <= 0;
        write_y            <= 1'b0;
        x_cnt              <= 0;
        y_cnt              <= 0;
        f_cnt              <= 0;
        O_loaded_frames    <= 0;
        line_flush_pending <= 1'b0;
        pending_y          <= 0;
        pending_f          <= 0;
    end else begin
        write_en <= 1'b0;
        write_y  <= 1'b0;

        if (line_flush_pending && write_buff_ready) begin
            write_frame_adr    <= pending_f;
            y_adr              <= pending_y;
            write_y            <= 1'b1;
            line_flush_pending <= 1'b0;
        end

        if (sd_outen && !O_load_done) begin
            if (!byte_toggle) begin
                low_byte_buf <= sd_outbyte;
                byte_toggle  <= 1'b1;
            end else begin
                data        <= {sd_outbyte, low_byte_buf};
                x_adr       <= x_cnt;
                write_en    <= 1'b1;
                byte_toggle <= 1'b0;

                if (x_cnt == WIDTH - 1) begin
                    x_cnt              <= 0;
                    pending_y          <= y_cnt;
                    pending_f          <= f_cnt;
                    line_flush_pending <= 1'b1;

                    if (y_cnt == HIGHT - 1) begin
                        y_cnt           <= 0;
                        O_loaded_frames <= O_loaded_frames + 1'b1;
                        if (f_cnt + 1'b1 < TOTAL_FRAMES)
                            f_cnt <= f_cnt + {{($clog2(MAX_FRAMES)-1){1'b0}}, 1'b1};
                    end else begin
                        y_cnt <= y_cnt + {{($clog2(HIGHT)-1){1'b0}}, 1'b1};
                    end
                end else begin
                    x_cnt <= x_cnt + {{($clog2(WIDTH)-1){1'b0}}, 1'b1};
                end
            end
        end
    end
end

endmodule