
module sd_reader # (
    parameter [2:0] CLK_DIV = 3'd2,     // 0~25MHz: 1, 25~50MHz: 2, 50~100MHz: 3, 100~200MHz: 4
    parameter       SIMULATE = 0
) (
    input  wire         rstn,
    input  wire         clk,
    // SDcard signals (4-bit SDIO)
    output wire         sdclk,
    inout               sdcmd,
    input  wire [ 3:0]  sddat,
    // status
    output wire [ 3:0]  card_stat,
    output reg  [ 1:0]  card_type,
    // user streaming read interface
    input  wire         rstart,         // импульс запуска чтения
    input  wire [31:0]  rsector,        // начальный сектор
    input  wire [31:0]  rnum,           // количество секторов для чтения (>= 1)
    output wire         rbusy,          // 1: занят инициализацией или чтением
    output wire         rdone,          // импульс завершения всей пачки секторов
    // sector data output interface
    output reg          outen,          // строб готовности байта
    output reg  [ 8:0]  outaddr,        // смещение байта внутри текущего сектора (0..511)
    output reg  [ 7:0]  outbyte         // принятый байт данных
);

initial {outen, outaddr, outbyte} = 0;

localparam [1:0] UNKNOWN = 2'd0,
                 SDv1    = 2'd1,
                 SDv2    = 2'd2,
                 SDHCv2  = 2'd3;

localparam [15:0] FASTCLKDIV = (16'd1 << CLK_DIV);
localparam [15:0] SLOWCLKDIV = FASTCLKDIV * (SIMULATE ? 16'd5 : 16'd48);

reg        start       = 1'b0;
reg [15:0] precnt      = 0;
reg [ 5:0] cmd         = 0;
reg [31:0] arg         = 0;
reg [15:0] clkdiv      = SLOWCLKDIV;
reg [31:0] rsectoraddr = 0;
reg [31:0] target_sec  = 0;
reg [31:0] sec_cnt     = 0;

wire       busy, done, timeout, syntaxe;
wire[31:0] resparg;

reg        sdv1_maybe = 1'b0;
reg [ 2:0] cmd8_cnt   = 0;
reg [15:0] rca        = 0;

localparam [3:0] CMD0      = 4'd0,
                 CMD8      = 4'd1,
                 CMD55_41  = 4'd2,
                 ACMD41    = 4'd3,
                 CMD2      = 4'd4,
                 CMD3      = 4'd5,
                 CMD7      = 4'd6,
                 CMD16     = 4'd7,
                 CMD55_6   = 4'd8,
                 ACMD6     = 4'd9,
                 IDLE      = 4'd10,
                 CMD18     = 4'd11,
                 STREAMING = 4'd12,
                 CMD12     = 4'd13,
                 STOP_WAIT = 4'd14;

reg [3:0] sdcmd_stat = CMD0;
reg       sdclkl     = 1'b0;

localparam [2:0] RWAIT    = 3'd0,
                 RDURING  = 3'd1,
                 RTAIL    = 3'd2,
                 RDONE    = 3'd3,
                 RTIMEOUT = 3'd4;

reg [2:0]  sddat_stat = RWAIT;
reg [31:0] ridx       = 0;
reg        rdone_r    = 1'b0;

assign rbusy     = (sdcmd_stat != IDLE);
assign rdone     = rdone_r;
assign card_stat = sdcmd_stat;

sdcmd_ctrl u_sdcmd_ctrl (
    .rstn        ( rstn         ),
    .clk         ( clk          ),
    .sdclk       ( sdclk        ),
    .sdcmd       ( sdcmd        ),
    .clkdiv      ( clkdiv       ),
    .start       ( start        ),
    .precnt      ( precnt       ),
    .cmd         ( cmd          ),
    .arg         ( arg          ),
    .busy        ( busy         ),
    .done        ( done         ),
    .timeout     ( timeout      ),
    .syntaxe     ( syntaxe      ),
    .resparg     ( resparg      )
);

task set_cmd;
    input [ 0:0] _start;
    input [15:0] _precnt;
    input [ 5:0] _cmd;
    input [31:0] _arg;
begin
    start  <= _start;
    precnt <= _precnt;
    cmd    <= _cmd;
    arg    <= _arg;
end
endtask

// Автомат управления командами (CMD0..ACMD6, CMD18, CMD12)
always @ (posedge clk or negedge rstn)
    if(~rstn) begin
        set_cmd(0,0,0,0);
        clkdiv      <= SLOWCLKDIV;
        rsectoraddr <= 0;
        target_sec  <= 0;
        rca         <= 0;
        sdv1_maybe  <= 1'b0;
        card_type   <= UNKNOWN;
        sdcmd_stat  <= CMD0;
        cmd8_cnt    <= 0;
        rdone_r     <= 1'b0;
    end else begin
        set_cmd(0,0,0,0);
        rdone_r <= 1'b0;
        
        if(sdcmd_stat == STREAMING) begin
            // Все нужные сектора вычитаны -> отправляем CMD12 для остановки потока
            if(sddat_stat == RDONE) begin
                set_cmd(1, 16, 12, 32'h00000000);
                sdcmd_stat <= CMD12;
            end else if(sddat_stat == RTIMEOUT) begin
                set_cmd(1, 96, 18, rsectoraddr);
                sdcmd_stat <= CMD18;
            end
        end else if(sdcmd_stat == STOP_WAIT) begin
            // Ждём освобождения линии DAT0 после CMD12 (R1b busy)
            if(sddat[0] == 1'b1) begin
                sdcmd_stat <= IDLE;
                rdone_r    <= 1'b1;
            end
        end else if(~busy) begin
            case(sdcmd_stat)
                CMD0    : set_cmd(1, (SIMULATE?512:64000),  0, 'h00000000);
                CMD8    : set_cmd(1,                 512 ,  8, 'h000001aa);
                CMD55_41: set_cmd(1,                 512 , 55, 'h00000000);
                ACMD41  : set_cmd(1,                 256 , 41, 'h40100000);
                CMD2    : set_cmd(1,                 256 ,  2, 'h00000000);
                CMD3    : set_cmd(1,                 256 ,  3, 'h00000000);
                CMD7    : set_cmd(1,                 256 ,  7, {rca,16'h0});
                CMD16   : set_cmd(1, (SIMULATE?512:64000), 16, 'h00000200);
                CMD55_6 : set_cmd(1,                 256 , 55, {rca,16'h0});
                ACMD6   : set_cmd(1,                 256 ,  6, 'h00000002);
                IDLE    : if(rstart && (rnum != 32'd0)) begin
                              set_cmd(1, 96, 18, (card_type==SDHCv2) ? rsector : (rsector<<9));
                              rsectoraddr <= (card_type==SDHCv2) ? rsector : (rsector<<9);
                              target_sec  <= rnum;
                              sdcmd_stat  <= CMD18;
                          end
            endcase
        end else if(done) begin
            case(sdcmd_stat)
                CMD0    : sdcmd_stat <= CMD8;
                CMD8    : if(~timeout && ~syntaxe && resparg[7:0]==8'haa) begin
                              sdcmd_stat <= CMD55_41;
                          end else if(timeout) begin
                              cmd8_cnt <= cmd8_cnt + 3'd1;
                              if (cmd8_cnt == 3'b111) begin
                                  sdv1_maybe <= 1'b1;
                                  sdcmd_stat <= CMD55_41;
                              end
                          end
                CMD55_41: if(~timeout && ~syntaxe)
                              sdcmd_stat <= ACMD41;
                ACMD41  : if(~timeout && ~syntaxe && resparg[31]) begin
                              card_type  <= sdv1_maybe ? SDv1 : (resparg[30] ? SDHCv2 : SDv2);
                              sdcmd_stat <= CMD2;
                          end else begin
                              sdcmd_stat <= CMD55_41;
                          end
                CMD2    : if(~timeout && ~syntaxe)
                              sdcmd_stat <= CMD3;
                CMD3    : if(~timeout && ~syntaxe) begin
                              rca        <= resparg[31:16];
                              sdcmd_stat <= CMD7;
                          end
                CMD7    : if(~timeout && ~syntaxe) begin
                              clkdiv     <= FASTCLKDIV;
                              sdcmd_stat <= CMD16;
                          end
                CMD16   : if(~timeout && ~syntaxe)
                              sdcmd_stat <= CMD55_6;
                CMD55_6 : if(~timeout && ~syntaxe)
                              sdcmd_stat <= ACMD6;
                ACMD6   : if(~timeout && ~syntaxe)
                              sdcmd_stat <= IDLE;
                CMD18   : if(~timeout && ~syntaxe)
                              sdcmd_stat <= STREAMING;
                          else
                              set_cmd(1, 128, 18, rsectoraddr);
                CMD12   : sdcmd_stat <= STOP_WAIT;
            endcase
        end
    end

// Автомат потокового приёма данных по 4 линиям (sddat[3:0])
always @ (posedge clk or negedge rstn)
    if(~rstn) begin
        outen      <= 1'b0;
        outaddr    <= 0;
        outbyte    <= 0;
        sdclkl     <= 1'b0;
        sddat_stat <= RWAIT;
        ridx       <= 0;
        sec_cnt    <= 0;
    end else begin
        outen   <= 1'b0;
        outaddr <= 0;
        sdclkl  <= sdclk;
        
        if(sdcmd_stat != CMD18 && sdcmd_stat != STREAMING) begin
            sddat_stat <= RWAIT;
            ridx       <= 0;
            sec_cnt    <= 0;
        end else if(~sdclkl & sdclk) begin
            case(sddat_stat)
                RWAIT   : begin
                    // Ждём старт-бит (4'b0000) очередного сектора
                    if(sddat == 4'b0000) begin
                        sddat_stat <= RDURING;
                        ridx       <= 0;
                    end else begin
                        if(ridx > 1000000)
                            sddat_stat <= RTIMEOUT;
                        ridx <= ridx + 1;
                    end
                end
                RDURING : begin
                    // Сборка байта из двух 4-битных тактов (старший ниббл -> младший ниббл)
                    if(ridx[0] == 1'b0) begin
                        outbyte[7:4] <= sddat;
                    end else begin
                        outbyte[3:0] <= sddat;
                        outen        <= 1'b1;
                        outaddr      <= ridx[9:1]; // 0..511
                    end
                    
                    if(ridx >= 512*2 - 1) begin
                        sddat_stat <= RTAIL;
                        ridx       <= 0;
                    end else begin
                        ridx <= ridx + 1;
                    end
                end
                RTAIL   : begin
                    // Пропускаем 16 тактов CRC16
                    if(ridx >= 16 - 1) begin
                        ridx <= 0;
                        if(sec_cnt + 32'd1 >= target_sec) begin
                            sddat_stat <= RDONE; // Все сектора приняты -> триггер CMD12
                        end else begin
                            sec_cnt    <= sec_cnt + 32'd1;
                            sddat_stat <= RWAIT; // Сразу ждём следующий сектор в потоке
                        end
                    end else begin
                        ridx <= ridx + 1;
                    end
                end
                RDONE   : begin
                // Игнорируем возможный старт-бит следующего сектора, пока уходит CMD12
                end
            endcase
        end
    end
endmodule
