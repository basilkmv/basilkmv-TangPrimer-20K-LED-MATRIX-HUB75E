module led_blink
#(
    parameter PERIOD = 1, //in second
    parameter BLINK_COUNTER = 87750000/(2*PERIOD)
)
(
    input clk,
    output led
);

localparam  CNT_W = $clog2(BLINK_COUNTER);


reg count_1s_flag;
reg [CNT_W-1:0] count_1s = 'd0;

always @(posedge clk ) begin
    if( count_1s < BLINK_COUNTER ) begin
        count_1s <= count_1s + 1'd1;
        count_1s_flag <= 1'd0;
    end
    else begin
        count_1s <= 1'd0;
        count_1s_flag <= 1'd1;
    end
//    if( count_1s == BLINK_COUNTER ) begin
//        count_1s <= 0;
//        count_1s_flag <= 1'd1;
//    end
//    else begin
//        count_1s <= count_1s + 1'd1;
//        count_1s_flag <= 'd0;
//    end
end

reg led_value = 'd0;

always @(posedge clk ) begin
    if( count_1s_flag ) begin
        led_value <= ~ led_value;
    end
end

assign led = ~led_value;
endmodule