/*
 * Project: EMU416S (Extended Microcontroller Unit - 1x1 Area Optimized)
 * Author:  Suthiwat Suksawat
 * Description: Real-Time Robotics Coprocessor ASIC (1x1 Tile, SKY130)
 *   - 4-Channel Hardware Servo PWM (1us resolution) + 0.5s Watchdog Fail-Safe
 *   - 16-Channel 4x4 Matrix Optical/IR Sensor Scanner (50 kHz refresh rate)
 *   - 2-Channel Hardware Quadrature Encoder Counter (8-bit signed)
 *   - 16-bit Full-Duplex SPI Slave Interface + 16-bit LFSR
 */

`default_nettype none

module tt_um_emu416s (
    input  wire [7:0] ui_in,    // [0]:SPI_CS, [1]:SPI_SCK, [2]:SPI_MOSI, [4:3]:ENC0_AB, [6:5]:ENC1_AB, [7]:AUX_IN
    output wire [7:0] uo_out,   // [3:0]:PWM0..3, [4]:SPI_MISO, [5]:SCAN_PULSE, [6]:FAILSAFE_LED, [7]:TRNG
    input  wire [7:0] uio_in,   // [7:4]: Sensor Matrix Column Input (4-bit)
    output wire [7:0] uio_out,  // [3:0]: Sensor Matrix Row Driver (4-bit)
    output wire [7:0] uio_oe,   // 0000_1111 (ขา 3..0 เป็น Output, ขา 7..4 เป็น Input)
    input  wire       ena,      // เปิดใช้งานชิป
    input  wire       clk,      // สัญญาณนาฬิกาหลัก 50 MHz (20 ns)
    input  wire       rst_n     // รีเซ็ตระบบ (Active Low)
);

    wire _unused = &{ena, ui_in[7], uio_in[3:0], 1'b0};

    assign uio_oe       = 8'b0000_1111;
    assign uio_out[7:4] = 4'b0000;

    // =========================================================================
    // [ตัวสร้างจังหวะกลาง] 1 MHz Tick (1 us) ร่วมกันประหยัดพื้นที่ซิลิคอน
    // =========================================================================
    reg [5:0] us_div;
    wire      tick_1us = (us_div == 6'd49);

    always @(posedge clk) begin
        if (!rst_n || tick_1us)
            us_div <= 6'd0;
        else
            us_div <= us_div + 6'd1;
    end

    // =========================================================================
    // [ห้องที่ 1] 4-Channel Servo PWM (15-bit) + 0.5s Watchdog Fail-Safe (19-bit)
    // =========================================================================
    reg  [7:0]  servo_reg0, servo_reg1, servo_reg2, servo_reg3;
    reg  [14:0] pwm_cnt;        // นับ 0..19,999 (20ms @ 1us tick)
    reg  [18:0] wdt_cnt;        // นับ 0..500,000 (0.5s @ 1us tick)
    wire        spi_packet_done;
    wire        failsafe_active;

    // 1.1 ตัวนับคาบเวลา 20ms (50Hz)
    always @(posedge clk) begin
        if (!rst_n) begin
            pwm_cnt <= 15'd0;
        end else if (tick_1us) begin
            if (pwm_cnt >= 15'd19_999)
                pwm_cnt <= 15'd0;
            else
                pwm_cnt <= pwm_cnt + 15'd1;
        end
    end

    // 1.2 Watchdog Timer จับเวลา 0.5 วินาที (500,000 us)
    always @(posedge clk) begin
        if (!rst_n || spi_packet_done) begin
            wdt_cnt <= 19'd0;
        end else if (tick_1us && (wdt_cnt < 19'd500_000)) begin
            wdt_cnt <= wdt_cnt + 19'd1;
        end
    end

    assign failsafe_active = (wdt_cnt >= 19'd500_000);
    assign uo_out[6]       = failsafe_active;

    // 1.3 เลือกค่ามุมจริง หรือ ค่ากลาง 8'd125 (1.5ms) ตอน Fail-Safe
    wire [7:0] active_pos0 = failsafe_active ? 8'd125 : servo_reg0;
    wire [7:0] active_pos1 = failsafe_active ? 8'd125 : servo_reg1;
    wire [7:0] active_pos2 = failsafe_active ? 8'd125 : servo_reg2;
    wire [7:0] active_pos3 = failsafe_active ? 8'd125 : servo_reg3;

    // 1.4 แปลงค่า 8-bit (0..255) เป็น 1,000..2,020 us (1000 + pos * 4) ประหยัดเกตสุดๆ!
    wire [14:0] duty0 = 15'd1000 + {5'd0, active_pos0, 2'd0};
    wire [14:0] duty1 = 15'd1000 + {5'd0, active_pos1, 2'd0};
    wire [14:0] duty2 = 15'd1000 + {5'd0, active_pos2, 2'd0};
    wire [14:0] duty3 = 15'd1000 + {5'd0, active_pos3, 2'd0};

    assign uo_out[0] = (pwm_cnt < duty0);
    assign uo_out[1] = (pwm_cnt < duty1);
    assign uo_out[2] = (pwm_cnt < duty2);
    assign uo_out[3] = (pwm_cnt < duty3);

    // =========================================================================
    // [ห้องที่ 2] 16-Channel 4x4 Matrix Optical/IR Sensor Scanner
    // =========================================================================
    reg [15:0] sensor_matrix;
    reg [1:0]  row_idx;
    reg [2:0]  scan_us_cnt;     // นับ 0..4 (5 us ต่อแถว)
    reg [3:0]  col_sync1, col_sync2;

    assign uio_out[3:0] = (4'b0001 << row_idx);
    assign uo_out[5]    = (scan_us_cnt == 3'd4) && tick_1us;

    always @(posedge clk) begin
        if (!rst_n) begin
            col_sync1     <= 4'd0;
            col_sync2     <= 4'd0;
            row_idx       <= 2'd0;
            scan_us_cnt   <= 3'd0;
            sensor_matrix <= 16'd0;
        end else begin
            col_sync1 <= uio_in[7:4];
            col_sync2 <= col_sync1;

            if (tick_1us) begin
                if (scan_us_cnt == 3'd4) begin
                    case (row_idx)
                        2'd0: sensor_matrix[3:0]   <= col_sync2;
                        2'd1: sensor_matrix[7:4]   <= col_sync2;
                        2'd2: sensor_matrix[11:8]  <= col_sync2;
                        2'd3: sensor_matrix[15:12] <= col_sync2;
                    endcase
                    scan_us_cnt <= 3'd0;
                    row_idx     <= row_idx + 2'd1;
                end else begin
                    scan_us_cnt <= scan_us_cnt + 3'd1;
                end
            end
        end
    end

    // =========================================================================
    // [ห้องที่ 3] 2-Channel Hardware Quadrature Encoder Counter (8-bit Signed)
    // =========================================================================
    reg signed [7:0] enc0_count;
    reg signed [7:0] enc1_count;
    reg        [2:0] enc0_a_pipe, enc0_b_pipe;
    reg        [2:0] enc1_a_pipe, enc1_b_pipe;
    wire             enc_clear_cmd;

    always @(posedge clk) begin
        if (!rst_n) begin
            enc0_a_pipe <= 3'd0; enc0_b_pipe <= 3'd0;
            enc1_a_pipe <= 3'd0; enc1_b_pipe <= 3'd0;
            enc0_count  <= 8'sd0;
            enc1_count  <= 8'sd0;
        end else begin
            enc0_a_pipe <= {enc0_a_pipe[1:0], ui_in[3]};
            enc0_b_pipe <= {enc0_b_pipe[1:0], ui_in[4]};
            enc1_a_pipe <= {enc1_a_pipe[1:0], ui_in[5]};
            enc1_b_pipe <= {enc1_b_pipe[1:0], ui_in[6]};

            if (enc_clear_cmd) begin
                enc0_count <= 8'sd0;
                enc1_count <= 8'sd0;
            end else begin
                if (!enc0_a_pipe[2] && enc0_a_pipe[1]) begin
                    if (enc0_b_pipe[1] == 1'b0)
                        enc0_count <= enc0_count + 8'sd1;
                    else
                        enc0_count <= enc0_count - 8'sd1;
                end
                if (!enc1_a_pipe[2] && enc1_a_pipe[1]) begin
                    if (enc1_b_pipe[1] == 1'b0)
                        enc1_count <= enc1_count + 8'sd1;
                    else
                        enc1_count <= enc1_count - 8'sd1;
                end
            end
        end
    end

    // =========================================================================
    // [ห้องที่ 4] 16-Bit Full-Duplex SPI Slave & Register Bank
    // =========================================================================
    reg [2:0]  cs_pipe, sck_pipe;
    reg [1:0]  mosi_pipe;
    reg [3:0]  spi_bit_cnt;
    reg [15:0] spi_rx_shift;
    reg [15:0] spi_tx_shift;
    reg [7:0]  spi_read_mux;
    reg        packet_done_reg;
    reg        enc_clear_reg;

    assign spi_packet_done = packet_done_reg;
    assign enc_clear_cmd   = enc_clear_reg;
    assign uo_out[4]       = spi_tx_shift[15];

    wire cs_active  = (cs_pipe[1] == 1'b0);
    wire cs_falling = (cs_pipe[2] && !cs_pipe[1]);
    wire sck_rising = (!sck_pipe[2] && sck_pipe[1]);

    always @(*) begin
        case (spi_rx_shift[15:8])
            8'h10:   spi_read_mux = sensor_matrix[7:0];
            8'h11:   spi_read_mux = sensor_matrix[15:8];
            8'h20:   spi_read_mux = enc0_count;
            8'h22:   spi_read_mux = enc1_count;
            8'hFF:   spi_read_mux = 8'hAA;
            default: spi_read_mux = sensor_matrix[7:0];
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            cs_pipe         <= 3'b111;
            sck_pipe        <= 3'b000;
            mosi_pipe       <= 2'b00;
            spi_bit_cnt     <= 4'd0;
            spi_rx_shift    <= 16'd0;
            spi_tx_shift    <= 16'd0;
            packet_done_reg <= 1'b0;
            enc_clear_reg   <= 1'b0;
            servo_reg0      <= 8'd125;
            servo_reg1      <= 8'd125;
            servo_reg2      <= 8'd125;
            servo_reg3      <= 8'd125;
        end else begin
            cs_pipe         <= {cs_pipe[1:0], ui_in[0]};
            sck_pipe        <= {sck_pipe[1:0], ui_in[1]};
            mosi_pipe       <= {mosi_pipe[0], ui_in[2]};
            packet_done_reg <= 1'b0;
            enc_clear_reg   <= 1'b0;

            if (!cs_active) begin
                spi_bit_cnt <= 4'd0;
            end else begin
                if (cs_falling) begin
                    spi_tx_shift <= {8'hE4, spi_read_mux};
                end

                if (sck_rising) begin
                    spi_rx_shift <= {spi_rx_shift[14:0], mosi_pipe[1]};
                    spi_tx_shift <= {spi_tx_shift[14:0], 1'b0};
                    spi_bit_cnt  <= spi_bit_cnt + 4'd1;

                    if (spi_bit_cnt == 4'd15) begin
                        packet_done_reg <= 1'b1;
                        case (spi_rx_shift[14:7])
                            8'h01: servo_reg0 <= {spi_rx_shift[6:0], mosi_pipe[1]};
                            8'h02: servo_reg1 <= {spi_rx_shift[6:0], mosi_pipe[1]};
                            8'h03: servo_reg2 <= {spi_rx_shift[6:0], mosi_pipe[1]};
                            8'h04: servo_reg3 <= {spi_rx_shift[6:0], mosi_pipe[1]};
                            8'hFF: enc_clear_reg <= 1'b1;
                            default: ;
                        endcase
                    end
                end
            end
        end
    end

    // =========================================================================
    // [ส่วนเสริม] Hardware LFSR 16-bit
    // =========================================================================
    reg [15:0] lfsr_reg;
    always @(posedge clk) begin
        if (!rst_n)
            lfsr_reg <= 16'hACE1;
        else
            lfsr_reg <= {lfsr_reg[14:0], lfsr_reg[15] ^ lfsr_reg[13] ^ lfsr_reg[12] ^ lfsr_reg[10]};
    end
    assign uo_out[7] = lfsr_reg[0];

endmodule
