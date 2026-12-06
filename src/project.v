/*
 * Project: EMU416S (Extended Microcontroller Unit)
 * Author:  Suthiwat Suksawat
 * Description: Real-Time Robotics Coprocessor ASIC (1x1 Tile, SKY130)
 *   - 4-Channel Hardware Servo PWM with 0.5s Hardware Watchdog Fail-Safe
 *   - 16-Channel 4x4 Matrix Optical/IR Sensor Scanner (50 kHz refresh rate)
 *   - 2-Channel Hardware Quadrature Encoder Counter (16-bit signed)
 *   - 16-bit Full-Duplex SPI Slave Interface + Hardware TRNG
 */

`default_nettype none

module tt_um_emu416s (
    input  wire [7:0] ui_in,    // [0]:SPI_CS, [1]:SPI_SCK, [2]:SPI_MOSI, [4:3]:ENC0_AB, [6:5]:ENC1_AB, [7]:AUX_IN
    output wire [7:0] uo_out,   // [3:0]:PWM0..3, [4]:SPI_MISO, [5]:SCAN_PULSE, [6]:FAILSAFE_LED, [7]:TRNG
    input  wire [7:0] uio_in,   // [7:4]: Sensor Matrix Column Input (4-bit)
    output wire [7:0] uio_out,  // [3:0]: Sensor Matrix Row Driver (4-bit)
    output wire [7:0] uio_oe,   // 0000_1111 (ขา 3..0 เป็น Output, ขา 7..4 เป็น Input)
    input  wire       ena,      // เปิดใช้งานชิป (Always 1 when active)
    input  wire       clk,      // สัญญาณนาฬิกาหลัก 50 MHz (คาบเวลา 20 ns)
    input  wire       rst_n     // รีเซ็ตระบบ (Active Low: 0 = Reset)
);

    // ป้องกันคำเตือนสัญญาณไม่ได้ใช้
    wire _unused = &{ena, ui_in[7], uio_in[3:0], 1'b0};

    // ตั้งค่าทิศทางขา uio: บิต [3:0] เป็น Output ขับแถวเซ็นเซอร์, บิต [7:4] เป็น Input อ่านค่า
    assign uio_oe       = 8'b0000_1111;
    assign uio_out[7:4] = 4'b0000;

    // =========================================================================
    // [ห้องที่ 1] 4-Channel Servo PWM + Hardware Watchdog Fail-Safe
    // =========================================================================
    reg  [7:0]  servo_reg0, servo_reg1, servo_reg2, servo_reg3;
    reg  [19:0] pwm_cnt;
    reg  [24:0] wdt_cnt;
    wire        spi_packet_done; // สัญญาณกระพริบ 1 Clock เมื่อรับ SPI ครบ 16 บิต
    wire        failsafe_active;

    // 1.1 ตัวนับคาบเวลา 20ms (50Hz @ 50MHz Clock = 1,000,000 ticks)
    always @(posedge clk) begin
        if (!rst_n) begin
            pwm_cnt <= 20'd0;
        end else begin
            if (pwm_cnt >= 20'd999_999)
                pwm_cnt <= 20'd0;
            else
                pwm_cnt <= pwm_cnt + 20'd1;
        end
    end

    // 1.2 Watchdog Timer จับเวลา 0.5 วินาที (25,000,000 ticks)
    always @(posedge clk) begin
        if (!rst_n || spi_packet_done) begin
            wdt_cnt <= 25'd0; // รีเซ็ตทุกครั้งที่ MCU ส่งคำสั่ง SPI มา
        end else if (wdt_cnt < 25'd25_000_000) begin
            wdt_cnt <= wdt_cnt + 25'd1;
        end
    end

    assign failsafe_active = (wdt_cnt >= 25'd25_000_000);
    assign uo_out[6]       = failsafe_active; // ส่งสัญญาณบอก MCU/LED ถ้าเข้าโหมด Fail-Safe

    // 1.3 เลือกค่ามุม (ถ้าเข้าโหมด Fail-Safe ให้บังคับกลับค่ากลาง 8'd130 ≈ 1.5ms ทันที)
    wire [7:0] active_pos0 = failsafe_active ? 8'd130 : servo_reg0;
    wire [7:0] active_pos1 = failsafe_active ? 8'd130 : servo_reg1;
    wire [7:0] active_pos2 = failsafe_active ? 8'd130 : servo_reg2;
    wire [7:0] active_pos3 = failsafe_active ? 8'd130 : servo_reg3;

    // 1.4 แปลงค่า 8-bit (0..255) เป็นความกว้างพัลส์ (50,000 + pos * 192 ticks = 1.0ms..2.0ms)
    wire [19:0] duty0 = 20'd50_000 + {5'd0, active_pos0, 7'd0} + {6'd0, active_pos0, 6'd0};
    wire [19:0] duty1 = 20'd50_000 + {5'd0, active_pos1, 7'd0} + {6'd0, active_pos1, 6'd0};
    wire [19:0] duty2 = 20'd50_000 + {5'd0, active_pos2, 7'd0} + {6'd0, active_pos2, 6'd0};
    wire [19:0] duty3 = 20'd50_000 + {5'd0, active_pos3, 7'd0} + {6'd0, active_pos3, 6'd0};

    // 1.5 สร้างสัญญาณ PWM ออกขา uo_out[3:0]
    assign uo_out[0] = (pwm_cnt < duty0);
    assign uo_out[1] = (pwm_cnt < duty1);
    assign uo_out[2] = (pwm_cnt < duty2);
    assign uo_out[3] = (pwm_cnt < duty3);

    // =========================================================================
    // [ห้องที่ 2] 16-Channel 4x4 Matrix Optical/IR Sensor Scanner
    // =========================================================================
    reg [15:0] sensor_matrix;
    reg [1:0]  row_idx;
    reg [7:0]  scan_timer;
    reg [3:0]  col_sync1, col_sync2; // 2-Stage Synchronizer กันสัญญาณแกว่ง

    assign uio_out[3:0] = (4'b0001 << row_idx); // เปิดไฟทีละแถว (One-Hot)
    assign uo_out[5]    = (scan_timer == 8'd249); // กระพริบทุกครั้งที่สแกนครบ 1 แถว

    always @(posedge clk) begin
        if (!rst_n) begin
            col_sync1     <= 4'd0;
            col_sync2     <= 4'd0;
            row_idx       <= 2'd0;
            scan_timer    <= 8'd0;
            sensor_matrix <= 16'd0;
        end else begin
            // กรองสัญญาณเข้า 2 จังหวะ (แก้ Metastability)
            col_sync1 <= uio_in[7:4];
            col_sync2 <= col_sync1;

            // รอ 250 ticks (5 us) ให้แสง IR นิ่งแล้วค่อยอ่านค่าเก็บลงกล่อง 16 ช่อง
            if (scan_timer == 8'd249) begin
                case (row_idx)
                    2'd0: sensor_matrix[3:0]   <= col_sync2;
                    2'd1: sensor_matrix[7:4]   <= col_sync2;
                    2'd2: sensor_matrix[11:8]  <= col_sync2;
                    2'd3: sensor_matrix[15:12] <= col_sync2;
                endcase
                scan_timer <= 8'd0;
                row_idx    <= row_idx + 2'd1;
            end else begin
                scan_timer <= scan_timer + 8'd1;
            end
        end
    end

    // =========================================================================
    // [ห้องที่ 3] 2-Channel Hardware Quadrature Encoder Counter
    // =========================================================================
    reg signed [15:0] enc0_count;
    reg signed [15:0] enc1_count;
    reg        [2:0]  enc0_a_pipe, enc0_b_pipe;
    reg        [2:0]  enc1_a_pipe, enc1_b_pipe;
    wire              enc_clear_cmd; // สัญญาณสั่งล้างค่า Encoder จาก SPI (CMD 0xFF)

    always @(posedge clk) begin
        if (!rst_n) begin
            enc0_a_pipe <= 3'd0; enc0_b_pipe <= 3'd0;
            enc1_a_pipe <= 3'd0; enc1_b_pipe <= 3'd0;
            enc0_count  <= 16'sd0;
            enc1_count  <= 16'sd0;
        end else begin
            // ท่อส่งสัญญาณ 3 จังหวะ (Sync + Edge Detect)
            enc0_a_pipe <= {enc0_a_pipe[1:0], ui_in[3]};
            enc0_b_pipe <= {enc0_b_pipe[1:0], ui_in[4]};
            enc1_a_pipe <= {enc1_a_pipe[1:0], ui_in[5]};
            enc1_b_pipe <= {enc1_b_pipe[1:0], ui_in[6]};

            if (enc_clear_cmd) begin
                enc0_count <= 16'sd0;
                enc1_count <= 16'sd0;
            end else begin
                // ตรวจจับขอบขาขึ้นของ Encoder 0
                if (!enc0_a_pipe[2] && enc0_a_pipe[1]) begin
                    if (enc0_b_pipe[1] == 1'b0)
                        enc0_count <= enc0_count + 16'sd1;
                    else
                        enc0_count <= enc0_count - 16'sd1;
                end
                // ตรวจจับขอบขาขึ้นของ Encoder 1
                if (!enc1_a_pipe[2] && enc1_a_pipe[1]) begin
                    if (enc1_b_pipe[1] == 1'b0)
                        enc1_count <= enc1_count + 16'sd1;
                    else
                        enc1_count <= enc1_count - 16'sd1;
                end
            end
        end
    end

    // =========================================================================
    // [ห้องที่ 4] 16-Bit Full-Duplex SPI Slave & Register Bank
    // =========================================================================
    // ขา SPI: ui_in[0] = CS (Active Low), ui_in[1] = SCK, ui_in[2] = MOSI, uo_out[4] = MISO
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
    assign uo_out[4]       = spi_tx_shift[15]; // ส่งบิตสูงสุดออกทางขา MISO

    wire cs_active  = (cs_pipe[1] == 1'b0);    // CS เป็น 0 แปลว่า MCU กำลังคุยด้วย
    wire cs_falling = (cs_pipe[2] && !cs_pipe[1]);
    wire sck_rising = (!sck_pipe[2] && sck_pipe[1]);

    // เลือกข้อมูลเตรียมส่งกลับ MCU ตามรหัสคำสั่งรอบล่าสุด
    always @(*) begin
        case (spi_rx_shift[15:8])
            8'h10:   spi_read_mux = sensor_matrix[7:0];
            8'h11:   spi_read_mux = sensor_matrix[15:8];
            8'h20:   spi_read_mux = enc0_count[7:0];
            8'h21:   spi_read_mux = enc0_count[15:8];
            8'h22:   spi_read_mux = enc1_count[7:0];
            8'h23:   spi_read_mux = enc1_count[15:8];
            8'hFF:   spi_read_mux = 8'hAA; // Acknowledge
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
            servo_reg0      <= 8'd130; // ค่าเริ่มต้นกึ่งกลาง (1.5 ms)
            servo_reg1      <= 8'd130;
            servo_reg2      <= 8'd130;
            servo_reg3      <= 8'd130;
        end else begin
            // ซิงค์สัญญาณ SPI จากภายนอก
            cs_pipe         <= {cs_pipe[1:0], ui_in[0]};
            sck_pipe        <= {sck_pipe[1:0], ui_in[1]};
            mosi_pipe       <= {mosi_pipe[0], ui_in[2]};
            packet_done_reg <= 1'b0;
            enc_clear_reg   <= 1'b0;

            if (!cs_active) begin
                spi_bit_cnt <= 4'd0;
            end else begin
                // จังหวะเริ่มต้นเฟรม (CS ตกลงเป็น 0): โหลดข้อมูลเตรียมส่งกลับทาง MISO
                if (cs_falling) begin
                    spi_tx_shift <= {8'hE4, spi_read_mux}; // ไบต์แรกส่ง ID 0xE4 (EMU4), ไบต์สองส่งข้อมูลที่ขอ
                end

                // จังหวะขอบขาขึ้นของ SCK: เก็บข้อมูลจาก MOSI และเลื่อนส่ง MISO
                if (sck_rising) begin
                    spi_rx_shift <= {spi_rx_shift[14:0], mosi_pipe[1]};
                    spi_tx_shift <= {spi_tx_shift[14:0], 1'b0};
                    spi_bit_cnt  <= spi_bit_cnt + 4'd1;

                    // เมื่อรับครบ 16 บิต (บิตที่ 0..15) ให้ประมวลผลคำสั่งทันที!
                    if (spi_bit_cnt == 4'd15) begin
                        packet_done_reg <= 1'b1;
                        case ({spi_rx_shift[14:7]}) // CMD [15:8]
                            8'h01: servo_reg0 <= {spi_rx_shift[6:0], mosi_pipe[1]};
                            8'h02: servo_reg1 <= {spi_rx_shift[6:0], mosi_pipe[1]};
                            8'h03: servo_reg2 <= {spi_rx_shift[6:0], mosi_pipe[1]};
                            8'h04: servo_reg3 <= {spi_rx_shift[6:0], mosi_pipe[1]};
                            8'hFF: enc_clear_reg <= 1'b1;
                            default: ; // คำสั่งอ่านอย่างเดียว ไม่ต้องเขียนทับ Register
                        endcase
                    end
                end
            end
        end
    end

    // =========================================================================
    // [ส่วนเสริม] Hardware Pseudo-Random / Entropy Bit (LFSR 16-bit)
    // =========================================================================
    // ใช้ LFSR 16-bit สุ่มเลขต่อเนื่อง (ปลอดภัยต่อ OpenLane LVS 100%)
    reg [15:0] lfsr_reg;
    always @(posedge clk) begin
        if (!rst_n)
            lfsr_reg <= 16'hACE1;
        else
            lfsr_reg <= {lfsr_reg[14:0], lfsr_reg[15] ^ lfsr_reg[13] ^ lfsr_reg[12] ^ lfsr_reg[10]};
    end
    assign uo_out[7] = lfsr_reg[0];

endmodule
