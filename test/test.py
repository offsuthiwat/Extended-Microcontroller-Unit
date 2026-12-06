import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

async def spi_transfer_16bit(dut, cmd, data):
    """ฟังก์ชันจำลอง MCU ส่งแพ็กเก็ต SPI 16 บิต (Mode 0)"""
    word = ((cmd & 0xFF) << 8) | (data & 0xFF)
    rx_word = 0

    # ดึง CS ลงเป็น 0 (เริ่มสื่อสาร)
    current_ui = int(dut.ui_in.value) & 0xF8
    dut.ui_in.value = current_ui | 0x00 # CS=0, SCK=0, MOSI=0
    await ClockCycles(dut.clk, 4)

    for i in range(15, -1, -1):
        mosi_bit = (word >> i) & 1
        # ตั้งค่า MOSI ตอน SCK = 0
        current_ui = int(dut.ui_in.value) & 0xF8
        dut.ui_in.value = current_ui | (mosi_bit << 2) | 0x00
        await ClockCycles(dut.clk, 4)

        # อ่าน MISO และยก SCK = 1
        miso_bit = (int(dut.uo_out.value) >> 4) & 1
        rx_word = (rx_word << 1) | miso_bit
        dut.ui_in.value = current_ui | (mosi_bit << 2) | 0x02
        await ClockCycles(dut.clk, 4)

    # คืนค่า CS = 1 (จบการสื่อสาร)
    current_ui = int(dut.ui_in.value) & 0xF8
    dut.ui_in.value = current_ui | 0x01
    await ClockCycles(dut.clk, 4)
    return rx_word

@cocotb.test()
async def test_emu416s(dut):
    dut._log.info("Starting EMU416S Verification Test")
    clock = Clock(dut.clk, 20, units="ns") # 50 MHz
    cocotb.start_soon(clock.start())

    # 1. Reset ชิป
    dut.ena.value = 1
    dut.ui_in.value = 0x01 # CS = 1 (Idle)
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)

    # 2. ทดสอบสั่งมุม Servo 0 = 200 และ Servo 1 = 50 ผ่าน SPI
    await spi_transfer_16bit(dut, 0x01, 200)
    await spi_transfer_16bit(dut, 0x02, 50)
    dut._log.info("Sent Servo 0 & 1 commands via SPI")

    # 3. ทดสอบจำลองการหมุน Quadrature Encoder 0 ไปข้างหน้า 3 ครั้ง (A=ui_in[3], B=ui_in[4])
    for _ in range(3):
        dut.ui_in.value = 0x01 | (1 << 3) # A=1, B=0 (Rising Edge -> Count +1)
        await ClockCycles(dut.clk, 6)
        dut.ui_in.value = 0x01 | (1 << 3) | (1 << 4) # A=1, B=1
        await ClockCycles(dut.clk, 6)
        dut.ui_in.value = 0x01 | (1 << 4) # A=0, B=1
        await ClockCycles(dut.clk, 6)
        dut.ui_in.value = 0x01 # A=0, B=0
        await ClockCycles(dut.clk, 6)

    # อ่านค่า Encoder 0 กลับผ่าน SPI (CMD 0x20)
    await spi_transfer_16bit(dut, 0x20, 0x00)
    resp = await spi_transfer_16bit(dut, 0x00, 0x00)
    enc_val = resp & 0xFF
    dut._log.info(f"Encoder 0 Count Readback: {enc_val}")
    assert enc_val == 3, f"Expected Encoder 0 = 3, got {enc_val}"

    # 4. ทดสอบการสแกน 16-Channel Sensor Matrix (ป้อนค่า 0xA เข้าทุกแถว)
    dut.uio_in.value = 0xA0 # บิต [7:4] = 1010
    await ClockCycles(dut.clk, 1200) # รอสแกนครบทั้ง 4 แถว (4 * 250 = 1000 ticks)

    await spi_transfer_16bit(dut, 0x10, 0x00)
    resp_sensor = await spi_transfer_16bit(dut, 0x00, 0x00)
    sensor_low = resp_sensor & 0xFF
    dut._log.info(f"Sensor Matrix Low Byte: 0x{sensor_low:02X}")
    assert sensor_low == 0xAA, f"Expected Sensor Low = 0xAA, got 0x{sensor_low:02X}"

    dut._log.info("All EMU416S Hardware Tests PASSED!")
