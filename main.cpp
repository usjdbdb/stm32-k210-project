#include "mbed.h"
#include "oled/oled.h"
#include "at24c02/at24c02.h"
#include "VL53L0X.h"

#include <cstdio>
#include <cstdarg>
#include <cstring>
#include <cstdint>
#include <cstdlib>

#define SAMPLE_PERIOD_MS      50
#define BUZZER_ACTIVE_HIGH    0

// 串口实时输出间隔：1秒
#define PC_OUTPUT_INTERVAL_US 1000000ULL

// EEPROM超速存储最小间隔：1秒
#define STORE_INTERVAL_US     1000000ULL

// NUCLEO-L432KC:
// D4 = PB_7 = SDA
// D5 = PB_6 = SCL
I2C i2c(D4, D5);

OLED oled(i2c, 0x3C);
AT24C02 eeprom(i2c, 0x50);
VL53L0X tof(&i2c);

// 按键：一端接 D6，另一端接 GND
DigitalIn key(D6, PullUp);

// 蜂鸣器模块：SIG 接 D3，VCC 接 3V3，GND 接 GND
// 你的蜂鸣器是低电平发声，所以 BUZZER_ACTIVE_HIGH = 0
DigitalOut buzzer(D3);

// 板载 LED
DigitalOut led(LED1);

// PC 上位机串口，USB ST-LINK 虚拟串口
BufferedSerial pc(USBTX, USBRX, 115200);

// EEPROM 数据布局
static const uint8_t EEPROM_MAGIC_ADDR = 0x00;
static const uint8_t EEPROM_NEXT_ADDR  = 0x01;
static const uint8_t EEPROM_COUNT_ADDR = 0x02;
static const uint8_t EEPROM_MAGIC      = 0xA5;

static const uint8_t EEPROM_DATA_BASE  = 0x10;
static const uint8_t LOG_MAX_COUNT     = 5;
static const uint8_t LOG_RECORD_SIZE   = 2;   // int16_t, 单位 mm/s

// 速度阈值，单位 mm/s
// 100  = 0.100 m/s
// 200  = 0.200 m/s
// 300  = 0.300 m/s
// 500  = 0.500 m/s
// 1000 = 1.000 m/s
static const int32_t threshold_table_mm_s[] = {
    100,
    200,
    300,
    500,
    1000
};

static const uint8_t threshold_count =
    sizeof(threshold_table_mm_s) / sizeof(threshold_table_mm_s[0]);

uint8_t threshold_index = 1;   // 默认 0.200 m/s

// 串口接收缓冲区
char rx_buffer[32];
size_t rx_len = 0;

// 为了避免 EEPROM 被高速频繁写坏，超速记录至少间隔 1 秒
uint64_t last_store_us = 0;

// 上一次是否超速，用于记录“刚进入超速”的那一次
bool last_overspeed = false;

void pc_write_string(const char *s)
{
    pc.write(s, strlen(s));
}

void pc_printf(const char *fmt, ...)
{
    char buffer[160];

    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    if (n > 0) {
        if (n >= (int)sizeof(buffer)) {
            n = sizeof(buffer) - 1;
        }
        pc.write(buffer, n);
    }
}

void buzzer_on()
{
#if BUZZER_ACTIVE_HIGH
    buzzer = 1;
#else
    buzzer = 0;
#endif
}

void buzzer_off()
{
#if BUZZER_ACTIVE_HIGH
    buzzer = 0;
#else
    buzzer = 1;
#endif
}

bool distance_valid(uint16_t distance_mm)
{
    // 为了测速稳定，建议先使用 50mm ~ 1200mm
    // 如果你确实要测到 2m，可以把 1200 改回 2000
    if (distance_mm < 50) {
        return false;
    }

    if (distance_mm > 2000) {
        return false;
    }

    return true;
}

int32_t abs_i32(int32_t value)
{
    return value < 0 ? -value : value;
}

void format_speed(char *buf, size_t size, int32_t speed_mm_s)
{
    char sign = '+';

    if (speed_mm_s < 0) {
        sign = '-';
        speed_mm_s = -speed_mm_s;
    }

    snprintf(buf, size, "%c%ld.%03ld m/s",
             sign,
             (long)(speed_mm_s / 1000),
             (long)(speed_mm_s % 1000));
}

void format_abs_speed(char *buf, size_t size, int32_t speed_mm_s)
{
    speed_mm_s = abs_i32(speed_mm_s);

    snprintf(buf, size, "%ld.%03ld m/s",
             (long)(speed_mm_s / 1000),
             (long)(speed_mm_s % 1000));
}

bool eeprom_read_u8(uint8_t addr, uint8_t &value)
{
    return eeprom.read_byte(addr, value);
}

bool eeprom_write_u8(uint8_t addr, uint8_t value)
{
    return eeprom.write_byte(addr, value);
}

bool eeprom_read_i16(uint8_t addr, int16_t &value)
{
    uint8_t data[2];

    if (!eeprom.read(addr, data, 2)) {
        return false;
    }

    value = (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
    return true;
}

bool eeprom_write_i16(uint8_t addr, int16_t value)
{
    uint8_t data[2];

    data[0] = (uint8_t)(value & 0xFF);
    data[1] = (uint8_t)((value >> 8) & 0xFF);

    return eeprom.write(addr, data, 2);
}

void log_init()
{
    uint8_t magic = 0;

    if (!eeprom_read_u8(EEPROM_MAGIC_ADDR, magic) || magic != EEPROM_MAGIC) {
        eeprom_write_u8(EEPROM_MAGIC_ADDR, EEPROM_MAGIC);
        eeprom_write_u8(EEPROM_NEXT_ADDR, 0);
        eeprom_write_u8(EEPROM_COUNT_ADDR, 0);

        for (uint8_t i = 0; i < LOG_MAX_COUNT; i++) {
            uint8_t addr = EEPROM_DATA_BASE + i * LOG_RECORD_SIZE;
            eeprom_write_i16(addr, 0);
        }
    }

    uint8_t next_index = 0;
    uint8_t count = 0;

    eeprom_read_u8(EEPROM_NEXT_ADDR, next_index);
    eeprom_read_u8(EEPROM_COUNT_ADDR, count);

    if (next_index >= LOG_MAX_COUNT) {
        eeprom_write_u8(EEPROM_NEXT_ADDR, 0);
    }

    if (count > LOG_MAX_COUNT) {
        eeprom_write_u8(EEPROM_COUNT_ADDR, 0);
    }
}

void log_store_speed(int32_t speed_mm_s)
{
    uint8_t next_index = 0;
    uint8_t count = 0;

    if (!eeprom_read_u8(EEPROM_NEXT_ADDR, next_index)) {
        return;
    }

    if (!eeprom_read_u8(EEPROM_COUNT_ADDR, count)) {
        return;
    }

    if (next_index >= LOG_MAX_COUNT) {
        next_index = 0;
    }

    if (count > LOG_MAX_COUNT) {
        count = 0;
    }

    if (speed_mm_s > 32767) {
        speed_mm_s = 32767;
    }

    if (speed_mm_s < -32768) {
        speed_mm_s = -32768;
    }

    uint8_t addr = EEPROM_DATA_BASE + next_index * LOG_RECORD_SIZE;

    if (!eeprom_write_i16(addr, (int16_t)speed_mm_s)) {
        return;
    }

    next_index++;

    if (next_index >= LOG_MAX_COUNT) {
        next_index = 0;
    }

    if (count < LOG_MAX_COUNT) {
        count++;
    }

    eeprom_write_u8(EEPROM_NEXT_ADDR, next_index);
    eeprom_write_u8(EEPROM_COUNT_ADDR, count);
}

void log_send_recent_5_to_pc()
{
    uint8_t next_index = 0;
    uint8_t count = 0;

    if (!eeprom_read_u8(EEPROM_NEXT_ADDR, next_index) ||
        !eeprom_read_u8(EEPROM_COUNT_ADDR, count)) {
        pc_write_string("EEPROM READ ERROR\r\n");
        return;
    }

    if (next_index >= LOG_MAX_COUNT) {
        next_index = 0;
    }

    if (count > LOG_MAX_COUNT) {
        count = LOG_MAX_COUNT;
    }

    pc_printf("recent_count=%u\r\n", count);

    if (count == 0) {
        pc_write_string("no_data\r\n");
        return;
    }

    for (uint8_t i = 0; i < count; i++) {
        uint8_t index = (next_index + LOG_MAX_COUNT - 1 - i) % LOG_MAX_COUNT;
        uint8_t addr = EEPROM_DATA_BASE + index * LOG_RECORD_SIZE;

        int16_t speed_mm_s = 0;

        if (eeprom_read_i16(addr, speed_mm_s)) {
            char speed_str[24];
            format_speed(speed_str, sizeof(speed_str), speed_mm_s);

            pc_printf("%u,%s,%d mm/s\r\n",
                      (unsigned)(i + 1),
                      speed_str,
                      (int)speed_mm_s);
        } else {
            pc_printf("%u,read_error\r\n", (unsigned)(i + 1));
        }
    }
}

void handle_command(const char *cmd)
{
    pc_printf("\r\nRX CMD: [%s]\r\n", cmd);

    if (strcmp(cmd, "get") == 0 ||
        strcmp(cmd, "GET") == 0) {
        log_send_recent_5_to_pc();
        return;
    }

    if (strcmp(cmd, "help") == 0 ||
        strcmp(cmd, "HELP") == 0) {
        pc_write_string("Commands:\r\n");
        pc_write_string("get  - read recent 5 overspeed records\r\n");
        pc_write_string("help - show commands\r\n");
        return;
    }

    pc_printf("unknown_cmd:%s\r\n", cmd);
}

// 改进版串口接收：
// 1. 忽略 '\0' 空字符，避免 RX CMD: []
// 2. 忽略空行，避免只收到 CR/LF 时触发 unknown_cmd
// 3. 自动去掉命令前后的空格和 tab
// 4. 只接收可打印 ASCII 字符
void serial_poll()
{
    char c;

    while (pc.readable()) {
        ssize_t n = pc.read(&c, 1);

        if (n <= 0) {
            break;
        }

        // 忽略空字符
        if (c == '\0') {
            continue;
        }

        // 收到回车或换行，认为一条命令结束
        if (c == '\r' || c == '\n') {
            // 去掉末尾空格和 tab
            while (rx_len > 0 &&
                   (rx_buffer[rx_len - 1] == ' ' ||
                    rx_buffer[rx_len - 1] == '\t')) {
                rx_len--;
            }

            // 如果是空命令，直接忽略
            if (rx_len == 0) {
                continue;
            }

            rx_buffer[rx_len] = '\0';

            // 去掉开头空格和 tab
            char *cmd = rx_buffer;
            while (*cmd == ' ' || *cmd == '\t') {
                cmd++;
            }

            // 如果去掉前导空格后仍然不是空命令，才处理
            if (*cmd != '\0') {
                handle_command(cmd);
            }

            rx_len = 0;
        } else {
            // 只接收可打印 ASCII 字符，以及 tab
            if ((c >= 32 && c <= 126) || c == '\t') {
                if (rx_len < sizeof(rx_buffer) - 1) {
                    rx_buffer[rx_len++] = c;
                } else {
                    // 缓冲区满，丢弃当前命令
                    rx_len = 0;
                    pc_write_string("\r\ncmd_too_long\r\n");
                }
            }
        }
    }
}

// 改进版按键扫描：
// 1. 使用 Timer 做 200ms 消抖
// 2. 只在“按下瞬间”切换一次阈值
// 3. 避免 Kernel::Clock::now().count() 单位不确定的问题
void key_poll()
{
    static bool last_pressed = false;
    static Timer debounce_timer;
    static bool timer_started = false;

    if (!timer_started) {
        debounce_timer.start();
        timer_started = true;
    }

    bool pressed = key.read() == 0;

    if (pressed && !last_pressed) {
        if (debounce_timer.elapsed_time() > 200ms) {
            threshold_index++;

            if (threshold_index >= threshold_count) {
                threshold_index = 0;
            }

            char speed_str[24];
            format_abs_speed(speed_str, sizeof(speed_str),
                             threshold_table_mm_s[threshold_index]);

            pc_printf("threshold=%s\r\n", speed_str);

            debounce_timer.reset();
        }
    }

    last_pressed = pressed;
}

int main()
{
    buzzer_off();

    pc.set_blocking(false);

    i2c.frequency(100000);

    pc_write_string("\r\nSTM32L432KC Speed System Start\r\n");
    pc_write_string("Type get to read recent 5 records\r\n");

    oled.init();
    oled.clear();
    oled.print_at(0, 0, "Speed System");
    oled.print_at(2, 0, "Init...");
    oled.update();

    ThisThread::sleep_for(300ms);

    bool eeprom_ok = eeprom.is_ready();

    if (!eeprom_ok) {
        oled.clear();
        oled.print_at(0, 0, "EEPROM FAIL");
        oled.print_at(2, 0, "Check 0x50");
        oled.print_at(4, 0, "WP -> GND");
        oled.update();

        pc_write_string("EEPROM FAIL\r\n");

        while (true) {
            led = !led;
            ThisThread::sleep_for(200ms);
        }
    }

    log_init();

    // 注意：你当前这个 VL53L0X 库是 0 表示成功，非 0 表示失败
    bool tof_fail = false;

    if (tof.init()) {
        tof_fail = true;
    }

    if (!tof_fail && tof.setModeContinuous()) {
        tof_fail = true;
    }

    if (!tof_fail && tof.startContinuous()) {
        tof_fail = true;
    }

    if (tof_fail) {
        oled.clear();
        oled.print_at(0, 0, "VL53L0X FAIL");
        oled.print_at(2, 0, "Check sensor");
        oled.print_at(4, 0, "Addr 0x29");
        oled.update();

        pc_write_string("VL53L0X FAIL\r\n");

        while (true) {
            serial_poll();
            led = !led;
            ThisThread::sleep_for(200ms);
        }
    }

    oled.clear();
    oled.print_at(0, 0, "System OK");
    oled.print_at(2, 0, "VL53L0X OK");
    oled.print_at(3, 0, "EEPROM OK");
    oled.update();

    pc_write_string("VL53L0X OK\r\n");
    pc_write_string("EEPROM OK\r\n");

    Timer timer;
    timer.start();

    bool has_last_distance = false;
    uint16_t last_distance_mm = 0;
    uint64_t last_time_us = 0;

    uint64_t last_pc_output_us = 0;

    char line[24];

    while (true) {
        serial_poll();
        key_poll();

        uint16_t distance_mm = tof.getRangeMillimeters();
        uint64_t now_us = timer.elapsed_time().count();

        bool valid = distance_valid(distance_mm);
        int32_t speed_mm_s = 0;

        if (valid) {
            if (has_last_distance) {
                uint64_t dt_us = now_us - last_time_us;

                if (dt_us > 0) {
                    int32_t delta_mm =
                        (int32_t)distance_mm - (int32_t)last_distance_mm;

                    speed_mm_s =
                        (int32_t)((int64_t)delta_mm * 1000000LL /
                                  (int64_t)dt_us);

                    // 过滤异常速度跳变，避免 VL53L0X 偶发抖动误报警
                    if (abs_i32(speed_mm_s) > 1500) {
                        speed_mm_s = 0;
                        has_last_distance = false;
                    }
                }
            }

            last_distance_mm = distance_mm;
            last_time_us = now_us;
            has_last_distance = true;
        } else {
            has_last_distance = false;
            speed_mm_s = 0;
        }

        int32_t threshold_mm_s = threshold_table_mm_s[threshold_index];
        bool overspeed = valid && (abs_i32(speed_mm_s) >= threshold_mm_s);

        if (overspeed) {
            buzzer_on();
        } else {
            buzzer_off();
        }

        // 记录超速数据：
        // 1. 刚从未超速进入超速时记录一次
        // 2. 持续超速时，每 1 秒最多记录一次
        if (overspeed) {
            if (!last_overspeed ||
                (now_us - last_store_us >= STORE_INTERVAL_US)) {
                log_store_speed(speed_mm_s);
                last_store_us = now_us;

                char speed_str[24];
                format_speed(speed_str, sizeof(speed_str), speed_mm_s);
                pc_printf("stored,%s,%ld mm/s\r\n",
                          speed_str,
                          (long)speed_mm_s);
            }
        }

        last_overspeed = overspeed;

        oled.clear();

        oled.print_at(0, 0, "STM32L432KC");

        if (valid) {
            snprintf(line, sizeof(line), "Dist:%5u mm",
                     (unsigned)distance_mm);
            oled.print_at(1, 0, line);
        } else {
            oled.print_at(1, 0, "Dist: invalid");
        }

        char speed_str[24];
        format_speed(speed_str, sizeof(speed_str), speed_mm_s);
        snprintf(line, sizeof(line), "V:%s", speed_str);
        oled.print_at(3, 0, line);

        char threshold_str[24];
        format_abs_speed(threshold_str, sizeof(threshold_str), threshold_mm_s);
        snprintf(line, sizeof(line), "TH:%s", threshold_str);
        oled.print_at(4, 0, line);

        if (overspeed) {
            oled.print_at(6, 0, "OVERSPEED!");
        } else {
            oled.print_at(6, 0, "NORMAL");
        }

        oled.update();

        // PC 实时显示速度：1秒输出一次，避免刷屏太快
        if (now_us - last_pc_output_us >= PC_OUTPUT_INTERVAL_US) {
            if (valid) {
                pc_printf("dist=%u mm, speed=%ld mm/s, threshold=%ld mm/s, alarm=%d\r\n",
                          (unsigned)distance_mm,
                          (long)speed_mm_s,
                          (long)threshold_mm_s,
                          overspeed ? 1 : 0);
            } else {
                pc_write_string("distance_invalid\r\n");
            }

            last_pc_output_us = now_us;
        }

        led = !led;
        ThisThread::sleep_for(SAMPLE_PERIOD_MS);
    }
}