#include "at24c02.h"

AT24C02::AT24C02(I2C &i2c, uint8_t address)
    : _i2c(i2c), _addr(address << 1)
{
}

bool AT24C02::is_ready()
{
    char dummy = 0;
    int ret = _i2c.write(_addr, &dummy, 0);
    return ret == 0;
}

bool AT24C02::wait_ready()
{
    // EEPROM 写入后需要内部写周期，轮询 ACK
    for (int i = 0; i < 100; i++) {
        if (is_ready()) {
            return true;
        }
        ThisThread::sleep_for(1ms);
    }

    return false;
}

bool AT24C02::write_byte(uint8_t mem_addr, uint8_t data)
{
    char packet[2];

    packet[0] = static_cast<char>(mem_addr);
    packet[1] = static_cast<char>(data);

    int ret = _i2c.write(_addr, packet, 2);

    if (ret != 0) {
        return false;
    }

    return wait_ready();
}

bool AT24C02::read_byte(uint8_t mem_addr, uint8_t &data)
{
    char addr = static_cast<char>(mem_addr);
    char value = 0;

    // 先写入 EEPROM 内部地址，不发送 STOP
    int ret = _i2c.write(_addr, &addr, 1, true);

    if (ret != 0) {
        return false;
    }

    // 再读 1 字节
    ret = _i2c.read(_addr, &value, 1);

    if (ret != 0) {
        return false;
    }

    data = static_cast<uint8_t>(value);
    return true;
}

bool AT24C02::write(uint8_t mem_addr, const uint8_t *data, size_t length)
{
    if (data == nullptr) {
        return false;
    }

    if ((size_t)mem_addr + length > EEPROM_SIZE) {
        return false;
    }

    size_t written = 0;

    while (written < length) {
        uint8_t current_addr = mem_addr + written;

        // 不能跨 EEPROM 页写
        size_t page_offset = current_addr % PAGE_SIZE;
        size_t page_space = PAGE_SIZE - page_offset;
        size_t remaining = length - written;
        size_t chunk = remaining < page_space ? remaining : page_space;

        char packet[PAGE_SIZE + 1];

        packet[0] = static_cast<char>(current_addr);

        for (size_t i = 0; i < chunk; i++) {
            packet[i + 1] = static_cast<char>(data[written + i]);
        }

        int ret = _i2c.write(_addr, packet, chunk + 1);

        if (ret != 0) {
            return false;
        }

        if (!wait_ready()) {
            return false;
        }

        written += chunk;
    }

    return true;
}

bool AT24C02::read(uint8_t mem_addr, uint8_t *data, size_t length)
{
    if (data == nullptr) {
        return false;
    }

    if ((size_t)mem_addr + length > EEPROM_SIZE) {
        return false;
    }

    char addr = static_cast<char>(mem_addr);

    int ret = _i2c.write(_addr, &addr, 1, true);

    if (ret != 0) {
        return false;
    }

    ret = _i2c.read(_addr, reinterpret_cast<char *>(data), length);

    if (ret != 0) {
        return false;
    }

    return true;
}