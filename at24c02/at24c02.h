#ifndef AT24C02_H
#define AT24C02_H

#include "mbed.h"
#include <cstdint>
#include <cstddef>

class AT24C02 {
public:
    // address 是 7-bit 地址，A0/A1/A2 接 GND 时为 0x50
    AT24C02(I2C &i2c, uint8_t address = 0x50);

    bool write_byte(uint8_t mem_addr, uint8_t data);
    bool read_byte(uint8_t mem_addr, uint8_t &data);

    bool write(uint8_t mem_addr, const uint8_t *data, size_t length);
    bool read(uint8_t mem_addr, uint8_t *data, size_t length);

    bool is_ready();

private:
    static const size_t EEPROM_SIZE = 256;
    static const size_t PAGE_SIZE = 8;

    I2C &_i2c;
    int _addr;

    bool wait_ready();
};

#endif