#ifndef OLED_H
#define OLED_H

#include "mbed.h"
#include <cstdint>
#include <cstddef>

class OLED {
public:
    OLED(I2C &i2c, uint8_t address = 0x3C);

    void init();
    void clear();
    void update();

    void set_cursor(uint8_t row, uint8_t col);
    void put_char(char c);
    void print(const char *str);
    void print_at(uint8_t row, uint8_t col, const char *str);

private:
    static const uint8_t WIDTH = 128;
    static const uint8_t HEIGHT = 64;
    static const uint8_t PAGES = 8;
    static const uint16_t BUFFER_SIZE = WIDTH * HEIGHT / 8;

    I2C &_i2c;
    int _addr;

    uint8_t _buffer[BUFFER_SIZE];
    uint8_t _row;
    uint8_t _col;

    void write_command(uint8_t cmd);
    void write_data(const uint8_t *data, size_t length);
    void draw_char(uint8_t row, uint8_t col, char c);
};

#endif