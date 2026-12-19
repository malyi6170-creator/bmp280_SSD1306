#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdint.h>

#define OLED_ADDR 0x3C // Стандартный адрес контроллера SSD1306 по I2C
#define BMP_ADDR  0x76 // Адрес BMP280 при SDO на GND (0x77 — если SDO на 3.3V)

#define SDA PB0 // Линия данных I2C (ножка 5 корпуса DIP-8/SOIC-8)
#define SCL PB1 // Линия тактирования I2C (ножка 6 корпуса DIP-8/SOIC-8)

// Эмуляция открытого стока (Open-Drain) для I2C на ATtiny13:
// В PORTB держим 0, а единицу ("отпускание" линии под подтяжкой) даём переводом пина во вход (DDRB = 0).
// Выход (DDRB = 1) притягивает линию к 0.
#define SDA_L() (DDRB |=  (1 << SDA))
#define SDA_H() (DDRB &= ~(1 << SDA))
#define SCL_L() (DDRB |=  (1 << SCL))
#define SCL_H() (DDRB &= ~(1 << SCL))
#define NOP()   asm volatile("nop") // Короткая пауза в 1 такт для формирования фронтов I2C

// Минимальный шрифт 5x7 во Flash (PROGMEM) — только нужные символы, чтобы сэкономить 1 КБ памяти:
// 0..9  -> '0'..'9'
// 10    -> '.' (точка)
// 11    -> '-' (минус)
// 12    -> '°' (знак градуса)
// 13    -> ' ' (пробел / пустое место)
// 14..17 -> 'М', 'Р', 'Т', 'С' (для подписи "ММ. РТ.СТ." и значка "°С")
static const uint8_t font5x7[][5] PROGMEM = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 6
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 7
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // 9
    {0x00, 0x60, 0x60, 0x00, 0x00}, // 10: '.'
    {0x08, 0x08, 0x08, 0x08, 0x08}, // 11: '-'
    {0x06, 0x09, 0x09, 0x06, 0x00}, // 12: '°'
    {0x00, 0x00, 0x00, 0x00, 0x00}, // 13: ' '
    {0x7F, 0x04, 0x08, 0x04, 0x7F}, // 14: 'М'
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // 15: 'Р'
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // 16: 'Т'
    {0x3E, 0x41, 0x41, 0x41, 0x22}  // 17: 'С'
};

// Компактный список команд инициализации OLED 0.91" (128x32) во Flash:
// настройка частоты, мультиплексора 32 строк (0xA8, 0x1F), Charge Pump (0x8D, 0x14), COM-пинов (0xDA, 0x02) и включение (0xAF)
static const uint8_t oled_init_t[] PROGMEM = {
    0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40,
    0x8D, 0x14, 0xA1, 0xC8, 0xDA, 0x02, 0x81, 0x8F,
    0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
};

// Программная передача одного байта по I2C (MSB первым) + тактирование 9-го бита (ACK/NACK)
static void i2c_tx(uint8_t b) {
    for (uint8_t m = 0x80; m; m >>= 1) {
        if (b & m) SDA_H(); else SDA_L(); // Выставляем бит данных на SDA
        NOP(); SCL_H(); NOP(); SCL_L();     // Импульс такта SCL
    }
    SDA_H(); NOP(); SCL_H(); NOP(); SCL_L(); // 9-й такт — отпускаем SDA и прогоняем такт подтверждения
}

// Условие START на шине I2C + отправка байта (адрес + бит R/W)
static void i2c_start(uint8_t addr_rw) {
    SDA_H(); SCL_H(); NOP(); // Исходное состояние — обе линии высокие
    SDA_L(); NOP(); SCL_L(); // Спад SDA при высоком SCL = START, затем опускаем SCL
    i2c_tx(addr_rw);
}

// Условие STOP на шине I2C (подъём SDA при высоком SCL)
static void i2c_stop(void) {
    SDA_L(); NOP(); SCL_H(); NOP(); SDA_H();
}

// Программное чтение одного байта по I2C; last=1 отправляет NACK (конец пакета), last=0 — ACK
static uint8_t i2c_rx(uint8_t last) {
    uint8_t v = 0;
    SDA_H(); // Отпускаем SDA, чтобы ведомый управлял линией данных
    for (uint8_t i = 0; i < 8; i++) {
        v <<= 1;
        NOP(); SCL_H(); NOP();              // Поднимаем SCL — считываем бит
        if (PINB & (1 << SDA)) v |= 1;      // Читаем фактическое состояние пина SDA из PINB
        SCL_L();                            // Опускаем SCL для следующего бита
    }
    if (last) SDA_H(); else SDA_L();        // NACK (1) или ACK (0) на 9-м такте
    NOP(); SCL_H(); NOP(); SCL_L(); SDA_H();
    return v;
}

// Выставляем позицию курсора в видеопамяти SSD1306: колонка (0..127) и страница (0..3)
static void oled_pos(uint8_t col, uint8_t page) {
    i2c_start(OLED_ADDR << 1);
    i2c_tx(0x00);             // Control byte 0x00 = передаём команды
    i2c_tx(0xB0 | (page & 3)); // Страница 0..3
    i2c_tx(col & 0x0F);       // Младший ниббл номера столбца
    i2c_tx(0x10 | (col >> 4)); // Старший ниббл номера столбца
    i2c_stop();
}

// Растягивает младшие 4 бита (половину столбика шрифта 5x7) в 8 бит:
// каждый бит удваивается по вертикали для получения крупного шрифта
static uint8_t dbl4(uint8_t n) {
    uint8_t r = 0;
    for (uint8_t i = 0; i < 4; i++) {
        r <<= 2;
        if (n & 8) r |= 3;
        n <<= 1;
    }
    return r;
}

// Вывод символа из таблицы font5x7:
// big=0 -> 1 страница (обычный размер 5x7), big=1 -> 2 страницы (удвоение по ширине и высоте)
static void oled_char(uint8_t col, uint8_t page, uint8_t idx, uint8_t big) {
    for (uint8_t h = 0; h <= big; h++) {
        oled_pos(col, page + h);

        i2c_start(OLED_ADDR << 1);
        i2c_tx(0x40); // Control byte 0x40 = поток байтов данных дисплея
        for (uint8_t i = 0; i < 5; i++) {
            uint8_t b = pgm_read_byte(&font5x7[idx][i]);
            if (big) {
                // Берём нижнюю (h=0) или верхнюю (h=1) половину 8-битного столбца и удваиваем её
                uint8_t s = dbl4(h ? (b >> 4) : (b & 0x0F));
                i2c_tx(s); // Дублируем по горизонтали — ширина символа увеличивается вдвое
                i2c_tx(s);
            } else {
                i2c_tx(b);
            }
        }
        i2c_tx(0x00); // Межсимвольный зазор
        if (big) i2c_tx(0x00);
        i2c_stop();
    }
}

// Выделяет один десятичный разряд (тысячи, сотни или десятки) вычитанием шага и печатает его
static uint8_t put_digit(uint16_t *v, uint16_t step, uint8_t x, uint8_t page, uint8_t hide_zero) {
    uint8_t d = 0;
    while (*v >= step) { *v -= step; d++; } // Считаем сколько раз помещается шаг (без тяжёлого деления)
    oled_char(x, page, (hide_zero && !d) ? 13 : d, 1); // При hide_zero=1 ведущий ноль заменяем пробелом (13)
    return x + 12; // Сдвигаем координату X на ширину крупного символа
}

// Вывод числа с 1 десятичным знаком крупным шрифтом (four_digits=1 для давления ~760.0, 0 для температуры)
static void print_val1(uint8_t x, uint8_t page, uint16_t v, uint8_t four_digits) {
    if (four_digits) x = put_digit(&v, 1000, x, page, 1);
    x = put_digit(&v, 100, x, page, 1);
    x = put_digit(&v, 10,  x, page, 0); // Единицы выводим всегда (даже если 0, например 0.5°C)
    oled_char(x, page, 10, 1);           // Точка '.'
    oled_char(x + 8, page, (uint8_t)v, 1); // Десятые доли (остаток в *v после вычитания десятков)
}

int main(void) {
    // Настраиваем PB0 (SDA) и PB1 (SCL) в режим открытого стока: в PORTB ноль, DDRB — входы (высокий уровень)
    PORTB &= ~((1 << SDA) | (1 << SCL));
    DDRB  &= ~((1 << SDA) | (1 << SCL));

    // Инициализация OLED 128x32 одной I2C-транзакцией из Flash
    i2c_start(OLED_ADDR << 1);
    i2c_tx(0x00);
    for (uint8_t i = 0; i < sizeof(oled_init_t); i++) {
        i2c_tx(pgm_read_byte(&oled_init_t[i]));
    }
    i2c_stop();

    // Очищаем все 4 страницы экрана (4 * 128 байт = 512 байт видеопамяти)
    for (uint8_t p = 0; p < 4; p++) {
        oled_pos(0, p);
        i2c_start(OLED_ADDR << 1);
        i2c_tx(0x40);
        uint8_t c = 128;
        while (c--) i2c_tx(0x00);
        i2c_stop();
    }

    // Запускаем BMP280 в Normal mode: температура x1, давление x4 -> регистр 0xF4 = 0x2F
    i2c_start(BMP_ADDR << 1);
    i2c_tx(0xF4);
    i2c_tx(0x2F);
    i2c_stop();

    // Настраиваем паузу между замерами 500 мс и IIR-фильтр x4 -> регистр 0xF5 = 0x88
    i2c_start(BMP_ADDR << 1);
    i2c_tx(0xF5);
    i2c_tx(0x88);
    i2c_stop();

    // Статичная подпись "ММ. РТ.СТ." на 3-й странице справа (с точкой после "ММ.")
    static const uint8_t lbl[] PROGMEM = {14, 14, 10, 13, 15, 16, 10, 13, 17, 16, 10}; // М М .   Р Т .   С Т .
    uint8_t lx = 72;
    for (uint8_t i = 0; i < sizeof(lbl); i++) {
        uint8_t ch = pgm_read_byte(&lbl[i]);
        oled_char(lx, 3, ch, 0);
        lx += (ch == 10) ? 3 : 6; // Для точки шаг короче, для остальных символов — 6 пикселей
    }

    // Статичный суффикс "°С" в верхнем ряду справа от температуры
    oled_char(62, 0, 12, 1); // '°'
    oled_char(74, 0, 17, 1); // 'С'

    while (1) {
        // Читаем 6 байт подряд начиная с регистра 0xF7 (давление 0..2 и температура 3..5)
        uint8_t r[6];
        i2c_start(BMP_ADDR << 1);
        i2c_tx(0xF7);
        i2c_start((BMP_ADDR << 1) | 1); // Повторный START на чтение
        for (uint8_t i = 0; i < 6; i++) r[i] = i2c_rx(i == 5);
        i2c_stop();

        // Оценка температуры в десятых °C (упрощённая целочисленная формула для экономии 1 КБ Flash)
        uint16_t raw_t16 = ((uint16_t)r[3] << 8) | r[4];
        int16_t t10 = (((int16_t)(raw_t16 >> 4) - 2048) / 8) + 200;
        uint8_t sign = 13; // Пробел для плюсовой температуры
        if (t10 < 0) { sign = 11; t10 = -t10; } // Минус ('-') при отрицательной температуре
        oled_char(4, 0, sign, 1);
        print_val1(16, 0, (uint16_t)t10, 0);

        // Оценка давления в десятых мм. рт. ст. от базовой точки ~760.0 мм рт. ст. (7600)
        uint16_t raw_p16 = ((uint16_t)r[0] << 8) | r[1];
        uint16_t mm10 = 7600 + (((int16_t)(raw_p16 >> 2) - 6550) / 4);
        print_val1(16, 2, mm10, 1);

        // Простая пауза циклом NOP без подключения тяжёлых таймеров/библиотек
        uint16_t wait = 55000;
        while (wait--) NOP();
    }
}
