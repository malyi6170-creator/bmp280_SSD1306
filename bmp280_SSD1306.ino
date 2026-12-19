#include <avr/io.h>
#include <avr/pgmspace.h>
#include <util/delay.h>
#include <stdint.h>

#define OLED_ADDR 0x3C // Стандартный адрес контроллера SSD1306 по I2C
#define BMP_ADDR  0x76 // Адрес BMP280 при SDO на GND (0x77 — если SDO на 3.3V)

// Кастомный шрифт 5x7 во Flash (PROGMEM), чтобы не тратить ОЗУ и не тащить громоздкие таблицы.
// Индексы:
// 0..9   -> '0'..'9'
// 10     -> '.' (точка)
// 11     -> '-' (минус)
// 12     -> '°' (знак градуса)
// 13     -> ' ' (пустое место / пробел)
// 14..17 -> 'М', 'Р', 'Т', 'С' (для подписи "ММ РТ.СТ.")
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

// Последовательность команд инициализации OLED 0.91" (128x32 пикселя, 4 страницы по 8 строк)
static const uint8_t oled_init_cmd[] PROGMEM = {
    0xAE,       // Выключить дисплей на время настройки
    0xD5, 0x80, // Делитель частоты тактирования дисплея по умолчанию
    0xA8, 0x1F, // Коэффициент мультиплексирования = 31 (32 строки по вертикали)
    0xD3, 0x00, // Вертикальное смещение дисплея = 0
    0x40,       // Начальная строка вывода из видеопамяти = 0
    0x8D, 0x14, // Включить внутренний преобразователь заряда (Charge Pump)
    0xA1,       // Нормальная развёртка по горизонтали (SEG remap)
    0xC8,       // Нормальная развёртка по вертикали (COM scan)
    0xDA, 0x02, // Конфигурация COM-пинов, специфичная для панели 128x32
    0x81, 0x8F, // Яркость / контрастность
    0xD9, 0xF1, // Длительность фазы предзаряда (Pre-charge)
    0xDB, 0x40, // Уровень отключения VCOMH
    0xA4,       // Отображать содержимое памяти GDDRAM (не принудительная засветка)
    0xA6,       // Обычная полярность: бит 1 = пиксель светится
    0xAF        // Включить дисплей
};

// Калибровочные коэффициенты из энергонезависимой памяти самого датчика BMP280
static uint16_t dig_T1, dig_P1;
static int16_t  dig_T2, dig_T3, dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
static int32_t  t_fine; // Промежуточный калиброванный параметр температуры, нужен и для расчёта давления

// Предыдущие выведенные значения — чтобы перерисовывать блок только при реальном изменении
static int16_t  last_t10 = 32767;    // Температура в десятых долях градуса (например, 245 = 24.5°C)
static uint16_t last_mmhg10 = 65535; // Давление в десятых долях мм рт. ст. (например, 7562 = 756.2 мм)

// --- Аппаратный I2C (TWI) на регистрах ATmega328P ---
static void twi_init(void) {
    TWSR = 0x00; // Предделитель шины = 1 (биты TWPS1:0 в 0)
    TWBR = 72;   // ~100 кГц при тактовой 16 МГц: F_SCL = 16000000 / (16 + 2 * 72) ≈ 100 кГц
    TWCR = (1 << TWEN); // Включаем модуль TWI
}

static void twi_start(void) {
    // Выставляем TWSTA (условие START), сбрасываем TWINT записью 1, держим TWEN
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT))); // Ждём, пока аппаратный TWI завершит START
}

static void twi_stop(void) {
    // Формируем условие STOP и ждём его завершения (TWSTO сам сбросится в 0)
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    while (TWCR & (1 << TWSTO));
}

static void twi_write(uint8_t data) {
    TWDR = data; // Загружаем байт для отправки
    TWCR = (1 << TWINT) | (1 << TWEN); // Запускаем передачу
    while (!(TWCR & (1 << TWINT))); // Ждём окончания передачи байта
}

static uint8_t twi_read_ack(void) {
    // Читаем байт и отправляем ACK (TWEA), чтобы ведомый готовил следующий байт
    TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWEA);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

static uint8_t twi_read_nack(void) {
    // Читаем последний байт пакета и выдаём NACK (без TWEA), завершая чтение
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

// --- Работа с SSD1306 напрямую по страницам (без буфера кадра в ОЗУ) ---
static void oled_cmd(uint8_t cmd) {
    twi_start();
    twi_write((OLED_ADDR << 1) | 0x00); // Адрес дисплея + бит записи (0)
    twi_write(0x00);                     // Control byte: 0x00 = следом идёт управляющая команда
    twi_write(cmd);                      // Сам код команды
    twi_stop();
}

static void oled_set_cursor(uint8_t col, uint8_t page) {
    oled_cmd(0xB0 | (page & 0x03));       // Выбираем страницу 0..3 (каждая по 8 пикселей в высоту)
    oled_cmd(0x00 | (col & 0x0F));        // Младшие 4 бита начального столбца (0..127)
    oled_cmd(0x10 | ((col >> 4) & 0x0F)); // Старшие 4 бита начального столбца
}

// Очистка прямоугольной области экрана (в страницах по высоте и пикселях по ширине)
static void oled_clear_area(uint8_t col_start, uint8_t width, uint8_t page_start, uint8_t pages) {
    for (uint8_t p = 0; p < pages; p++) {
        oled_set_cursor(col_start, page_start + p);
        twi_start();
        twi_write((OLED_ADDR << 1) | 0x00);
        twi_write(0x40); // Control byte: 0x40 = поток байтов данных видеопамяти
        for (uint8_t i = 0; i < width; i++) {
            twi_write(0x00); // Заполняем нулями (гасим пиксели)
        }
        twi_stop();
    }
}

static void oled_clear_all(void) {
    oled_clear_area(0, 128, 0, 4); // Полная очистка экрана 128x32
}

static void oled_init(void) {
    for (uint8_t i = 0; i < sizeof(oled_init_cmd); i++) {
        oled_cmd(pgm_read_byte(&oled_init_cmd[i]));
    }
    oled_clear_all();
}

// Преобразует младшие 4 бита (один полубайт вертикального столбика) в 8 бит,
// удваивая каждый бит по вертикали: бит0 -> биты 0..1, бит1 -> биты 2..3 и т.д.
static uint8_t stretch_nibble(uint8_t n) {
    uint8_t r = 0;
    if (n & 0x01) r |= 0x03;
    if (n & 0x02) r |= 0x0C;
    if (n & 0x04) r |= 0x30;
    if (n & 0x08) r |= 0xC0;
    return r;
}

// Выводит крупный символ высотой 16 пикселей (2 страницы) начиная с заданной страницы
static void oled_print_big_char(uint8_t col, uint8_t start_page, uint8_t idx) {
    if (idx == 10) {
        // Отдельная отрисовка десятичной точки: компактная, шириной 4 пикселя
        for (uint8_t half_idx = 0; half_idx < 2; half_idx++) {
            oled_set_cursor(col, start_page + half_idx);
            twi_start();
            twi_write((OLED_ADDR << 1) | 0x00);
            twi_write(0x40);
            uint8_t dot_b = (half_idx == 1) ? 0x30 : 0x00; // Точка в нижней части символа
            twi_write(0x00);
            twi_write(dot_b);
            twi_write(dot_b);
            twi_write(0x00);
            twi_stop();
        }
        return;
    }

    // Обычный символ 5x7 масштабируем в 2 раза по вертикали (2 страницы) и в 2 раза по горизонтали
    for (uint8_t half_idx = 0; half_idx < 2; half_idx++) {
        oled_set_cursor(col, start_page + half_idx);
        twi_start();
        twi_write((OLED_ADDR << 1) | 0x00);
        twi_write(0x40);
        for (uint8_t i = 0; i < 5; i++) {
            uint8_t b = pgm_read_byte(&font5x7[idx][i]);
            uint8_t half = (half_idx == 0) ? (b & 0x0F) : (b >> 4); // Нижняя или верхняя половина 8-битного столбца
            uint8_t s = stretch_nibble(half);
            twi_write(s); // Первый столбец удвоенной ширины
            twi_write(s); // Второй столбец удвоенной ширины
        }
        twi_write(0x00); // Межсимвольный зазор 2 пикселя
        twi_write(0x00);
        twi_stop();
    }
}

// Вывод мелкого символа 5x7 (на одну страницу высотой 8 пикселей)
static void oled_print_small_char(uint8_t col, uint8_t page, uint8_t idx) {
    oled_set_cursor(col, page);
    twi_start();
    twi_write((OLED_ADDR << 1) | 0x00);
    twi_write(0x40);
    for (uint8_t i = 0; i < 5; i++) {
        twi_write(pgm_read_byte(&font5x7[idx][i]));
    }
    twi_write(0x00); // Промежуток 1 пиксель между мелкими буквами
    twi_stop();
}

// Рисует подпись "ММ. РТ.СТ." в правом нижнем углу (страница 3, справа от числа давления)
static void oled_print_mmhg_label(void) {
    static const uint8_t label[] PROGMEM = {14, 14, 13, 15, 16, 10, 13, 17, 16, 10}; // М М   Р Т .   С Т .
    uint8_t x = 76;
    for (uint8_t i = 0; i < sizeof(label); i++) {
        uint8_t idx = pgm_read_byte(&label[i]);
        uint8_t w = (idx == 10) ? 3 : 6; // Для точки шаг короче, для букв/пробела — 6 px
        oled_print_small_char(x, 3, idx);
        x += w;
    }
}

// --- Работа с датчиком BMP280 ---
static void bmp_write_reg(uint8_t reg, uint8_t val) {
    twi_start();
    twi_write((BMP_ADDR << 1) | 0x00); // Запись
    twi_write(reg);                      // Адрес регистра BMP280
    twi_write(val);                      // Записываемое значение
    twi_stop();
}

static void bmp_read_bytes(uint8_t reg, uint8_t *buf, uint8_t len) {
    twi_start();
    twi_write((BMP_ADDR << 1) | 0x00); // Выбираем датчик для записи указателя регистра
    twi_write(reg);                      // Указываем стартовый адрес регистра
    twi_start();                         // Повторный START (Repeated START) без освобождения шины
    twi_write((BMP_ADDR << 1) | 0x01); // Переключаемся на чтение (бит 0 = 1)
    for (uint8_t i = 0; i < len; i++) {
        if (i < len - 1) {
            buf[i] = twi_read_ack();
        } else {
            buf[i] = twi_read_nack();
        }
    }
    twi_stop();
}

static void bmp_init(void) {
    bmp_write_reg(0xE0, 0xB6); // Программный сброс (soft reset) через регистр 0xE0
    _delay_ms(10);             // Даём датчику время на перезапуск после сброса

    uint8_t cal[24];
    bmp_read_bytes(0x88, cal, 24); // Считываем 24 байта калибровочных констант (0x88..0x9F)

    // Собираем unsigned и signed 16-битные коэффициенты из младшего и старшего байтов (little-endian)
    dig_T1 = (uint16_t)((cal[1] << 8) | cal[0]);
    dig_T2 = (int16_t)((cal[3] << 8) | cal[2]);
    dig_T3 = (int16_t)((cal[5] << 8) | cal[4]);
    dig_P1 = (uint16_t)((cal[7] << 8) | cal[6]);
    dig_P2 = (int16_t)((cal[9] << 8) | cal[8]);
    dig_P3 = (int16_t)((cal[11] << 8) | cal[10]);
    dig_P4 = (int16_t)((cal[13] << 8) | cal[12]);
    dig_P5 = (int16_t)((cal[15] << 8) | cal[14]);
    dig_P6 = (int16_t)((cal[17] << 8) | cal[16]);
    dig_P7 = (int16_t)((cal[19] << 8) | cal[18]);
    dig_P8 = (int16_t)((cal[21] << 8) | cal[20]);
    dig_P9 = (int16_t)((cal[23] << 8) | cal[22]);

    // Регистр ctrl_meas (0xF4): оверсэмплинг температуры x1 (001), давления x4 (011), Normal mode (11) -> 0x2F
    bmp_write_reg(0xF4, 0x2F);
    // Регистр config (0xF5): интервал ожидания в Normal mode 500 мс (100), IIR-фильтр x4 (010), SPI3W выкл -> 0x88
    bmp_write_reg(0xF5, 0x88);
}

// Компенсация температуры по формуле Bosch (возвращает градусы * 100, например 2435 = 24.35°C)
static int32_t bmp_compensate_T(int32_t adc_T) {
    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    return (t_fine * 5 + 128) >> 8;
}

// Компенсация давления по формуле Bosch (возвращает давление в Паскалях, формат Q24.8 со сдвигом >> 8)
static uint32_t bmp_compensate_P(int32_t adc_P) {
    int64_t var1, var2, p;
    var1 = ((int64_t)t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)dig_P6;
    var2 = var2 + ((var1 * (int64_t)dig_P5) << 17);
    var2 = var2 + (((int64_t)dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)dig_P3) >> 8) + ((var1 * (int64_t)dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)dig_P1) >> 33;

    if (var1 == 0) {
        return 0; // Защита от деления на ноль
    }

    p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)dig_P8) * p) >> 19;

    p = ((p + var1 + var2) >> 8) + (((int64_t)dig_P7) << 4);
    return (uint32_t)(p >> 8);
}

// Верхний этаж экрана (страницы 0..1): температура с точностью до 0.1°C и значок "°С"
static void draw_temperature(int32_t temp100) {
    // Округляем сотые доли градуса до десятых с учётом знака (плюс/минус)
    int16_t t10 = (int16_t)((temp100 >= 0) ? ((temp100 + 5) / 10) : ((temp100 - 5) / 10));
    if (t10 == last_t10) return; // Если десятая доля не изменилась — экран не трогаем
    last_t10 = t10;

    uint8_t neg = (t10 < 0);
    uint16_t abs_t10 = neg ? (uint16_t)(-t10) : (uint16_t)t10;

    uint8_t x = 2;
    oled_print_big_char(x, 0, neg ? 11 : 13); x += 12; // Знак '-' или пробел (x становится 14)

    uint8_t tens = (uint8_t)(abs_t10 / 100);
    oled_print_big_char(x, 0, tens ? tens : 13); x += 12; // Десятки (скрываем ведущий ноль)
    oled_print_big_char(x, 0, (uint8_t)((abs_t10 / 10) % 10)); x += 12; // Единицы
    oled_print_big_char(x, 0, 10); x += 4; // Десятичная точка (узкий шаг 4 px)
    oled_print_big_char(x, 0, (uint8_t)(abs_t10 % 10)); x += 12; // Десятые доли
    oled_print_big_char(x, 0, 12); x += 12; // Символ '°'
    oled_print_big_char(x, 0, 17);         // Символ 'С' (из кириллического набора шрифта)
}

// Нижний этаж экрана (страницы 2..3): давление в мм рт. ст. с десятыми долями
static void draw_pressure(uint32_t press_pa) {
    // Переводим Паскали в десятые доли мм рт. ст.: 1 мм рт. ст. ≈ 133.322 Па -> * 75 / 1000
    uint16_t mmhg10 = (uint16_t)((((uint64_t)press_pa * 75ULL) + 500ULL) / 1000ULL);
    if (mmhg10 == last_mmhg10) return; // Перерисовываем только при изменении показания
    last_mmhg10 = mmhg10;

    // Чистим левую часть нижних двух страниц (0..74), чтобы не оставалось следов при смене разрядов
    oled_clear_area(0, 74, 2, 2);

    uint8_t px = 14; // Выравниваем начало цифр давления по левому краю цифр температуры
    oled_print_big_char(px, 2, (uint8_t)((mmhg10 / 1000) % 10)); px += 12; // Тысячи (сотни мм)
    oled_print_big_char(px, 2, (uint8_t)((mmhg10 / 100) % 10));  px += 12; // Сотни (десятки мм)
    oled_print_big_char(px, 2, (uint8_t)((mmhg10 / 10) % 10));   px += 12; // Единицы мм
    oled_print_big_char(px, 2, 10); px += 4; // Десятичная точка
    oled_print_big_char(px, 2, (uint8_t)(mmhg10 % 10)); // Десятые доли мм. рт. ст.
}

void setup(void) {
    twi_init();
    oled_init();
    bmp_init();
    oled_print_mmhg_label(); // Подпись "ММ РТ.СТ." статична, рисуем её один раз при старте
    _delay_ms(100);
}

void loop(void) {
    uint8_t raw[6];
    // Читаем 6 байт подряд с регистра 0xF7: press_msb..xlsb (0..2) и temp_msb..xlsb (3..5)
    bmp_read_bytes(0xF7, raw, 6);

    // Собираем 20-битные сырые значения АЦП давления и температуры из старших бит трёх байтов
    int32_t adc_P = (int32_t)((((uint32_t)raw[0]) << 12) | (((uint32_t)raw[1]) << 4) | (((uint32_t)raw[2]) >> 4));
    int32_t adc_T = (int32_t)((((uint32_t)raw[3]) << 12) | (((uint32_t)raw[4]) << 4) | (((uint32_t)raw[5]) >> 4));

    int32_t temp100 = bmp_compensate_T(adc_T);
    uint32_t press_pa = bmp_compensate_P(adc_P);

    draw_temperature(temp100);
    draw_pressure(press_pa);

    _delay_ms(500); // Опрашиваем датчик каждые полсекунды
}
