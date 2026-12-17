#include "PinNamesTypes.h"
#include "mbed.h"
#include <cstdint>
#include <cstring>

#include "pin_config.hpp"
#include "address_mapping.hpp"

EventQueue queue = EventQueue{EVENTS_EVENT_SIZE * 32};
SPI gauge(PIN_MOSI, PIN_MISO, PIN_SCK);
DigitalOut cs(PIN_CS, 1);

constexpr uint8_t DEV_ADDR = 0b01;
constexpr uint8_t CMD_INC_READ = 0b11;
constexpr uint8_t CMD_STATIC_READ = 0b01;
constexpr uint8_t CMD_INC_WRITE = 0b10;

constexpr uint8_t CMD_FAST_START = 0b1010;

constexpr uint8_t STATUS_DR = 0x04; // Bit for DR status flag

Timer timer;                       // timer.start() in init()
int32_t latest[4] = {};
uint8_t seen = 0;

// Diagnostics
uint32_t bad_status = 0,  bad_frames = 0, missed_cycles = 0;

void initADC();

uint8_t cmdByte(uint8_t addr, uint8_t action);
uint8_t sendReadCMD(uint8_t addr);
uint8_t sendWriteCMD(uint8_t addr);
uint8_t startConversion();
bool statusOk(uint8_t status);
bool dataRdy(uint8_t status);

void write8(uint8_t reg, uint8_t data);
void write24(uint8_t reg, uint32_t data);
uint8_t read8(uint8_t reg);
uint16_t read16(uint8_t reg);
uint32_t read32(uint8_t reg);
uint32_t read32_raw();

void printRow();
void printDebug();

void pollADC(int num_times);

int32_t signExtend25(uint32_t raw);

int main() {
    queue.call(initADC);

    queue.dispatch_forever();

    return 0;
}

void initADC() {
    cs = 1;

    gauge.format(8, 0);
    gauge.frequency(300'000);

    printf("Configuring!\n");
    // Ext Voltage Reference, Internal Clock with no output, No Current Source, ADC Standby Mode
    write8(CONFIG0, 0b01100010);
    if (read8(CONFIG0) != 0b01100010) printf("CONFIG0 not correct\n");

    // No Prescaler, OSR = 256
    write8(CONFIG1, 0b00001100);
    if (read8(CONFIG1) != 0b00001100) printf("CONFIG1 not correct\n");

    // Current Bias = 1x, x64 Gain
    write8(CONFIG2, 0b10111001);
    if (read8(CONFIG2) != 0b10111001) printf("CONFIG2 not correct\n");

    // Continuous Conversion Mode, 32 bit output with Channel ID, no checksum
    write8(CONFIG3, 0b11110000);
    if (read8(CONFIG3) != 0b11110000) printf("CONFIG3 not correct\n");

    // Using ~IRQ Pin with pull up
    write8(IRQ, 0b00000011);

    // SCAN[15:0] selects channels to scan through
    write24(SCAN, 0b000000000000111100000000);

    // Conversion start
    uint8_t val = startConversion();
    printf("Status: %02x (%s)\n", val, statusOk(val) ? "ok" : "BAD");


    bad_status = bad_frames = missed_cycles = 0;
    queue.call(pollADC, 1000);
    
    printf("t_us,radial,right,center,left\n");
    timer.start();
}

bool checkDR(uint32_t &raw) {
    cs = 0;

    uint8_t status = gauge.write(cmdByte(ADCDATA, CMD_STATIC_READ));

    bool ok = statusOk(status);
    bool ready = ok && dataRdy(status);

    if (ready) raw = read32_raw();

    cs = 1;
    
    if (!ok) bad_status++;
    return ready;
}

void pollADC(int num_times) {
    uint32_t raw;
    auto start = timer.elapsed_time();
    auto last_ok = start;
    int i = 0, dumped = 0;
    const char* why = "done";

    while (i < num_times) {
        auto now = timer.elapsed_time();
        if (now - last_ok > 100ms) { why = "no-data timeout"; break; }
        if (now - start > 5s)      { why = "5s cap"; break; }
        if (bad_status > 1000)     { why = "bad_status"; break; }

        if (!checkDR(raw)) continue;
        last_ok = now;

        if (dumped < 40) {
            printf("# t=%u raw=%08lx\n", (unsigned)now.count(), (unsigned long)raw);
            dumped++;
        }

        uint8_t ch = raw >> 28;
        if (ch < 0x8 || ch > 0xB) { bad_frames++; continue; }

        latest[0xB - ch] = signExtend25(raw);   // signed 24-bit value
        seen |= 1 << (0xB - ch);

        if (ch == 0x8) { 
            if (seen == 0xF) {
                printRow();
            } else {
                missed_cycles++;
            }
            seen = 0;
        }
        i++;
    }
    printf("# exit: %s after %d frames\n", why, i);
    printf("# CONFIG0=%02x CONFIG3=%02x IRQ=%02x SCAN=%06lx\n",
           read8(CONFIG0), read8(CONFIG3), read8(IRQ),
           (unsigned long)(read32(SCAN) >> 8));
    printDebug();
}

void printRow() {
    printf("%u,%d,%d,%d,%d\n", (unsigned) timer.elapsed_time().count(),
            (int) latest[0], (int) latest[1], (int) latest[2], (int) latest[3]);
}

void printDebug() {
    printf("# bad_status=%u bad_frames=%u, missed_cycles=%u\n",
           (unsigned)bad_status, (unsigned)bad_frames, (unsigned)missed_cycles);
}

// CMD Byte Functions
uint8_t cmdByte(uint8_t addr, uint8_t action) {
    uint8_t cmd = (DEV_ADDR << 6)
                | ((addr & 0x0F) << 2)
                | (action & 0x03);

    return cmd;
}

uint8_t sendReadCMD(uint8_t addr) {
    return gauge.write(cmdByte(addr, CMD_INC_READ));
}

uint8_t sendWriteCMD(uint8_t addr) {
    return gauge.write(cmdByte(addr, CMD_INC_WRITE));
}

uint8_t startConversion() {
    cs = 0;
    uint8_t val = gauge.write(cmdByte(CMD_FAST_START, 0b00));
    cs = 1;

    return val;
}

bool statusOk(uint8_t status) {
    return (status & 0b11000000) == 0 && ((status >> 4) & 0b11) == DEV_ADDR;
}

bool dataRdy(uint8_t status) {
    return !(status & STATUS_DR);
}

// Write CMDs
void write8(uint8_t addr, uint8_t data) {
    cs = 0;
    sendWriteCMD(addr);
    gauge.write(data);
    cs = 1;
}

void write24(uint8_t addr, uint32_t data) {
    cs = 0;
    sendWriteCMD(addr);

    gauge.write((data >> 16) | 0x00);
    gauge.write((data >> 8) | 0x00);
    gauge.write(data | 0x00);

    cs = 1;
}

// Read CMDs
uint8_t read8(uint8_t addr) {
    cs = 0;
    
    sendReadCMD(addr);
    uint8_t d =  gauge.write(0x00);
    
    cs = 1;
    return d;
}

uint16_t read16(uint8_t addr) {
    cs = 0;

    sendReadCMD(addr);
    uint16_t d = 0;
    for (int i = 0; i < 2; i++) d = (d << 8) | gauge.write(0x00);

    cs = 1;
    return d;
}

uint32_t read32(uint8_t addr) {
    cs = 0;

    sendReadCMD(addr);
    // uint32_t d =  gauge.write(0x000000);

    uint32_t d = read32_raw();

    cs = 1;
    return d;
}

uint32_t read32_raw() {
    uint32_t d = 0;
    for (int i = 0; i < 4; i++) d = (d << 8) | gauge.write(0x00);

    return d;
}

int32_t signExtend25(uint32_t raw) {
    int32_t v = raw & 0x1FFFFFF;
    if (v & 0x1000000) v -= 0x2000000;
    return v;
}