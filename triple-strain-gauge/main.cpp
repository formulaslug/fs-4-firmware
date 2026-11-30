#include "PinNamesTypes.h"
#include "mbed.h"
#include <cstdint>
#include <cstring>

#include "pin_config.hpp"
#include "address_mapping.hpp"

EventQueue queue = EventQueue{EVENTS_EVENT_SIZE * 32};
SPI gauge(PIN_MOSI, PIN_MISO, PIN_SCK);
DigitalOut cs(PIN_CS, 1); // testing setting to 1 to see if bad itself
InterruptIn irq(PIN_IRQ);

uint8_t dev_address = 0b01;

void init();
void pollADC();

void selectWriteAddress(uint8_t addr);
void selectReadAddress(uint8_t addr);

void write8(uint8_t addr, uint8_t data);
void write24(uint8_t addr, uint32_t data);
uint8_t read8(uint8_t addr);
uint16_t read16(uint8_t addr);
uint32_t read32(uint8_t addr);

int main() {
    init();
    return 0;
}

void init() {
    printf("Initializing!\n");

    irq.mode(PullUp);
    irq.fall(&pollADC);

    printf("Set IRQ!\n");
    
    cs = 1;
    printf("Set CS!\n");
    gauge.format(8, 0);
    printf("Set format!\n");
    gauge.frequency(20'000'000);
    printf("Set freq!\n");

    cs = 0;

    uint8_t check1 = read8(CONFIG0);
    printf("%x vs %x\n", check1, 0b00100010);

    printf("Configuring!\n");
    // Ext Voltage Reference, Internal Clock with no output, No Current Source, ADC Standby Mode
    write8(CONFIG0, 0b01100010); //01011100
    printf("CONFIG0!\n");

    // No Prescaler, OSR = 256
    write8(CONFIG1, 0b00001100);
    printf("CONFIG1!\n");

    // Current Bias = 1x, x64 Gain
    write8(CONFIG2, 0b10111001);
    printf("CONFIG2!\n");

    // Continuous Conversion Mode, 32 bit output with Channel ID, no checksum
    write8(CONFIG3, 0b11110000);
    printf("CONFIG3!\n");

    // Using ~IRQ Pin with pull up
    write8(IRQ, 0b00000011);
    printf("IRQ!\n");

    // SCAN[15:0] selects channels to scan through
    write24(SCAN, 0b000000000000111100000000);
    printf("SCAN!\n");

    uint8_t check = read8(CONFIG0);
    printf("%x vs %x\n", check, 0b00100010);

    // Converstion state on device with address 00
    gauge.write(0b00101000);

    cs = 1;
}

void pollADC() {
    printf("Polling ADC");
    cs = 0;
    uint32_t data = read32(ADCDATA);
    cs = 1;
    uint8_t channel = data >> 28;
    data = (data & 0x1FFFFFF);

    if (channel == 0x8) {
        printf("Data from Left Gauge: 0b%" PRIu32 "\n", data);
    } else if (channel == 0x9) {
        printf("Data from Center Gauge: 0b%" PRIu32 "\n", data);
    } else if (channel == 0xA) {
        printf("Data from Right Gauge: 0b%" PRIu32 "\n", data);
    } else if (channel == 0xB) {
        printf("Data from Radial Gauge: 0b%" PRIu32 "\n", data);
    } else {
        printf("Data from unknown channel (0b%" PRIu8 "): 0b%" PRIu32 "\n", channel, data);
    }
}

void selectWriteAddress(uint8_t addr) {
    const uint8_t txBuf[1] = {
      (uint8_t)(dev_address << 6
        | (addr << 2 & 0b00111100)
        | 0xA) // Incremental Read Mode (00000011)
    };
    gauge.write(txBuf, sizeof(txBuf), nullptr, 0);
}

void selectReadAddress(uint8_t addr) {
    const uint8_t txBuf[1] = {
      (uint8_t)(dev_address << 6 //0b01
        | (addr << 2 & 0b00111100)
        | 0xB) // Single Write Mode (00000010)
    };
   gauge.write(txBuf, sizeof(txBuf), nullptr, 0);
}

void write8(uint8_t addr, uint8_t data) {
    cs = 0;
    selectWriteAddress(addr);
    gauge.write(data);
    cs = 1;
}

void write24(uint8_t addr, uint32_t data) {
    cs = 0;
    selectWriteAddress(addr);
    gauge.write(data | 0x00);
    gauge.write((data >> 8) | 0x00);
    gauge.write((data >> 16) | 0x00);
    cs = 1;
}


uint8_t read8(uint8_t addr) {
    cs = 0;
    
    selectReadAddress(addr);
    uint8_t d =  gauge.write(0x00);
    
    cs = 1;
    return d;
}

uint16_t read16(uint8_t addr) {
    cs = 0;

    selectReadAddress(addr);
    uint16_t d =  gauge.write(0x00);
    d |=  gauge.write(0x00) << 8;

    cs = 1;
    return d;
}

uint32_t read32(uint8_t addr) {
    cs = 0;

    selectReadAddress(addr);
    // uint32_t d =  gauge.write(0x000000);
    uint32_t d =  gauge.write(0x00);
    d |=  gauge.write(0x00) << 8;
    d |=  gauge.write(0x00) << 16;
    d |=  gauge.write(0x00) << 24;

    cs = 1;
    return d;
}