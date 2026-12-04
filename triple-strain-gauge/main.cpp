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

Timer timer;                       // timer.start() in init()
int32_t latest[4] = {};
uint8_t seen = 0;

int dropped_frames = 0;

void init();
void pollADC();
void irqEvent();

void selectWriteAddress(uint8_t addr);
void selectReadAddress(uint8_t addr);

void write8(uint8_t addr, uint8_t data);
void write24(uint8_t addr, uint32_t data);
uint8_t read8(uint8_t addr);
uint16_t read16(uint8_t addr);
uint32_t read32(uint8_t addr);
uint32_t read32_raw();

void printData(uint32_t data);
void printDataNeat(uint32_t data);
void staticRead(int num_times);

int main() {
    queue.call(init);
    // queue.call(staticRead, 10);
    queue.dispatch_forever();
    return 0;
}

void init() {
    printf("Initializing!\n");

    irq.mode(PullUp);
    // irq.fall(&irqEvent);


    printf("Set IRQ!\n");
    
    cs = 1;
    printf("Set CS!\n");
    gauge.format(8, 0);
    printf("Set format!\n");
    gauge.frequency(300'000);
    printf("Set freq!\n");

    printf("Configuring!\n");
    // Ext Voltage Reference, Internal Clock with no output, No Current Source, ADC Standby Mode
    uint8_t config0_val = 0b01100010; //01011100
    write8(CONFIG0, config0_val);
    printf("CONFIG0!\n");

    uint8_t check1 = read8(CONFIG0);
    if (check1 != config0_val){
        printf("CONFIG0 not correctly, %x instead of %x\n", check1, config0_val);
    }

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

    // Conversion start on device with address 01
    cs = 0;
    uint8_t val = gauge.write(0b01101000);
    printf("%x\n", val);
    cs = 1;
    
    queue.call(staticRead, 5000);
    
    printf("t_us,left,center,right,radial,dropped\n");
    timer.start();
}


void staticRead(int num_times) {
    cs = 0;
    gauge.write(0b01000001); // Static Read of data register
    
    for (int i = 0; i < num_times; i++){
        uint32_t data = read32_raw();
        // printData(data);
        if (!queue.call(printDataNeat, data)) dropped_frames++;
    }
    cs = 1;
}

void printData(uint32_t data = 0) {
    if (data == 0) {
        printf("Data was not returned\n");
        return;
    }

    uint8_t channel = data >> 28;
    int32_t val = (int32_t) (data << 8) >> 8;

    if (channel == 0x8) {
        printf("Data from Left Gauge: %d\n", val);
    } else if (channel == 0x9) {
        printf("Data from Center Gauge: %d\n", val);
    } else if (channel == 0xA) {
        printf("Data from Right Gauge: %d\n", val);
    } else if (channel == 0xB) {
        printf("Data from Radial Gauge: %d\n", val);
    } else {
        printf("Data from unknown channel (%x): %d\n", channel, val);
        return;
    }
}

void printDataNeat(uint32_t data) {
    uint8_t ch = data >> 28;
    if (ch < 0x8 || ch > 0xB) return;          // bad frame, skip

    latest[ch - 0x8] = (int32_t)(data << 8) >> 8;   // signed 24-bit value
    seen |= 1 << (ch - 0x8);

    if (ch == 0xB && seen == 0xF) {            // 0xB is last in scan order -> row complete
        printf("%" PRIu32 ",%d,%d,%d,%d,%d\n", (uint32_t)timer.elapsed_time().count(),
               (int) latest[0], (int) latest[1], (int) latest[2], (int) latest[3], dropped_frames);
        seen = 0;
    }

}

void irqEvent() {
    // printf("IRQ");
    queue.call(&pollADC);
}

void pollADC() {
    uint32_t data = read32(ADCDATA);
    printData(data);
}

void selectReadAddress(uint8_t addr) {
    const uint8_t txBuf[1] = {
      (uint8_t)(dev_address << 6
        | ((addr << 2) & 0b00111100)
        | 0b11) // Incremental Read Mode (00000011)
    };
    gauge.write(txBuf, sizeof(txBuf), nullptr, 0);
}

void selectWriteAddress(uint8_t addr) {
    const uint8_t txBuf[1] = { // 01100010
      (uint8_t)(dev_address << 6 //0b01
        | ((addr << 2) & 0b00111100)
        | 0b10) // Single Write Mode (00000010)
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

    gauge.write((data >> 16) | 0x00);
    gauge.write((data >> 8) | 0x00);
    gauge.write(data | 0x00);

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
    uint16_t d = 0;
    for (int i = 0; i < 2; i++) d = (d << 8) | gauge.write(0x00);

    cs = 1;
    return d;
}

uint32_t read32(uint8_t addr) {
    cs = 0;

    selectReadAddress(addr);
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
