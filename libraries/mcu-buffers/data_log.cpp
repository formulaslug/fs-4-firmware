//
// Created by Naaira Usmani on 11/20/2026.
//

#include "mbed.h"
#include "data_log.h"

// static ring buffer :D Declaring this here so it doesn't have to be passed into functions.
static float buffer[NUM_BYTES_IN_BUFFER]; // yay

// OTHER GLOBAL VARS
const int NUM_BYTES_IN_BUFFER = 20000; // in BYTES

// MCUBuffer(float& sjej)
// ^^added by Jackson as an example


// builds and returns each 64B packet using 6 "freeze frames" of 10 B data from the ring buffer
// the extra 4B contain the timestamp of the chronologically first set of values in the packet.
CANMessage BuildPacket() {
    uint8_t packet[64] = {};
    // if this were python, we'd splice the right part of the list and put it here.
    // effectively i think that's just what we have to do, only manually [~ naaira]


    CANMessage packet; // placeholder for now so i don't forget
    //         ^^ this is what this function returns :D
}

// this will record the current values of the 5 vars, and
//      put them in the ring buffer as is. Trusts the program
//      to read it in the correct groups later on.
// TODO write this [~ naaira]
void add_values_to_ring_buffer(int curr_pos) {
    
}


int main() {

    // vars being recorded:
    DigitalIn var1; // hmm, should the words `float` or `16` (for 16b) be in here somewhere??
    DigitalIn var2;
    DigitalIn var3;
    DigitalIn var4;
    DigitalIn var5;

    // variables for this program (logistical)
    bool pending_trigger = 1;
    int buffer_size = 2000; // this is the number of "entries", NOT the number of bytes.
    int remaining_sample = 1000;
    int curr_pos = 0; // will be used to manually iterate over the ring buffer

    while (true) { // writing into ring buffer at 1000 Hz
        add_values_to_ring_buffer(curr_pos);

        if (pending_trigger == 1) {
            ThisThread::sleep_for(1ms); // because 1000Hz
            // TODO ^^ ask whether the tasks happening at 1000Hz will interfere with the periodicity...

            // if (trigger detected) ...
            // initiate post-trigger actions
            // which should also include recording the [time of trigger]!!
        } else {
            remaining_sample--;
            curr_pos = (curr_pos + 1) % buffer_size;

            if (remaining_sample == 0) { // done writing post-trigger stuff into buffer
                // ready to start broadcasting messages.
                // aka have to send log_avail packet and wait for log_request packet
            } // else it'll just loop back around to the ring buffer writing
        }

    } // end of loop that writes into ring buffer continuously

    return 0;
} // end main()