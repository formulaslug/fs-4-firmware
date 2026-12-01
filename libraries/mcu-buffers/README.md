# MCU Buffers -- Fault-Driven Datalog :D
## Created by Naaira Usmani, Sultan Sheikh November 2026

# Overview
- (I'm drawing a blank on this right now, lol)

# Slightly More Detailed
- Continuously stores data (a pre-chosen set of five 16b floats from the board in question) into a 20 kB ring buffer in sRAM at 1000Hz.
    - (If you don't feel like doing the math, the buffer can hold 2 seconds of data)
- In the event that a "trigger" occurs (for now, this only means that shutdown circuit opens), 1 second of post-trigger data is collected into the buffer
- Then, the whole 20 kB is thrown slowly over CAN for the telemetry logger.

# FAQ
- Why 1000Hz? Isn't that excessively frequent?
    - We don't know the fundamental frequency of things like HV current spike, so we are sampling as fast as we can reasonably manage in order to give us the best chance of pinpointing issues. :D
- When a trigger happens, won't every board that has this library flood the network with its own 20 kB of data?
    - No, they won't send all at once.
    - When a board has its log ready, it broadcasts a log_avail packet repeatedly (at 10 Hz) for the telemetry logger until it receives a log_request packet in response. The logger handles when to accept which log.
