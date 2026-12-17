#include "DigitalIn.h"
#include "debounced_digital_in.h"
#include "BT817Q.hpp"
// CANbus.h / dbcc not used: CAN signals decoded manually from msg.data[]
#include "address_mapping.h"
#include "dash_screen.hpp"
#include "mbed.h"
#include "pin_config.hpp"
#include "vehicle_state.hpp"
#include <future>
#include <map>

DashScreen screen{PIN_MOSI, PIN_MISO, PIN_SCK, PIN_CS, PIN_PDN, PIN_IRQ, EvePresets::CFAF800480H0};
CAN can{PIN_CAN_RX, PIN_CAN_TX, CAN_FREQUENCY};
CANMessage msg;
bool last_layout_button_state;
DigitalIn layout_button{PIN_LAYOUT};
DebouncedDigitalIn debounced_layout_button{layout_button, 2};
uint8_t current_screen = 0;
EventQueue queue = EventQueue{EVENTS_EVENT_SIZE * 32};
AnalogIn drive_dial{PIN_MODE};
AnalogIn traction_dial{PIN_TC};
AnalogIn regen_dial{PIN_REGEN};

// g_dbcc_state removed — all CAN signals decoded manually from msg.data[]
VehicleState state;
static int tick = 0;
uint32_t last_frame = 0;
uint32_t curr_frame = 0;
uint16_t FPS = 0;

LapCounter lap_counter;
uint64_t currentTime_ms;

Timer layout_button_hold_timer;

void read_layout_button();
void read_dials();
void draw_screen_layout();
void process_CAN_message();
void send_CAN_message();
void read_FPS();
void updateLapCounterGPS();
void updateLapCounterTime();

int main() {
    printf("Steering Wheel!!\n");
    screen.init(EvePresets::CFAF800480H0);
    screen.set_rotate(1); //Inverted Landscape since dash is mounted upsidedown
    
    lap_counter = LapCounter();


    queue.call_every(100ms, &read_layout_button);
    queue.call_every(100ms, &read_dials);
    queue.call_every(10ms, &draw_screen_layout);
    queue.call_every(100ms, []() { tick++; }); //Lambda expression to increase ticks every 100ms, or I hope it runs every 100ms
    queue.call_every(1s, &read_FPS);

    // Lap Counter functions
    // queue.call_every(30ms, &updateLapCounterGPS);
    queue.call_every(1s, &updateLapCounterTime); // Update LapCounter time every second no matter what
    
    queue.dispatch_forever();

    while (true) {
        if (can.read(msg)) {
            process_CAN_message();
        }
    }

    return 0;
}

/**
 * @brief Function to read button state and cycles through possible layouts on button press
 * These are the what values correspond to what screen
 */
void read_layout_button() {
    bool debounced_button_state = debounced_layout_button.read();
    if (debounced_button_state) {

        layout_button_hold_timer.start()

        if (layout_button_hold_timer.elapsed_time().count() > 10ms)

        if (!last_layout_button_state) {
            current_screen = (current_screen >= 4) ? 0 : (current_screen + 1);
        }
    } else {
        layout_button_hold_timer.reset()
    }
    last_layout_button_state = debounced_button_state;
}

/**
 * @brief Function to read dial state
 *  3.3V, 2.2V, 1.1V, GND
 *  Not sure how jiterry these readings
 *  I can compare floats or just cast it to an int
 */
void read_dials() {
    // 0 - 3.3V
    // 0 - 4096, each volt is 1241
    // ADC is 12 Bits ADC12_IN1
    float raw_drive = drive_dial.read() * 3.3f;
    if (raw_drive >= 2.7f) {
        state.drive_state = 3;
    } else if (raw_drive >= 1.7) {
        state.drive_state = 2;
    } else if (raw_drive >= 0.6) {
        state.drive_state = 1;
    } else {
        state.drive_state = 0;
    }

    float raw_traction = traction_dial.read() * 3.3f;
    if (raw_traction >= 2.7f) {
        state.traction_state = 3;
    } else if (raw_traction >= 1.7f) {
        state.traction_state = 2;
    } else if (raw_traction >= 0.6f) {
        state.traction_state = 1;
    } else {
        state.traction_state = 0;
    }

    float raw_regen = regen_dial.read() * 3.3f;
    if (raw_regen >= 1.7f) {
        state.regen_state = 2;
    } else if (raw_regen >= 0.6f) {
        state.regen_state = 1;
    } else {
        state.regen_state = 0;
    }

    send_CAN_message();
}

/**
 * @brief Function to draw screen layout
 * Layouts depend on currentScreen
 * 0: main
 * 1: Thermal
 * 2: CellTemps
 * 3: CellVolts
 * 4: Fault
 */
void draw_screen_layout() {
    // Render the screen like how it was done before?
    // Should look into optimal ways of doing this
    // Also add fps overlay to the screens
    // Also might need to edit screen layouts since stuff seems to have been changed

    switch (current_screen) {
    case 0:
        screen.draw_main_display(
                state,
                tick
        );
        break;
    case 1: {
        screen.draw_thermal_screen(state);
        break;
    }
    case 2:
        screen.debug_cell_temps(state);
        break;
    case 3:
        screen.debug_cell_voltages(state);
        break;
    case 4:
        screen.draw_debug_fault_layout(
                state,
                FPS,
                tick
        );
        break;
    }
}

/**
 * @brief Decoding the CAN message receieved
 * Worried about if the eventQueue is busy with other tasks and the original message is missed
 * Not sure how long the other tasks take and the maximum time between messages
 * Entirely generated by a python script although I had to manually uncomment the data that was used
 * I originally thought CAN dbcc provided automatic scaling, it provides the automatic packaging and unpacking of CAN Messages 
 *
 */
void process_CAN_message() {
    switch (msg.id) {
    case 0x192:   // VCU_TPDO_PEDAL_TRAVEL (BPPS_HE, brake pedal travel)
        state.BPPS_voltage          = msg.data[4]
                                    | (msg.data[5] << 8);
        state.brake_pedal_travel    = msg.data[7];
        break;
    case 0x193:   // VCU_TPDO_STATUS (RTD, precharge, brake pressures, implausibilities)
        state.ready_to_drive            = msg.data[0] & 0x01;
        state.precharge_done            = (msg.data[0] >> 3) & 0x01;
        state.implaus_APPS_out_of_range = (msg.data[0] >> 4) & 0x01;
        state.implaus_BPPS_out_of_range = (msg.data[0] >> 5) & 0x01;
        state.implaus_APPS_deviation    = (msg.data[0] >> 6) & 0x01;
        state.implaus_BSE_out_of_range  = (msg.data[0] >> 7) & 0x01;
        state.implaus_brake_and_accel   = msg.data[1] & 0x01;
        state.front_brake_pressure      = msg.data[2] 
                                        | (msg.data[3] << 8);
        state.rear_brake_pressure       = msg.data[4] 
                                        | (msg.data[5] << 8);
        break;
    case 0x482:   // SME_TPDO_Torque_speed
        state.SME_wheel_speed           = msg.data[0] 
                                        | (msg.data[1] << 8);
        state.SME_controller_overtemp   = (msg.data[4] >> 6) & 0x01;
        state.SME_running               = (msg.data[5] >> 1) & 0x01;
        state.SME_powering_enabled      = (msg.data[5] >> 4) & 0x01;
        state.SME_powering_ready        = (msg.data[5] >> 5) & 0x01;
        break;
    case 0x682:   // SME_TPDO_Temperature
        // Motor/ctrl temps: raw byte has -40 offset in DBC; store physical °C, clamped to 0
        state.motor_temp        = msg.data[0] - 40;
        state.controller_temp   = msg.data[1] - 40;
        // DC Bus V: bits 16-31 (bytes 2-3), little-endian, raw = V*10; display divides by 10
        state.DC_bus_voltage    = (msg.data[2] 
                                | (msg.data[3] << 8)) * 0.1f;
        state.SME_fault_code    = msg.data[4]; // bits 32-39
        state.SME_fault_level   = msg.data[5]; // bits 40-47
        break;
    case 0x391:   // BATT_TPDO_STATUS
        // Status flags in byte 0
        state.BMS_fault             = (msg.data[0] >> 0) & 0x01;
        state.IMD_fault             = (msg.data[0] >> 1) & 0x01;
        state.shutdown_final        = (msg.data[0] >> 2) & 0x01;
        state.shutdown_out          = (msg.data[0] >> 4) & 0x01;
        state.precharging           = (msg.data[0] >> 5) & 0x01;
        state.precharge_done        = (msg.data[0] >> 6) & 0x01;
        state.charging              = (msg.data[0] >> 7) & 0x01;
        // Fault index: byte 4 (bits 32-39)
        state.battery_fault_index   = msg.data[4];
        // GLV voltage: bits 40-55 (bytes 5-6), little-endian, raw = mV (display * 0.001 = V)
        state.glv_voltage           = msg.data[5] 
                                    | (msg.data[6] << 8);
        break;
    case 0x392: {  // BATT_TPDO_POWER
        // Pack voltage: bits 0-15 (bytes 0-1), little-endian, raw = cV (display * 0.01 = V)
        state.pack_voltage  = msg.data[0] 
                            | (msg.data[1] << 8);
        // SOC: bits 50-59, 10-bit little-endian spanning bytes 6-7
        uint16_t soc_raw    = (msg.data[6] >> 2) 
                            | ((msg.data[7] & 0x0f) << 6);
        state.SOC           = soc_raw / 10; // scaling 0.1 → raw/10 = integer %
        break;
    }
    case 0x393:   // BATT_TPDO_CELL_STATS
        // High cell temp: byte 1 (bits 8-15), scaling 0.25 → raw/4 = °C
        state.high_cell_temp    = msg.data[1] / 4;
        break;
    case 0xa0001: // VDM_GPS_DATA
        // GPS speed: Motorola start-bit 7, 16-bit big-endian at bytes 0-1
        // raw = speed * 100; display * 0.01 = km/h
        state.GPS_speed = (msg.data[0] << 8) 
                        | msg.data[1];
        break;
    case 0x1a5: {  // TPERIPH_FL_TPDO_DATA
        state.fl_side_temp      = msg.data[6]; // bits 48-55 (byte 6)
        int16_t wheel_speed     = msg.data[0] 
                                | (msg.data[1] << 8);
        state.fl_wheel_speed    = (wheel_speed >= 0) ? (wheel_speed / 10) : 0;
        break;
    }
    case 0x1a6: {  // TPERIPH_FR_TPDO_DATA
        state.fr_side_temp      = msg.data[6];
        int16_t wheel_speed     = msg.data[0] 
                                | (msg.data[1] << 8);
        state.fr_wheel_speed    = (wheel_speed >= 0) ? (wheel_speed / 10) : 0;
        break;
    }
    case 0x1a7: {  // TPERIPH_BL_TPDO_DATA
        state.bl_side_temp      = msg.data[6];
        int16_t wheel_speed     = msg.data[0] 
                                | (msg.data[1] << 8);
        state.bl_wheel_speed    = (wheel_speed >= 0) ? (wheel_speed / 10) : 0;
        break;
    }
    case 0x1a8: {  // TPERIPH_BR_TPDO_DATA
        state.br_side_temp      = msg.data[6];
        int16_t wheel_speed     = msg.data[0] 
                                | (msg.data[1] << 8);
        state.br_wheel_speed    = (wheel_speed >= 0) ? (wheel_speed / 10) : 0;
        break;
    }
    case 0x2a5:   // TPERIPH_FL_TPDO_TIRETEMP
        for (int i = 0; i < 8 && i < msg.len; i++) {
            state.fl_tire_temps[i] = msg.data[i];
        }
        break;
    case 0x2a6:   // TPERIPH_FR_TPDO_TIRETEMP
        for (int i = 0; i < 8 && i < msg.len; i++) {
            state.fr_tire_temps[i] = msg.data[i];
        }
        break;
    case 0x2a7:   // TPERIPH_BL_TPDO_TIRETEMP
        for (int i = 0; i < 8 && i < msg.len; i++) {
            state.bl_tire_temps[i] = msg.data[i];
        }
        break;
    case 0x2a8:   // TPERIPH_BR_TPDO_TIRETEMP
        for (int i = 0; i < 8 && i < msg.len; i++) {
            state.br_tire_temps[i] = msg.data[i];
        }
        break;
    case 0x2D1: // VCU_VN_LATLON
        // GPS Latitude: bits 0 - 31
        state.vn_gps_lat = ((int32_t)msg.data[3] << 24) | ((int32_t)msg.data[2] << 16)
                                | ((int32_t)msg.data[1] << 8) | ((int32_t)msg.data[0]);
                
        // GPS Latitude: bits 32 - 63
        state.vn_gps_long = ((int32_t)msg.data[7] << 24) | ((int32_t)msg.data[6] << 16)
                                | ((int32_t)msg.data[5] << 8) | ((int32_t)msg.data[4]);
        
        // Maybe call update lap GPS here so that position data is updated at every CAN message
        updateLapCounterGPS();
        break;
    case 0x494:   // BATT_TPDO_MOD0_VOLTS
        for (int i = 0; i < 6; i++) {
            state.battery_mod_voltages[0][i] = msg.data[i];
        }
        break;
    case 0x497:   // BATT_TPDO_MOD1_VOLTS
        for (int i = 0; i < 6; i++) {
            state.battery_mod_voltages[1][i] = msg.data[i];
        }
        break;
    case 0x49a:   // BATT_TPDO_MOD2_VOLTS
        for (int i = 0; i < 6; i++) {
            state.battery_mod_voltages[2][i] = msg.data[i];
        }
        break;
    case 0x49d:   // BATT_TPDO_MOD3_VOLTS
        for (int i = 0; i < 6; i++) {
            state.battery_mod_voltages[3][i] = msg.data[i];
        }
        break;
    case 0x4a0:   // BATT_TPDO_MOD4_VOLTS
        for (int i = 0; i < 6; i++) {
            state.battery_mod_voltages[4][i] = msg.data[i];
        }
        break;
    case 0x495:   // BATT_TPDO_MOD0_TEMPS_A
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_A[0][i] = msg.data[i] / 4;
        }
        break;
    case 0x496:   // BATT_TPDO_MOD0_TEMPS_B (cells 6-11, unused by display)
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_B[0][i] = msg.data[i] / 4;
        }
        break;
    case 0x498:   // BATT_TPDO_MOD1_TEMPS_A
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_A[1][i] = msg.data[i] / 4;
        }
        break;
    case 0x499:   // BATT_TPDO_MOD1_TEMPS_B
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_B[1][i] = msg.data[i] / 4;
        }
        break;
    case 0x49b:   // BATT_TPDO_MOD2_TEMPS_A
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_A[2][i] = msg.data[i] / 4;
        }
        break;
    case 0x49c:   // BATT_TPDO_MOD2_TEMPS_B
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_B[2][i] = msg.data[i] / 4;
        }
        break;
    case 0x49e:   // BATT_TPDO_MOD3_TEMPS_A
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_A[3][i] = msg.data[i] / 4;
        }
        break;
    case 0x49f:   // BATT_TPDO_MOD3_TEMPS_B
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_B[3][i] = msg.data[i] / 4;
        }
        break;
    case 0x4a1:   // BATT_TPDO_MOD4_TEMPS_A
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_A[4][i] = msg.data[i] / 4;
        }
        break;
    case 0x4a2:   // BATT_TPDO_MOD4_TEMPS_B
        for (int i = 0; i < 6; i++) {
            state.battery_mod_temps_B[4][i] = msg.data[i] / 4;
        }
        break;
    case 0x4c4: {  // IZZE_BRAKETEMP_S1M1 (CH1-4)
        uint16_t raw                = (msg.data[0] << 8) 
                                    | msg.data[1];
        state.izze_fl_brake_temp    = raw * 0.1f - 100.0f;
        break;
    }
    case 0x4c5: {  // IZZE_BRAKETEMP_S1M2 (CH5-8)
        uint16_t raw                = (msg.data[0] << 8) 
                                    | msg.data[1];
        state.izze_fr_brake_temp    = raw * 0.1f - 100.0f;
        break;
    }
    case 0x4c6: {  // IZZE_BRAKETEMP_S1M3 (CH9-12)
        uint16_t raw                = (msg.data[0] << 8) 
                                    | msg.data[1];
        state.izze_bl_brake_temp    = raw * 0.1f - 100.0f;
        break;
    }
    case 0x4c7: {  // IZZE_BRAKETEMP_S1M4 (CH13-16)
        uint16_t raw                = (msg.data[0] << 8) 
                                    | msg.data[1];
        state.izze_br_brake_temp    = raw * 0.1f - 100.0f;
        break;
    }
    default:
        break;
    }
}

/**
 * @brief Sends the Drive, Traction, and Regen Modes CAN message
 *
 */
void send_CAN_message() {
    uint8_t steering_data[1] = {0};
    steering_data[0]    = state.drive_state 
                        | (state.traction_state << 2) 
                        | (state.regen_state << 4);

    CANMessage steering_msg{0x1b0, steering_data, 1};
    can.write(steering_msg);
}

/**
 *  Called once every second
 */
void read_FPS() {
    curr_frame = screen.read_frames();
    FPS = curr_frame - last_frame;
    last_frame = curr_frame;
    // printf("FPS: %d", FPS);
}

void updateLapCounterGPS() {
    // Can add functionality for flashing something on screen when lap finished
    bool lap_finished = lap_counter.updateLapCounter((double)state.vn_gps_lat * 1e-7,
                                 (double)state.vn_gps_long * 1e-7,
                                 currentTime_ms);

    state.lap_count = lap_counter.getLapCount();
    state.lap_time = lap_counter.getTime();
}

void updateLapCounterTime() {
    currentTime_ms = uint64_t(Kernel::Clock::now().time_since_epoch().count());
    lap_counter.update_time(currentTime_ms);
}