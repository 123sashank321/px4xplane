#include "BatteryMessage.h"

#include <cassert>
#include <cstdio>

// Decodes the message the way PX4 v1.17 does (MavlinkReceiver::handle_message_battery_status).
// With an argument it writes the packet to stdout, so it can be sent to a running PX4.
int main(int argc, char**)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    const int len = encodeBatteryStatus(buffer, 48.7f, 65.2f, 0.83f, 3751.9f);
    if (argc > 1) return fwrite(buffer, 1, len, stdout) == static_cast<size_t>(len) ? 0 : 1;

    mavlink_message_t msg;
    mavlink_status_t status;
    bool complete = false;
    for (int i = 0; i < len; ++i) complete = mavlink_parse_char(MAVLINK_COMM_0, buffer[i], &msg, &status) != 0;
    assert(complete && msg.msgid == MAVLINK_MSG_ID_BATTERY_STATUS && msg.sysid == 1 && msg.compid != 1);

    mavlink_battery_status_t battery;
    mavlink_msg_battery_status_decode(&msg, &battery);
    float volts = 0.0f;
    for (int i = 0; i < 10 && battery.voltages[i] < UINT16_MAX; ++i) volts += battery.voltages[i] / 1000.0f;
    assert(std::fabs(volts - 48.7f) < 0.002f);
    assert(battery.current_battery == 6520 && battery.battery_remaining == 83 && battery.current_consumed == 3752);

    // Out-of-range input is limited, never wrapped.
    encodeBatteryStatus(buffer, 48.7f, 400.0f, 1.2f, -5.0f);
    for (int i = 0; i < len; ++i) mavlink_parse_char(MAVLINK_COMM_1, buffer[i], &msg, &status);
    mavlink_msg_battery_status_decode(&msg, &battery);
    assert(battery.current_battery == 32700 && battery.battery_remaining == 100 && battery.current_consumed == 0);
    return 0;
}
