#pragma once
#include <algorithm>
#include <cstdint>
#include <cmath>
#include "../lib/mavlink/c_library_v2/common/mavlink.h"

/**
 * @brief Encode a BATTERY_STATUS message for PX4 v1.17. Returns the number of bytes written.
 *
 * PX4 adds up at most 10 cell voltages and ignores voltages_ext, so the pack voltage goes into the first entry, as
 * MAVLink specifies for unknown cell voltages. It accepts the message only from its own system ID (1) and another
 * component ID.
 */
inline int encodeBatteryStatus(uint8_t* buffer, float voltageV, float currentA, float soc, float usedMah)
{
	mavlink_battery_status_t battery = {};
	for (int i = 0; i < 10; ++i) battery.voltages[i] = UINT16_MAX;  // "not used"
	battery.voltages[0] = static_cast<uint16_t>(std::lround(std::clamp(voltageV, 0.0f, 65.0f) * 1000.0f));
	battery.current_battery = static_cast<int16_t>(std::lround(std::clamp(currentA, 0.0f, 327.0f) * 100.0f));
	battery.battery_remaining = static_cast<int8_t>(std::lround(std::clamp(soc, 0.0f, 1.0f) * 100.0f));
	battery.current_consumed = static_cast<int32_t>(std::lround(std::max(usedMah, 0.0f)));
	battery.energy_consumed = -1;
	battery.temperature = 0;  // not modelled; PX4 does not recognise the INT16_MAX "unknown" value
	battery.battery_function = MAV_BATTERY_FUNCTION_ALL;
	battery.type = MAV_BATTERY_TYPE_LIPO;

	mavlink_message_t msg;
	mavlink_msg_battery_status_encode(1, MAV_COMP_ID_BATTERY, &msg, &battery);
	return mavlink_msg_to_send_buffer(buffer, &msg);
}
