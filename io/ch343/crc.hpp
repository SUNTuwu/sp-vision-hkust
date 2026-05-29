#pragma once

#include <cstdint>

namespace awakening::ch343::crc16 {

// Return non-zero when CRC16 check succeeds.
uint32_t verify_crc16_check_sum(const uint8_t* message, uint32_t length) noexcept;

// Append CRC16 to the last two bytes of the buffer.
void append_crc16_check_sum(uint8_t* message, uint32_t length) noexcept;

} // namespace awakening::ch343::crc16
