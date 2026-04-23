#ifndef MOTOR_CONTROLLER__PROTOCOL_HPP_
#define MOTOR_CONTROLLER__PROTOCOL_HPP_

#include <cstdint>

namespace motor_controller
{

enum class ControlMode : uint8_t
{
  POSITION = 0,
  VELOCITY = 1,
  TORQUE = 2,
  NONE = 3
};

#pragma pack(push, 1)
struct CommandPacket
{
  uint8_t start_byte = 0xAA;
  uint8_t mode;
  float position;
  float velocity;
  float effort;
  uint8_t crc;
};

struct StatePacket
{
  uint8_t start_byte = 0xBB;
  float position;
  float velocity;
  float effort;
  uint8_t crc;
};

// Dual motor support for Arduino/Mobile robots
struct DualCommandPacket
{
  uint8_t start_byte = 0xAA;
  uint8_t mode;
  float velocity1;
  float velocity2;
  uint8_t crc;
};

struct DualStatePacket
{
  uint8_t start_byte = 0xBB;
  float velocity1;
  float velocity2;
  uint8_t crc;
};
#pragma pack(pop)

// Simple CRC8 function for protocol integrity
inline uint8_t calculate_crc8(const uint8_t * data, size_t len)
{
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++)
  {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++)
    {
      if (crc & 0x80)
        crc = (crc << 1) ^ 0x07;
      else
        crc <<= 1;
    }
  }
  return crc;
}

}  // namespace motor_controller

#endif  // MOTOR_CONTROLLER__PROTOCOL_HPP_
