#ifndef EM_LINE_SENSOR__EML_PROTOCOL_HPP_
#define EM_LINE_SENSOR__EML_PROTOCOL_HPP_

#include <cstdint>
#include <string>

#if __cplusplus >= 201703L
#include <optional>
#else
#include <experimental/optional>
#endif

namespace em_line_sensor
{

#if __cplusplus >= 201703L
template<typename T>
using Optional = std::optional<T>;
#else
template<typename T>
using Optional = std::experimental::optional<T>;
#endif

struct EmlFrame
{
  uint32_t seq;
  bool detected;
  int16_t error;
  int16_t position;
  uint16_t sum;
  uint16_t left;
  uint16_t middle;
  uint16_t right;
  bool has_rear;
  bool rear_detected;
  int16_t rear_error;
  int16_t rear_position;
  uint16_t rear_sum;
  uint16_t rear_left;
  uint16_t rear_middle;
  uint16_t rear_right;
};

std::string checksum_hex(const std::string & payload);
Optional<EmlFrame> parse_eml_line(const std::string & line);

}  // namespace em_line_sensor

#endif  // EM_LINE_SENSOR__EML_PROTOCOL_HPP_
