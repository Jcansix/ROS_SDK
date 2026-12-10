#include "em_line_sensor/eml_protocol.hpp"

#include <iomanip>
#include <sstream>
#include <vector>

namespace em_line_sensor
{

namespace
{

std::string trim_line_end(const std::string & line)
{
  std::string text = line;
  while (!text.empty() && (text.back() == '\r' || text.back() == '\n' || text.back() == ' ')) {
    text.pop_back();
  }
  return text;
}

std::vector<std::string> split_fields(const std::string & payload)
{
  std::vector<std::string> fields;
  std::stringstream stream(payload);
  std::string field;

  while (std::getline(stream, field, ',')) {
    fields.push_back(field);
  }

  return fields;
}

bool parse_int(const std::string & text, int * value)
{
  try {
    size_t parsed = 0;
    int result = std::stoi(text, &parsed, 10);
    if (parsed != text.size()) {
      return false;
    }
    *value = result;
    return true;
  } catch (...) {
    return false;
  }
}

bool parse_uint32(const std::string & text, uint32_t * value)
{
  if (text.empty()) {
    return false;
  }
  for (const char ch : text) {
    if (ch < '0' || ch > '9') {
      return false;
    }
  }
  try {
    size_t parsed = 0;
    const auto result = std::stoull(text, &parsed, 10);
    if (parsed != text.size() || result > UINT32_MAX) {
      return false;
    }
    *value = static_cast<uint32_t>(result);
    return true;
  } catch (...) {
    return false;
  }
}

bool parse_sensor_fields(const std::vector<std::string> & fields, size_t offset,
  bool * detected, int16_t * error, int16_t * position, uint16_t * sum,
  uint16_t * left, uint16_t * middle, uint16_t * right)
{
  int values[7] = {0};
  for (size_t i = 0; i < 7; ++i) {
    if (!parse_int(fields[offset + i], &values[i])) {
      return false;
    }
  }
  if ((values[0] != 0 && values[0] != 1) ||
      values[1] < INT16_MIN || values[1] > INT16_MAX ||
      values[2] < INT16_MIN || values[2] > INT16_MAX ||
      values[3] < 0 || values[3] > UINT16_MAX ||
      values[4] < 0 || values[4] > UINT16_MAX ||
      values[5] < 0 || values[5] > UINT16_MAX ||
      values[6] < 0 || values[6] > UINT16_MAX)
  {
    return false;
  }

  *detected = values[0] != 0;
  *error = static_cast<int16_t>(values[1]);
  *position = static_cast<int16_t>(values[2]);
  *sum = static_cast<uint16_t>(values[3]);
  *left = static_cast<uint16_t>(values[4]);
  *middle = static_cast<uint16_t>(values[5]);
  *right = static_cast<uint16_t>(values[6]);
  return true;
}

}  // namespace

std::string checksum_hex(const std::string & payload)
{
  uint8_t checksum = 0;
  for (const char ch : payload) {
    checksum ^= static_cast<uint8_t>(ch);
  }

  std::ostringstream stream;
  stream << std::uppercase << std::hex << std::setw(2) << std::setfill('0') <<
    static_cast<int>(checksum);
  return stream.str();
}

Optional<EmlFrame> parse_eml_line(const std::string & line)
{
  const std::string text = trim_line_end(line);
  const auto star_pos = text.find('*');
  if (text.empty() || text[0] != '$' || star_pos == std::string::npos ||
      star_pos + 3 != text.size())
  {
    return Optional<EmlFrame>();
  }

  const std::string payload = text.substr(1, star_pos - 1);
  const std::string received_checksum = text.substr(star_pos + 1, 2);
  if (checksum_hex(payload) != received_checksum) {
    return Optional<EmlFrame>();
  }

  const auto fields = split_fields(payload);
  const bool legacy = fields.size() == 9 && fields[0] == "EML";
  const bool version_two = fields.size() == 16 && fields[0] == "EML2";
  if (!legacy && !version_two) {
    return Optional<EmlFrame>();
  }

  uint32_t sequence = 0;
  if (!parse_uint32(fields[1], &sequence)) {
    return Optional<EmlFrame>();
  }

  EmlFrame frame{};
  frame.seq = sequence;
  frame.has_rear = version_two;
  if (!parse_sensor_fields(fields, 2, &frame.detected, &frame.error, &frame.position,
      &frame.sum, &frame.left, &frame.middle, &frame.right))
  {
    return Optional<EmlFrame>();
  }
  if (version_two && !parse_sensor_fields(fields, 9, &frame.rear_detected,
      &frame.rear_error, &frame.rear_position, &frame.rear_sum, &frame.rear_left,
      &frame.rear_middle, &frame.rear_right))
  {
    return Optional<EmlFrame>();
  }

  return frame;
}

}  // namespace em_line_sensor
