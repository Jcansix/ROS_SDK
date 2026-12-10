#ifndef USB_CAM__CAPTURE_TIMESTAMP_HPP_
#define USB_CAM__CAPTURE_TIMESTAMP_HPP_

#include <cstdint>
#include <ctime>
#include <sys/time.h>

namespace usb_cam
{
namespace utils
{

inline timespec capture_timestamp(
  const timeval & capture, const timespec & realtime, const timespec & monotonic)
{
  const int64_t billion = 1000000000LL;
  const int64_t ns = static_cast<int64_t>(capture.tv_sec) * billion +
    static_cast<int64_t>(capture.tv_usec) * 1000LL +
    (static_cast<int64_t>(realtime.tv_sec) - monotonic.tv_sec) * billion +
    realtime.tv_nsec - monotonic.tv_nsec;
  timespec result;
  result.tv_sec = ns / billion;
  result.tv_nsec = ns % billion;
  if (result.tv_nsec < 0) {
    --result.tv_sec;
    result.tv_nsec += billion;
  }
  return result;
}

inline timespec capture_timestamp(const timeval & capture)
{
  timespec monotonic, realtime;
  clock_gettime(CLOCK_MONOTONIC, &monotonic);
  clock_gettime(CLOCK_REALTIME, &realtime);
  return capture_timestamp(capture, realtime, monotonic);
}

}  // namespace utils
}  // namespace usb_cam
#endif  // USB_CAM__CAPTURE_TIMESTAMP_HPP_
