#include "usb_cam/capture_timestamp.hpp"

int main()
{
  // Capture happened 50 ms ago, with .75 s fractional time. It must not
  // acquire an extra second, nor lose the fractional realtime offset.
  const timespec realtime{1000, 100000000};
  const timespec monotonic{10, 800000000};
  const timeval capture{10, 750000};
  auto result = usb_cam::utils::capture_timestamp(capture, realtime, monotonic);
  if (result.tv_sec != 1000 || result.tv_nsec != 50000000) {return 1;}

  // Normalization across the previous second, with full microsecond precision.
  result = usb_cam::utils::capture_timestamp(timeval{9, 999999}, realtime, monotonic);
  if (result.tv_sec != 999 || result.tv_nsec != 299999000) {return 2;}
  return 0;
}
