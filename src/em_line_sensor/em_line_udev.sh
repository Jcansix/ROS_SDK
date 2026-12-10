#!/bin/sh

# ESP32-S3 USB serial/JTAG commonly appears as /dev/ttyACM* with VID:PID 303a:1001.
# Some boards or USB-UART adapters may appear as /dev/ttyUSB*. If this rule does
# not create /dev/em_line_sensor on your RDK X5, run:
#   lsusb
#   udevadm info -a -n /dev/ttyACM0 | grep -E 'idVendor|idProduct|serial'
# then adjust idVendor/idProduct below.

echo 'KERNEL=="ttyACM*", ATTRS{idVendor}=="303a", ATTRS{idProduct}=="1001", MODE:="0777", GROUP:="dialout", SYMLINK+="em_line_sensor"' >/etc/udev/rules.d/em_line_sensor.rules

service udev reload
sleep 2
service udev restart
