#!/usr/bin/env python3
"""串口抓包工具：把开发板发来的原始数据原样打印，用来确认格式。

用法：
  python3 serial_monitor.py                # 默认 /dev/ttyUSB0 115200
  python3 serial_monitor.py /dev/ttyACM0 9600
  python3 serial_monitor.py /dev/ttyUSB0 115200 --hex
"""
import sys

import serial


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
    baud = int(sys.argv[2]) if len(sys.argv) > 2 and not sys.argv[2].startswith('--') else 115200
    hex_mode = '--hex' in sys.argv

    print('打开 %s @ %d（Ctrl+C 退出）' % (port, baud))
    with serial.Serial(port, baud, timeout=1.0) as ser:
        try:
            while True:
                raw = ser.readline()
                if not raw:
                    continue
                if hex_mode:
                    print(raw.hex(' '))
                else:
                    text = raw.decode('utf-8', errors='replace').rstrip()
                    print(repr(text))
        except KeyboardInterrupt:
            print('\n退出')


if __name__ == '__main__':
    main()
