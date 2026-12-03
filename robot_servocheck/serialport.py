# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
"""
Serial ports: find them, see who has them open, and talk to them.

Uses pyserial when it is installed; otherwise a small termios implementation for
Linux and macOS, so the tool runs with no dependencies.
"""

import errno
import glob
import os
import re
import select
import subprocess
import sys
import time

# USB-serial chips found on servo controller boards, and what they usually are.
USB_CHIPS = {
    ('1a86', '55d3'): 'CH343 (Waveshare / Feetech bus servo board)',
    ('1a86', '55d4'): 'CH9102',
    ('1a86', '7523'): 'CH340',
    ('1a86', '7522'): 'CH340K',
    ('0403', '6001'): 'FTDI FT232R',
    ('0403', '6014'): 'FTDI FT232H',
    ('0403', '6015'): 'FTDI FT230X',
    ('10c4', 'ea60'): 'Silicon Labs CP210x',
    ('2341', None): 'Arduino',
    ('0483', '5740'): 'STM32 virtual COM port',
    ('16c0', '0483'): 'Teensy',
    ('303a', None): 'Espressif ESP32',
    ('2e8a', None): 'Raspberry Pi RP2040',
}


class PortError(Exception):
    def __init__(self, msg, kind='error'):
        super().__init__(msg)
        self.kind = kind     # 'permission', 'busy', 'missing', 'error'


def chip_name(vid, pid):
    if not vid:
        return None
    vid, pid = vid.lower(), (pid or '').lower()
    return USB_CHIPS.get((vid, pid)) or USB_CHIPS.get((vid, None))


# ----------------------------------------------------------------- finding ---

def _sysfs_usb(dev):
    """USB vendor/product/serial for /dev/ttyACM0-style devices (Linux)."""
    base = '/sys/class/tty/%s/device' % os.path.basename(dev)
    try:
        p = os.path.realpath(base)
    except OSError:
        return {}
    for _ in range(6):
        if os.path.exists(os.path.join(p, 'idVendor')):
            out = {}
            for k, f in (('vid', 'idVendor'), ('pid', 'idProduct'), ('product', 'product'),
                         ('manufacturer', 'manufacturer'), ('serial', 'serial')):
                try:
                    with open(os.path.join(p, f)) as fh:
                        out[k] = fh.read().strip()
                except OSError:
                    pass
            out['usb_path'] = os.path.basename(p)
            return out
        p = os.path.dirname(p)
    return {}


def _mac_usb():
    """USB serial info from ioreg on macOS: {callout device: info}."""
    try:
        text = subprocess.run(['ioreg', '-r', '-c', 'IOUSBHostDevice', '-l', '-w', '0'],
                              capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return {}
    out = {}
    for block in text.split('+-o ')[1:]:
        devs = re.findall(r'"IOCalloutDevice" = "([^"]+)"', block)
        if not devs:
            continue
        vid = re.search(r'"idVendor" = (\d+)', block)
        pid = re.search(r'"idProduct" = (\d+)', block)
        name = re.search(r'"USB Product Name" = "([^"]*)"', block)
        ser = re.search(r'"USB Serial Number" = "([^"]*)"', block)
        for d in devs:
            out[d] = {'vid': '%04x' % int(vid.group(1)) if vid else '',
                      'pid': '%04x' % int(pid.group(1)) if pid else '',
                      'product': name.group(1) if name else '',
                      'serial': ser.group(1) if ser else ''}
    return out


def list_ports():
    """Candidate serial ports, most likely first: [{'device', 'vid', 'pid', 'chip', ...}]."""
    ports = []
    if sys.platform.startswith('linux'):
        by_id = {}
        for link in glob.glob('/dev/serial/by-id/*'):
            by_id[os.path.realpath(link)] = link
        for dev in sorted(glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*')):
            info = _sysfs_usb(dev)
            info.update(device=dev, stable=by_id.get(dev))
            ports.append(info)
    elif sys.platform == 'darwin':
        usb = _mac_usb()
        for dev in sorted(glob.glob('/dev/cu.*')):
            if re.search(r'Bluetooth|debug-console|wlan|Incoming|AirPods|Nothing', dev):
                continue
            info = dict(usb.get(dev, {}))
            info['device'] = dev
            ports.append(info)
    else:
        try:
            from serial.tools import list_ports as lp
            for p in lp.comports():
                ports.append({'device': p.device, 'vid': '%04x' % p.vid if p.vid else '',
                              'pid': '%04x' % p.pid if p.pid else '', 'product': p.product or '',
                              'serial': p.serial_number or ''})
        except ImportError:
            pass
    for p in ports:
        p['chip'] = chip_name(p.get('vid'), p.get('pid'))
    ports.sort(key=lambda p: (p['chip'] is None, p['device']))
    return ports


def holders(dev):
    """Other processes that have this device open: [(pid, name, cmdline)]."""
    me = os.getpid()
    out = []
    try:
        real = os.path.realpath(dev)
    except OSError:
        return out
    if sys.platform.startswith('linux'):
        for pid in os.listdir('/proc'):
            if not pid.isdigit() or int(pid) == me:
                continue
            fd_dir = '/proc/%s/fd' % pid
            try:
                fds = os.listdir(fd_dir)
            except OSError:
                continue
            for fd in fds:
                try:
                    if os.readlink(os.path.join(fd_dir, fd)) == real:
                        out.append(_proc(int(pid)))
                        break
                except OSError:
                    continue
    elif sys.platform == 'darwin':
        twins = {real, real.replace('/dev/cu.', '/dev/tty.'), real.replace('/dev/tty.', '/dev/cu.')}
        try:
            r = subprocess.run(['lsof', '-F', 'pc'] + sorted(t for t in twins
                                                             if os.path.exists(t)),
                               capture_output=True, text=True, timeout=5)
            pid = None
            for line in r.stdout.splitlines():
                if line.startswith('p'):
                    pid = int(line[1:])
                elif line.startswith('c') and pid and pid != me:
                    out.append((pid, line[1:], line[1:]))
        except (OSError, subprocess.SubprocessError, ValueError):
            pass
    return out


def _proc(pid):
    try:
        with open('/proc/%d/comm' % pid) as f:
            name = f.read().strip()
        with open('/proc/%d/cmdline' % pid, 'rb') as f:
            cmd = f.read().replace(b'\0', b' ').decode('utf-8', 'replace').strip()
    except OSError:
        name, cmd = '?', ''
    return (pid, name, cmd)


# ----------------------------------------------------------------- talking ---

def open_port(dev, baud):
    try:
        if os.environ.get('ROBOT_SERVOCHECK_BUILTIN_SERIAL'):
            raise ImportError
        import serial
    except ImportError:
        if os.name != 'posix':
            raise PortError('pip install pyserial (needed on this platform)') from None
        return _PosixPort(dev, baud)
    try:
        s = serial.Serial(dev, baud, timeout=0, write_timeout=1, exclusive=True)
    except (serial.SerialException, OSError, ValueError) as e:
        raise _classify(e, dev) from None
    return _PySerialPort(s)


def _classify(e, dev):
    en = getattr(e, 'errno', None)
    msg = str(e)
    if en == errno.EACCES or 'ermission' in msg or 'Access is denied' in msg:
        return PortError('permission denied: %s' % dev, 'permission')
    if en == errno.EBUSY or 'busy' in msg.lower() or 'lock' in msg.lower():
        return PortError('%s is in use by another program' % dev, 'busy')
    if en == errno.ENOENT or 'No such file' in msg or 'could not open port' in msg and \
            'FileNotFound' in msg:
        return PortError('%s does not exist' % dev, 'missing')
    return PortError('%s: %s' % (dev, msg))


class _PySerialPort:
    def __init__(self, s):
        self.s = s

    def set_baud(self, baud):
        self.s.baudrate = baud

    def write(self, data):
        self.s.reset_input_buffer()
        self.s.write(data)

    def read(self, n, timeout):
        end = time.monotonic() + timeout
        buf = bytearray()
        while len(buf) < n:
            chunk = self.s.read(n - len(buf))
            if chunk:
                buf += chunk
                continue
            if time.monotonic() >= end:
                break
            time.sleep(0.0002)
        return bytes(buf)

    def close(self):
        self.s.close()


class _PosixPort:
    """Raw 8N1 serial port with termios. Supports 1 Mbaud on Linux and macOS."""

    def __init__(self, dev, baud):
        import fcntl
        import termios
        self.termios = termios
        try:
            self.fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            raise _classify(e, dev) from None
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(self.fd)
            raise PortError('%s is in use by another program' % dev, 'busy') from None
        try:
            self.set_baud(baud)
        except (PortError, OSError):
            os.close(self.fd)
            raise

    def set_baud(self, baud):
        termios = self.termios
        attr = termios.tcgetattr(self.fd)
        attr[0] = 0                                                   # iflag: raw
        attr[1] = 0                                                   # oflag
        attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL        # cflag
        attr[3] = 0                                                   # lflag
        attr[6][termios.VMIN] = 0
        attr[6][termios.VTIME] = 0
        const = getattr(termios, 'B%d' % baud, None)
        if const is not None:
            attr[4] = attr[5] = const
            termios.tcsetattr(self.fd, termios.TCSANOW, attr)
        elif sys.platform == 'darwin':
            attr[4] = attr[5] = termios.B38400
            termios.tcsetattr(self.fd, termios.TCSANOW, attr)
            import array
            import fcntl
            try:
                fcntl.ioctl(self.fd, 0x80045402, array.array('i', [baud]), 1)   # IOSSIOSPEED
            except OSError:
                pass   # a pseudo-terminal (tests) has no real speed
        elif sys.platform.startswith('linux'):
            attr[4] = attr[5] = termios.B38400
            termios.tcsetattr(self.fd, termios.TCSANOW, attr)
            self._linux_custom_baud(baud)
        else:
            raise PortError('baud rate %d is not supported here; pip install pyserial' % baud)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def _linux_custom_baud(self, baud):
        """Any baud rate on Linux through termios2 (TCGETS2/TCSETS2 with BOTHER)."""
        import fcntl
        import struct
        tcgets2, tcsets2, bother, cbaud = 0x802C542A, 0x402C542B, 0o010000, 0o010017
        try:
            buf = bytearray(fcntl.ioctl(self.fd, tcgets2, bytes(44)))
            cflag = struct.unpack_from('I', buf, 8)[0]
            struct.pack_into('I', buf, 8, (cflag & ~cbaud) | bother)
            struct.pack_into('II', buf, 36, baud, baud)
            fcntl.ioctl(self.fd, tcsets2, bytes(buf))
        except OSError as e:
            if e.errno == errno.ENOTTY:
                return          # a pseudo-terminal (tests) has no real speed
            raise PortError('baud rate %d could not be set (%s); pip install pyserial'
                            % (baud, e)) from None

    def write(self, data):
        self.termios.tcflush(self.fd, self.termios.TCIFLUSH)
        os.write(self.fd, data)

    def read(self, n, timeout):
        end = time.monotonic() + timeout
        buf = bytearray()
        while len(buf) < n:
            left = end - time.monotonic()
            if left <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], left)
            if not r:
                break
            try:
                chunk = os.read(self.fd, n - len(buf))
            except BlockingIOError:
                continue
            if not chunk:
                break
            buf += chunk
        return bytes(buf)

    def close(self):
        os.close(self.fd)
