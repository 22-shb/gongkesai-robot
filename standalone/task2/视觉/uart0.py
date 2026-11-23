import os
import re
UART_DEV="/dev/ttyS0"
UART_BAUD=115200
log=print
class PosixUart:
    """Single-threaded Linux UART transport; no Maix UART object or callbacks.

    Only transport changes: wire format, parser, observation rate and state
    machine belong to the caller. A completed write means accepted by the OS,
    not an acknowledgement from the STM32.
    """

    def __init__(self, device, baud):
        import os as posix_os
        import termios
        import select
        import time as host_time
        import errno

        if baud != 115200:
            raise ValueError("POSIX UART diagnostic supports 115200 only")
        self._os = posix_os
        self._select = select.select
        self._clock = host_time.monotonic
        self._errno = errno
        self._fd = None
        self._write_timeout = 0.020
        fd = posix_os.open(device, posix_os.O_RDWR | posix_os.O_NOCTTY | posix_os.O_NONBLOCK)
        self._fd = fd
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0  # raw input: no software flow control or CR/LF mapping
            attrs[1] = 0  # raw output
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL  # 8N1, no RTS/CTS
            attrs[3] = 0  # no canonical buffering, echo, or terminal signals
            attrs[4] = attrs[5] = termios.B115200
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            # Discard only input left by the removed SDK listener, once at open.
            termios.tcflush(fd, termios.TCIFLUSH)
        except BaseException:
            self.close()
            raise

    def _require_open(self):
        if self._fd is None:
            raise OSError(self._errno.EBADF, "UART is closed")
        return self._fd

    def read(self, max_bytes=256, timeout_ms=0):
        fd = self._require_open()
        if timeout_ms != 0:
            raise ValueError("POSIX UART read is nonblocking; use timeout_ms=0")
        if not 1 <= max_bytes <= 256:
            raise ValueError("UART read size must be 1..256")
        try:
            return self._os.read(fd, max_bytes)
        except OSError as exc:
            if exc.errno in (self._errno.EAGAIN, self._errno.EWOULDBLOCK, self._errno.EINTR):
                return b""
            raise

    def write(self, data):
        fd = self._require_open()
        payload = bytes(data)
        if len(payload) > 256:
            raise ValueError("UART write size must be <=256")
        offset = 0
        deadline = self._clock() + self._write_timeout
        while offset < len(payload):
            remaining = deadline - self._clock()
            if remaining <= 0:
                raise TimeoutError("POSIX UART TX timeout: %d/%d bytes" % (offset, len(payload)))
            try:
                written = self._os.write(fd, payload[offset:])
            except OSError as exc:
                if exc.errno not in (self._errno.EAGAIN, self._errno.EWOULDBLOCK, self._errno.EINTR):
                    raise
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise TimeoutError("POSIX UART TX timeout: %d/%d bytes" % (offset, len(payload)))
                try:
                    _, ready, _ = self._select([], [fd], [], remaining)
                except InterruptedError:
                    continue  # Deadline is checked again; no unbounded busy retry.
                if not ready:
                    raise TimeoutError("POSIX UART TX timeout: %d/%d bytes" % (offset, len(payload)))
                continue
            if not 0 < written <= len(payload) - offset:
                raise OSError(self._errno.EIO, "POSIX UART invalid/zero write: %s" % written)
            offset += written
        return offset

    def close(self):
        fd, self._fd = self._fd, None
        if fd is not None:
            self._os.close(fd)


def uart0_preflight():
    """Reject a console, DMA-assigned, or occupied UART0 before opening it."""
    import errno
    import glob

    if UART_DEV != '/dev/ttyS0':
        raise RuntimeError('UART0 PIO variant requires /dev/ttyS0')
    with open('/proc/cmdline', 'r') as stream:
        command_line = stream.read(8192)
    with open('/proc/consoles', 'r') as stream:
        consoles = stream.read(8192)
    if re.search(r'(?:^|\s)console=ttyS0(?:,|\s|$)', command_line):
        raise RuntimeError('UART0 is the kernel console. Disable maix_system_console and reboot normally first.')
    for line in consoles.splitlines():
        if line.split() and line.split()[0] == 'ttyS0' and re.search(r'\([^)]*E[^)]*\)', line):
            raise RuntimeError('UART0 kernel console is still enabled; refusing control traffic')
    with open('/boot/configs', 'r') as stream:
        configs = stream.read(65537)
    values = re.findall(r'(?m)^[ \t]*maix_system_console[ \t]*=[ \t]*([01])[ \t]*(?:#[^\r\n]*)?\r?$', configs)
    if values != ['0']:
        raise RuntimeError('Expected one maix_system_console=0 boot setting; refusing UART0')
    node = '/sys/class/tty/ttyS0/device/of_node'
    if not os.path.isdir(node):
        raise RuntimeError('UART0 device tree unavailable; cannot verify missing DMA assignments')
    if os.path.exists(node + '/dmas') or os.path.exists(node + '/dma-names'):
        raise RuntimeError('UART0 has DMA assignments on this image; this PIO workaround does not apply')
    driver = os.path.realpath('/sys/class/tty/ttyS0/device/driver')
    if os.path.basename(driver) != 'ax-apb-uart':
        raise RuntimeError('UART0 driver is not the inspected ax-apb-uart driver: ' + driver)
    owners = set()
    for descriptor in glob.glob('/proc/[0-9]*/fd/[0-9]*'):
        try:
            target = os.readlink(descriptor)
        except OSError as exc:
            if exc.errno in (errno.ENOENT, errno.ESRCH, errno.EBADF):
                continue  # A process or descriptor disappeared during enumeration.
            raise RuntimeError('Cannot verify UART0 ownership: ' + str(exc))
        if target == '/dev/ttyS0':
            owners.add(descriptor.split('/')[2])
    if owners:
        raise RuntimeError('UART0 already opened by PID(s) ' + ','.join(sorted(owners)) +
                           '; stop its login/terminal service before testing')
    log('UART0 PRECHECK OK: no kernel console, no DT DMA channels, no existing UART0 owner; expecting PIO fallback')


def init_uart(comm):
    uart0_preflight()
    if not hasattr(comm, "rm_default_comm_listener"):
        raise RuntimeError("UART0 diagnostic requires maix.comm.rm_default_comm_listener")
    log("UART0: releasing SDK default listener (normally UART4 on this device)")
    removed = comm.rm_default_comm_listener()
    log("SDK default listener removal returned", removed)
    port = PosixUart(UART_DEV, UART_BAUD)
    log("UART0 BACKEND=POSIX / U0T=TX U0R=RX / no pin remapping / DMA_UNASSIGNED / 115200 8N1")
    return port