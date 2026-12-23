"""
Step 1: Pure K230 <-> F407 UART link test (no camera required).
Run in CanMV IDE while K230 is powered via PC Type-C.

Wiring (K230 4P PH2.0 -> Batianhu V2):
  TX  -> F407 PB11
  RX  -> F407 PB10
  GND -> F407 GND
  5V  -> DO NOT CONNECT while Type-C is plugged into PC!

Expected:
  - K230 sends $V,9,1,<dx>,0,100,<seq>*<CS>\n every 500 ms.
  - F407 toggles Blue LED, prints parsed line to PC COM port, and replies $C,ACK,<seq>*<CS>\n.
  - K230 prints [F407 RX] $C,ACK,<seq>*<CS> in CanMV IDE serial terminal.
"""
import time


def open_uart(baudrate=115200):
    try:
        from ybUtils.YbUart import YbUart
        u = YbUart(baudrate=baudrate)
        print("Opened Yahboom YbUart @ %d" % baudrate)
        return ("yb", u)
    except Exception as e:
        print("YbUart unavailable (%s), fallback to UART2 GPIO11/12" % e)
        from machine import FPIOA, UART
        fpioa = FPIOA()
        fpioa.set_function(11, FPIOA.UART2_TXD)
        fpioa.set_function(12, FPIOA.UART2_RXD)
        u = UART(UART.UART2, baudrate=baudrate,
                 bits=UART.EIGHTBITS, parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)
        print("Opened machine.UART2 (TX=11, RX=12) @ %d" % baudrate)
        return ("raw", u)


def uart_send(handle, text):
    kind, u = handle
    if kind == "yb":
        u.send(text)
    else:
        u.write(text.encode("ascii"))


def uart_read(handle):
    kind, u = handle
    if kind == "yb":
        return u.read()
    else:
        if u.any():
            data = u.read()
            return data.decode("ascii", "ignore") if data else ""
        return ""


def make_vision_frame(cls_id, found, dx, dy, area, seq):
    body = "V,%d,%d,%d,%d,%d,%d" % (cls_id, found, dx, dy, area, seq)
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return "$%s*%02X\n" % (body, cs)


uart = open_uart(115200)
seq = 0

try:
    while True:
        dx = ((seq % 21) - 10) * 10
        frame = make_vision_frame(9, 1, dx, 0, 100, seq)
        uart_send(uart, frame)
        print("[K230 TX] %s" % frame.strip())
        seq = (seq + 1) % 10000

        # Wait 500 ms while polling ACK/PING from F407
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < 500:
            rx = uart_read(uart)
            if rx:
                if isinstance(rx, bytes):
                    rx = rx.decode("ascii", "ignore")
                for line in rx.splitlines():
                    line = line.strip()
                    if line:
                        print("[F407 RX] %s" % line)
            time.sleep_ms(20)
except KeyboardInterrupt:
    print("Stopped by user.")
