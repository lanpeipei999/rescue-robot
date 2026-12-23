"""
Step 2: K230 green-block vision -> F407 UART streaming (115200 8N1).
Uses the tuned LAB green threshold from k230_green_alignment.py and streams:
  $V,<cls>,<found>,<dx>,<dy>,<area>,<seq>*<CS>\n
at ~10 Hz to F407 USART3 (PB11), while printing any ACK/PING from F407.
"""
import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor

WIDTH = 1280
HEIGHT = 960
AIM_X = WIDTH // 2
AIM_Y = HEIGHT // 2
SEND_INTERVAL_MS = 100  # 10 Hz
GREEN_THRESHOLD = (30, 100, -64, -18, 8, 32)
MIN_GREEN_PIXELS = 35
MIN_BOX_AREA = 60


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
sensor = Sensor(width=WIDTH, height=HEIGHT)
seq = 0

try:
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=30, to_ide=True)
    MediaManager.init()
    sensor.run()
    print("Green block + UART ready: %dx%d" % (WIDTH, HEIGHT))
    last_send = time.ticks_ms()

    while True:
        os.exitpoint()
        frame = sensor.snapshot()
        blobs = frame.find_blobs(
            [GREEN_THRESHOLD], pixels_threshold=MIN_GREEN_PIXELS, area_threshold=MIN_BOX_AREA
        )

        # Pick largest blob as primary target
        target = None
        if blobs:
            target = max(blobs, key=lambda b: b.pixels())

        now = time.ticks_ms()
        if time.ticks_diff(now, last_send) >= SEND_INTERVAL_MS:
            if target is not None:
                found = 1 if len(blobs) == 1 else 2
                dx = target.cx() - AIM_X
                dy = target.cy() - AIM_Y
                area = target.pixels()
                pkt = make_vision_frame(1, found, dx, dy, area, seq)
            else:
                pkt = make_vision_frame(0, 0, 0, 0, 0, seq)
            uart_send(uart, pkt)
            seq = (seq + 1) % 10000
            last_send = now

        rx = uart_read(uart)
        if rx:
            if isinstance(rx, bytes):
                rx = rx.decode("ascii", "ignore")
            for line in rx.splitlines():
                line = line.strip()
                if line:
                    print("[F407 RX] %s" % line)

        frame.draw_cross(AIM_X, AIM_Y, color=(255, 255, 255))
        for blob in blobs:
            color = (0, 255, 0) if blob is target else (255, 255, 0)
            frame.draw_rectangle(list(blob.rect()), color=color)
            frame.draw_cross(blob.cx(), blob.cy(), color=color)
        Display.show_image(frame)
        gc.collect()
finally:
    sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
