"""
Step 3: Offline Battery Power Stress Test for Yahboom K230 + F407 (640x480 LCD + UART).
Save this script to K230 as main.py via CanMV IDE:
  Tools -> Save open script to CanMV Board (as main.py)

Then disconnect CanMV IDE, unplug K230 Type-C, connect K230 5V to Batianhu V2 5V pin,
and power Batianhu V2 from the 12V E326S battery!

Expected offline behavior:
  - K230 LCD lights up with live 640x480 camera feed + green target box + TX/ACK counters.
  - Batianhu Blue LED blinks continuously at 10 Hz.
  - Run for 2-3 minutes: TX/ACK counter should climb smoothly with NO reboot (never resets to 0).
"""
import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor

WIDTH = 640
HEIGHT = 480
AIM_X = WIDTH // 2
AIM_Y = HEIGHT // 2
SEND_INTERVAL_MS = 100  # 10 Hz
GREEN_THRESHOLD = (30, 100, -64, -18, 8, 32)
MIN_GREEN_PIXELS = 25
MIN_BOX_AREA = 40


def open_uart(baudrate=115200):
    try:
        from ybUtils.YbUart import YbUart
        u = YbUart(baudrate=baudrate)
        return ("yb", u)
    except Exception:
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
ack_cnt = 0

try:
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    try:
        Display.init(Display.ST7701, width=WIDTH, height=HEIGHT, fps=30, to_ide=True)
    except Exception:
        Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=30, to_ide=True)
    MediaManager.init()
    sensor.run()
    last_send = time.ticks_ms()

    while True:
        os.exitpoint()
        frame = sensor.snapshot()
        blobs = frame.find_blobs(
            [GREEN_THRESHOLD], pixels_threshold=MIN_GREEN_PIXELS, area_threshold=MIN_BOX_AREA
        )
        target = max(blobs, key=lambda b: b.pixels()) if blobs else None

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
                if "$C,ACK," in line:
                    ack_cnt += 1

        frame.draw_cross(AIM_X, AIM_Y, color=(255, 255, 255))
        for blob in blobs:
            color = (0, 255, 0) if blob is target else (255, 255, 0)
            frame.draw_rectangle(list(blob.rect()), color=color)
        try:
            frame.draw_string_advanced(10, 10, 24, "TX:%d ACK:%d" % (seq, ack_cnt), color=(255, 255, 0))
        except Exception:
            pass
        Display.show_image(frame)
        gc.collect()
finally:
    sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
