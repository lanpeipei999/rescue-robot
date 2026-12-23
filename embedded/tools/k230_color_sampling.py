import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


WIDTH = 640
HEIGHT = 480
SAMPLE_ROI = (WIDTH // 2 - 5, HEIGHT // 2 - 5, 11, 11)
GUIDE_BOX = (WIDTH // 2 - 12, HEIGHT // 2 - 12, 25, 25)
REPORT_INTERVAL_MS = 1000

sensor = Sensor(width=WIDTH, height=HEIGHT)
try:
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=30, to_ide=True)
    MediaManager.init()
    sensor.run()
    print("Color sampling ready: fill the white box with the target surface")
    last_report = time.ticks_ms()

    while True:
        os.exitpoint()
        frame = sensor.snapshot()
        now = time.ticks_ms()
        if time.ticks_diff(now, last_report) >= REPORT_INTERVAL_MS:
            stats = frame.get_statistics(roi=SAMPLE_ROI)
            print("LAB median=(%d,%d,%d) Q1=(%d,%d,%d) Q3=(%d,%d,%d)" % (
                stats.l_median(), stats.a_median(), stats.b_median(),
                stats.l_lq(), stats.a_lq(), stats.b_lq(),
                stats.l_uq(), stats.a_uq(), stats.b_uq(),
            ))
            last_report = now

        frame.draw_rectangle(GUIDE_BOX, color=(255, 255, 255))
        Display.show_image(frame)
        gc.collect()
finally:
    sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
