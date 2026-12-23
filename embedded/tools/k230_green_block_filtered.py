import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


WIDTH = 640
HEIGHT = 480
AIM_X = WIDTH // 2
REPORT_INTERVAL_MS = 200
# Require stronger green and exclude pixels with a blue cast. Tune with the actual block.
GREEN_THRESHOLD = (30, 100, -64, -18, 8, 32)

sensor = Sensor(width=WIDTH, height=HEIGHT)
try:
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=100, to_ide=True)
    MediaManager.init()
    sensor.run()
    print("Green block alignment ready")
    last_report = time.ticks_ms()

    while True:
        os.exitpoint()
        frame = sensor.snapshot()
        blobs = frame.find_blobs([GREEN_THRESHOLD], pixels_threshold=100, area_threshold=100)
        frame.draw_cross(AIM_X, HEIGHT // 2, color=(255, 255, 255))
        for blob in blobs:
            frame.draw_rectangle(list(blob.rect()), color=(255, 255, 0))
            frame.draw_cross(blob.cx(), blob.cy(), color=(255, 255, 0))
        Display.show_image(frame)

        now = time.ticks_ms()
        if time.ticks_diff(now, last_report) >= REPORT_INTERVAL_MS:
            if len(blobs) == 1:
                print("dx_px=%+d" % (blobs[0].cx() - AIM_X))
            elif blobs:
                print("MULTIPLE_TARGETS")
            else:
                print("NO_TARGET")
            last_report = now
        gc.collect()
finally:
    sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
