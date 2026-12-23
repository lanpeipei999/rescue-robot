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
CENTER_SAMPLE_ROI = (AIM_X - 3, AIM_Y - 3, 7, 7)
REPORT_INTERVAL_MS = 200
# Require stronger green and exclude pixels with a blue cast. Tune with the actual block.
GREEN_THRESHOLD = (30, 100, -64, -18, 8, 32)
MIN_GREEN_PIXELS = 35
MIN_BOX_AREA = 60

sensor = Sensor(width=WIDTH, height=HEIGHT)
try:
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=30, to_ide=True)
    MediaManager.init()
    sensor.run()
    print("Green block alignment ready: %dx%d" % (WIDTH, HEIGHT))
    last_report = time.ticks_ms()

    while True:
        os.exitpoint()
        frame = sensor.snapshot()
        blobs = frame.find_blobs(
            [GREEN_THRESHOLD], pixels_threshold=MIN_GREEN_PIXELS, area_threshold=MIN_BOX_AREA
        )
        now = time.ticks_ms()
        if time.ticks_diff(now, last_report) >= REPORT_INTERVAL_MS:
            if len(blobs) == 1:
                target = blobs[0]
                print("dx_px=%+d pixels=%d box=%dx%d" % (
                    target.cx() - AIM_X, target.pixels(), target.w(), target.h()
                ))
            elif blobs:
                print("MULTIPLE_TARGETS")
            else:
                center = frame.get_statistics(roi=CENTER_SAMPLE_ROI)
                print("NO_TARGET center_lab=(%d,%d,%d)" % (
                    center.l_median(), center.a_median(), center.b_median()
                ))
            last_report = now

        frame.draw_cross(AIM_X, AIM_Y, color=(255, 255, 255))
        for blob in blobs:
            frame.draw_rectangle(list(blob.rect()), color=(255, 255, 0))
            frame.draw_cross(blob.cx(), blob.cy(), color=(255, 255, 0))
        Display.show_image(frame)
        gc.collect()
finally:
    sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
