import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


WIDTH = 640
HEIGHT = 480
# Initial LAB threshold from the CanMV example. Tune it with the actual block.
GREEN_THRESHOLD = (30, 100, -64, -8, -32, 32)

sensor = Sensor(width=WIDTH, height=HEIGHT)
try:
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=100, to_ide=True)
    MediaManager.init()
    sensor.run()
    print("Green block test ready")

    while True:
        os.exitpoint()
        frame = sensor.snapshot()
        blobs = frame.find_blobs([GREEN_THRESHOLD], pixels_threshold=100, area_threshold=100)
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
