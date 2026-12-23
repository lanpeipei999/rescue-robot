import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


# Examples: background, shadow, silver_background, light_blue_block.
SCENE = "blue_p_1900"
WIDTH = 640
HEIGHT = 480
FRAME_COUNT = 5
PREPARE_MS = 3500
BETWEEN_FRAMES_MS = 1000
SAMPLE_ROOT = "/sdcard/vision_samples"

if "vision_samples" not in os.listdir("/sdcard"):
    os.mkdir(SAMPLE_ROOT)
existing_sets = set(os.listdir(SAMPLE_ROOT))
set_number = 1
while "%s_%03d" % (SCENE, set_number) in existing_sets:
    set_number += 1
sample_dir = "%s/%s_%03d" % (SAMPLE_ROOT, SCENE, set_number)
os.mkdir(sample_dir)

sensor = Sensor(width=WIDTH, height=HEIGHT)
try:
    sensor.reset()
    sensor.set_framesize(width=WIDTH, height=HEIGHT)
    sensor.set_pixformat(Sensor.RGB565)
    Display.init(Display.VIRT, width=WIDTH, height=HEIGHT, fps=30, to_ide=True)
    MediaManager.init()
    sensor.run()
    print("Capturing %d frames to %s in 3.5 seconds" % (FRAME_COUNT, sample_dir))
    next_capture = time.ticks_add(time.ticks_ms(), PREPARE_MS)
    captured = 0

    while True:
        os.exitpoint()
        frame = sensor.snapshot()
        if captured < FRAME_COUNT and time.ticks_diff(time.ticks_ms(), next_capture) >= 0:
            filename = "%s/%02d.bmp" % (sample_dir, captured + 1)
            pending_path = sample_dir + "/_capture_pending.bmp"
            frame.save(pending_path)
            os.rename(pending_path, filename)
            captured += 1
            print("Saved %d/%d: %s" % (captured, FRAME_COUNT, filename))
            if captured == FRAME_COUNT:
                print("Capture complete. Press Stop when finished previewing.")
            next_capture = time.ticks_add(time.ticks_ms(), BETWEEN_FRAMES_MS)

        Display.show_image(frame)
        gc.collect()
finally:
    sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
