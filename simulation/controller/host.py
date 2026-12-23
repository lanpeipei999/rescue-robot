from pathlib import Path as P
import sys,operator,collections,json,csv,math
sys.path.insert(0,str(P('../../tests').resolve()))
from test_green_mission import TripTest,build_harness,ReplayFrame,m
out=P('../../simulation/results').resolve()
def compile_controller():
 folder=P('host').resolve();folder.mkdir(exist_ok=True)
 return build_harness(folder,"test_green_trip.c",["mission_core.c","mission_search.c","mission_capture.c","mission_delivery.c","mission_internal.h","mission_actions.c","mission_actions.h","mission_ctrl.h","chassis_ctrl.h","drv_imu.h","drv_servo.c","drv_servo.h","drv_vbat.h","cli_telemetry.c","cli_telemetry.h","drv_wifi.h"])

