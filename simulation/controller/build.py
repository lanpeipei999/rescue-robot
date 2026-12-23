from pathlib import Path as P
import subprocess,shutil,os
src=P('../../embedded/stm32')
fw=P('firmware');fw.mkdir(exist_ok=True)
for p in src.iterdir():
 if p.suffix in ['.h','.c','.uvprojx','.sct']:shutil.copyfile(p,fw/p.name)
shutil.copyfile('oval.h',fw/'oval.h')
for name in ['mock_uart.h','test_green_trip.c']:shutil.copyfile('../../tests/'+name,fw/name)
p=fw/'mission_core.c';s=p.read_text(encoding='utf-8-sig');s=s.replace('void mission_enter_mode(robot_mode_t next)','''#include "oval.h"
void mission_enter_mode(robot_mode_t next)''').replace('g_app.mission_start_ms = hal_millis();','g_app.mission_start_ms = hal_millis(); oval_reset();').replace('    opponent = (v->flags','''    if(g_app.team == TEAM_RED && g_app.mstep == MS_SEARCH_GREEN) {
        oval_tick(v,new_frame);
        return;
    }
    opponent = (v->flags''')
p.write_text(s,encoding='utf-8-sig')
p=fw/'test_green_trip.c';p.write_text(p.read_text(encoding='utf-8-sig').replace('mission_step_name(),','oval_names[np],'))
subprocess.run([r'C:/Program Files (x86)/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-O2','-Wall','-Wextra','-Werror','-DZONE_FIRST_RPM=22','-DZONE_FIRST_PUSH_MM=130','test_green_trip.c','-o','test.exe'],cwd=fw,check=True)


