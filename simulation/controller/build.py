from pathlib import Path as P
import subprocess,shutil,os,sys
src=P('../../embedded/stm32')
fw=P('firmware');fw.mkdir(exist_ok=True)
for p in src.iterdir():
 if p.suffix in ['.h','.c','.uvprojx','.sct']:shutil.copyfile(p,fw/p.name)
for name in ['mock_uart.h','test_green_trip.c']:shutil.copyfile('../../tests/'+name,fw/name)
subprocess.run([os.getenv('CC') or shutil.which('gcc') or r'C:/Program Files (x86)/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-O2','-Wall','-Wextra','-Werror',*(['-DSHOPB_CORNER_BENCH'] if '--corner' in sys.argv else []),*(['-DSHOPB_DEEP_BENCH'] if '--deep' in sys.argv else []),*(['-DSHOPB_ROW_BENCH','-DZONE_FIRST_RPM=30','-DZONE_FIRST_PUSH_MM=225','-DZONE_FIRST_BACKOFF_MM=330','-DZONE_FIRST_APPROACH_MM=950'] if '--bench' in sys.argv else []),'test_green_trip.c','-o','test.exe'],cwd=fw,check=True)
