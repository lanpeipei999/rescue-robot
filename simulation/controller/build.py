from pathlib import Path as P
import subprocess,shutil,os,sys
src=P('../../embedded/stm32')
fw=P('firmware');fw.mkdir(exist_ok=True)
for p in src.iterdir():
 if p.suffix in ['.h','.c','.uvprojx','.sct']:shutil.copyfile(p,fw/p.name)
for name in ['mock_uart.h','test_green_trip.c']:shutil.copyfile('../../tests/'+name,fw/name)
if '--native' in sys.argv and {'--bench','--deep','--corner'}.intersection(sys.argv):
 sys.exit('--native cannot be combined with replay options')
if '--corner' in sys.argv:
 if not {'--bench', '--deep'} <= set(sys.argv): sys.exit('--corner requires --bench --deep')
 shutil.copyfile('corner.h',fw/'corner.h')
bay_args = ['-DZONE_FIRST_RPM=30','-DZONE_FIRST_PUSH_MM=250','-DZONE_FIRST_BACKOFF_MM=330','-DZONE_FIRST_APPROACH_MM=1500'] if '--native' in sys.argv else []
subprocess.run([os.getenv('CC') or shutil.which('gcc') or r'C:/Program Files (x86)/Dev-Cpp/MinGW64/bin/gcc.exe','-std=c99','-O2','-Wall','-Wextra','-Werror',*(['-DSHOPB_CORNER_BENCH'] if '--corner' in sys.argv else []),*(['-DSHOPB_DEEP_BENCH'] if '--deep' in sys.argv else []),*(['-DSHOPB_ROW_BENCH','-DZONE_FIRST_RPM=30','-DZONE_FIRST_PUSH_MM=225','-DZONE_FIRST_BACKOFF_MM=330','-DZONE_FIRST_APPROACH_MM=950'] if '--bench' in sys.argv else []),*bay_args,'test_green_trip.c','-o','test.exe'],cwd=fw,check=True)

marker=fw/'visual_grid'
if '--corner' in sys.argv: marker.touch()
else: marker.unlink(missing_ok=True)
native=fw/'native_grid'
if '--native' in sys.argv: native.touch()
else: native.unlink(missing_ok=True)
