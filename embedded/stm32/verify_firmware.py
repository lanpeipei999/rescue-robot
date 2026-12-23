#!/usr/bin/env python3
"""Verify the RescueCar R01 bench constants, project and bare-metal build."""

import argparse
from pathlib import Path, PureWindowsPath
import re
import subprocess
import sys
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
PROJECT = "RescueCar.uvprojx"
UV4 = Path(r"C:\Keil_v5\UV4\UV4.exe")
SOURCES = {
    "main.c", "bsp_core.c", "drv_servo.c", "drv_k230.c", "drv_wifi.c", "drv_imu.c", "drv_vbat.c",
    "chassis_ctrl.c", "mission_core.c", "mission_search.c", "mission_capture.c",
    "mission_delivery.c", "mission_actions.c", "cli_telemetry.c",
}

# Bench baseline from the 2026-12-09 R01 firmware. Keep independent of the live headers.
BENCH_CONFIG = """
ZONE_FIRST_APPROACH_MM 550
ZONE_FIRST_PUSH_MM 170
ZONE_FIRST_BACKOFF_MM 220
ZONE_FIRST_RPM 0
WHEEL_DIAMETER_MM 65.0f
WHEEL_COUNTS_PER_REV 1562
M1_DIR_SIGN (-1)
M2_DIR_SIGN (+1)
M3_DIR_SIGN (+1)
M4_DIR_SIGN (-1)
M1_ENC_SIGN (-1)
M2_ENC_SIGN (-1)
M3_ENC_SIGN (+1)
M4_ENC_SIGN (+1)
VEL_LOOP_MS 20U
VEL_PWM_ARR 999U
VEL_PWM_LIMIT 980
VEL_RAMP_DRPM_STEP 30
VEL_KP_Q100 60
VEL_KI_Q100 15
VEL_KFF_Q100 70
VEL_I_ACCUM_LIMIT 50000
VEL_CRUISE_MAX_RPM 110
GIMBAL_HOME_US 1700U
GIMBAL_LOOK_FAR_US 1600U
GIMBAL_LOOK_NEAR_US 2300U
GIMBAL_UP_MAX_US 1100U
GIMBAL_DN_MAX_US 2400U
GIMBAL_DY_DEADBAND_PX 24
GIMBAL_DY_STEP_DIV 4
GIMBAL_DY_STEP_MAX_US 45
GIMBAL_TRACK_SIGN (+1)
CLAW_CENTER_US 1500U
CLAW_OPEN_US 1240U
CLAW_ESCORT_US 1800U
CLAW_MIN_LIMIT_US 1220U
CLAW_MAX_LIMIT_US 1820U
K230_BAUDRATE 115200U
K230_LINK_TIMEOUT_MS 500U
MPU_I2C_ADDR 0x68U
MPU_GYRO_FS_DPS 500
MPU_YAW_DIV_10MS_Q100 655
MPU_GYRO_DEADBAND_Q100 400
HEADING_KP_Q100 25
HEADING_MAX_TURN_RPM 45
TURN_KP_Q100 20
TURN_MIN_RPM 22
TURN_MAX_RPM 65
TURN_TOL_TDEG 20
VISION_DX_DEADBAND_PX 24
VISION_TURN_NUM 60
VISION_TURN_DEN 240
VISION_TURN_MAX_RPM 65
VISION_APPROACH_RPM 60
VISION_ESCORT_RPM 42
VISION_CLOSE_AREA_PX 6000
VISION_LOST_HOLD_MS 500U
MISSION_BUMP_RPM 75
MISSION_BUMP_DIST_MM 600
MISSION_PUSH_DIST_MM 900
MISSION_BACKOFF_DIST_MM 220
VBAT_VREF_MV 3300U
VBAT_DIV_Q100 1100U
VBAT_DETECT_MIN_MV 6000U
VBAT_WARN_MV 10600U
VBAT_CRIT_MV 9800U
"""
BENCH_PINS = """
SRAM_CS_PORT GPIOG
SRAM_CS_PIN 10U
FLASH_CS_PORT GPIOB
FLASH_CS_PIN 14U
KEY1_PORT GPIOA
KEY1_PIN 0U
KEY2_PORT GPIOC
KEY2_PIN 13U
LED_PORT GPIOF
LED_R_PIN 6U
LED_G_PIN 7U
LED_B_PIN 8U
BUZZER_PORT GPIOG
BUZZER_PIN 7U
MPU_I2C_PORT GPIOB
MPU_SCL_PIN 8U
MPU_SDA_PIN 9U
VBAT_ADC_PORT GPIOC
VBAT_ADC_PIN 0U
VBAT_ADC_CHANNEL 10U
SERVO_GPIO_AF 3U
SERVO_GIMBAL_PORT GPIOE
SERVO_GIMBAL_PIN 5U
SERVO_ARM_PORT GPIOE
SERVO_ARM_PIN 6U
MOTOR_PWM_AF 3U
MOTOR_PWM_PORT GPIOC
M1_PWM_PIN 6U
M2_PWM_PIN 7U
M3_PWM_PIN 8U
M4_PWM_PIN 9U
MOTOR_STBY_PORT GPIOF
MOTOR_STBY_PIN 12U
M1_IN1_PORT GPIOF
M1_IN1_PIN 14U
M1_IN2_PORT GPIOF
M1_IN2_PIN 15U
M2_IN1_PORT GPIOG
M2_IN1_PIN 0U
M2_IN2_PORT GPIOG
M2_IN2_PIN 1U
M3_IN1_PORT GPIOG
M3_IN1_PIN 2U
M3_IN2_PORT GPIOG
M3_IN2_PIN 3U
M4_IN1_PORT GPIOG
M4_IN1_PIN 4U
M4_IN2_PORT GPIOG
M4_IN2_PIN 5U
M1_ENC_PORT GPIOE
M1_ENC_A_PIN 9U
M1_ENC_B_PIN 11U
M1_ENC_AF 1U
M2_ENC_PORT GPIOD
M2_ENC_A_PIN 12U
M2_ENC_B_PIN 13U
M2_ENC_AF 2U
M3_ENC_A_PORT GPIOA
M3_ENC_A_PIN 15U
M3_ENC_B_PORT GPIOB
M3_ENC_B_PIN 3U
M3_ENC_AF 1U
M4_ENC_PORT GPIOB
M4_ENC_A_PIN 4U
M4_ENC_B_PIN 5U
M4_ENC_AF 2U
DBG_UART_PORT GPIOA
DBG_UART_TX_PIN 9U
DBG_UART_RX_PIN 10U
DBG_UART_AF 7U
K230_UART_PORT GPIOB
K230_UART_TX_PIN 10U
K230_UART_RX_PIN 11U
K230_UART_AF 7U
WIFI_UART_PORT GPIOC
WIFI_UART_TX_PIN 10U
WIFI_UART_RX_PIN 11U
WIFI_UART_AF 8U
WIFI_EN_PORT GPIOE
WIFI_EN_PIN 2U
WIFI_RST_PORT GPIOG
WIFI_RST_PIN 15U
"""


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_header(name, baseline):
    expected = dict(line.split(maxsplit=1) for line in baseline.strip().splitlines())
    source = (ROOT / name).read_text(encoding="utf-8")
    source = re.sub(r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S)
    defines = re.findall(r"^[ \t]*#[ \t]*define[ \t]+(\w+)[ \t]+([^ \t\r\n][^\n]*)", source, re.M)
    actual = {}
    for macro, value in defines:
        require(macro not in actual, f"{name}: duplicate definition of {macro}")
        actual[macro] = " ".join(value.split())
    differences = [
        f"{macro}: expected {expected.get(macro)!r}, found {actual.get(macro)!r}"
        for macro in sorted(expected.keys() | actual.keys())
        if expected.get(macro) != actual.get(macro)
    ]
    require(not differences, f"{name}:\n  " + "\n  ".join(differences))
    print(f"PASS {name}: {len(expected)} bench constants")
    return actual


def check_project():
    project = ET.parse(ROOT / PROJECT)
    targets = project.findall("./Targets/Target")
    require(len(targets) == 1, f"{PROJECT}: expected one build target")
    target = targets[0]
    sources = set()
    for entry in target.findall(".//Groups/Group/Files/File"):
        name = entry.findtext("FileName", "").strip()
        path = PureWindowsPath(entry.findtext("FilePath", "").strip())
        require(path.name == name, f"{PROJECT}: FilePath {path} does not match {name!r}")
        require((ROOT / Path(*path.parts)).is_file(), f"{PROJECT}: missing file {path}")
        if path.suffix.lower() == ".c":
            require(path == PureWindowsPath(name) and entry.findtext("FileType") == "1",
                    f"{PROJECT}: {name} must be a C source in the project directory")
            require(name not in sources, f"{PROJECT}: duplicate C source {name}")
            sources.add(name)
    require(sources == SOURCES,
            f"{PROJECT}: missing {sorted(SOURCES - sources)}, unexpected {sorted(sources - SOURCES)}")
    require(not (ROOT / "hal_lowlevel.c").exists(), "Obsolete hal_lowlevel.c is still present")

    settings = target.find("./TargetOption/TargetArmAds")
    require(settings is not None, f"{PROJECT}: missing ARM settings")
    defines = settings.findtext("./Cads/VariousControls/Define", "").split(",")
    for define in ("SERVO_USE_LEGACY_DEVICE_HEADER", "STM32F40_41xxx"):
        require(define in (value.strip() for value in defines), f"{PROJECT}: missing {define}")
    linker = settings.find("LDads")
    require(linker is not None and linker.findtext("noStLib") == "1"
            and "--entry=Reset_Handler" in linker.findtext("Misc", "").split(),
            f"{PROJECT}: linker must enter Reset_Handler with standard libraries disabled")
    scatter = (ROOT / "rescue_car.sct").read_text(encoding="utf-8")
    require(linker.findtext("useFile") == "1"
            and PureWindowsPath(linker.findtext("ScatterFile", "")) == PureWindowsPath("rescue_car.sct")
            and re.search(r"main\.o\s*\(\s*RESET\s*,\s*\+First\s*\)", scatter),
            f"{PROJECT}: rescue_car.sct must place main.o RESET first")
    print(f"PASS {PROJECT}: {len(sources)} C sources and bare-metal linker settings")


def xor_checksum(body):
    checksum = 0
    for value in body:
        checksum ^= value
    return checksum


def valid_vision_checksum(frame):
    body, star, tail = frame[1:].partition(b"*")
    hex_pair = tail[:2]
    return (frame.startswith(b"$V,") and bool(star)
            and bool(re.fullmatch(rb"[0-9A-Fa-f]{2}", hex_pair))
            and xor_checksum(body) == int(hex_pair, 16))


def check_k230():
    for frame in (b"$V,1,1,24,-12,6000,42*7E\r\n", b"$V,1,1,24,-12,6000,42*7e\n",
                  b"$V,1,0,0,0,0,43*60\n"):
        require(valid_vision_checksum(frame), f"K230: expected valid vision frame {frame!r}")
    for frame in (b"$V,1,1,25,-12,6000,42*7E\n", b"$V,1,1,24,-12,6000,42*7G\n",
                  b"$V,1,0,0,0,0,43", b"$V,1,0,0,0,0,43*6"):
        require(not valid_vision_checksum(frame), f"K230: expected bad checksum {frame!r}")
    for seq, expected in ((42, b"$C,ACK,42*0C\n"), (-2147483648, b"$C,ACK,-2147483648*22\n")):
        body = f"C,ACK,{seq}".encode("ascii")
        reply = b"$" + body + f"*{xor_checksum(body):02X}\n".encode("ascii")
        require(reply == expected, f"K230: incorrect ACK {reply!r}")
    print("PASS K230: valid/corrupt vision checksums and ACK fixtures")


def c_div(numerator, denominator):
    """C signed division truncates toward zero. All denominators here are positive."""
    quotient = abs(numerator) // denominator
    return -quotient if numerator < 0 else quotient


def check_vbat(config):
    vref = config("VBAT_VREF_MV")
    divider = config("VBAT_DIV_Q100")
    fixtures = {
        0: (0, 0), 1: (1, 9), 676: (545, 5993), 677: (546, 6002),
        1105: (891, 9796), 1106: (891, 9804), 1195: (963, 10593), 1196: (964, 10602),
        1365: (1100, 12100), 2048: (1650, 18154), 4095: (3300, 36300),
    }
    previous_mv = 0
    scale = 4095 * 100
    for raw in range(4096):
        pin_numerator = raw * (vref * 10) + 2047
        pin_tenths = pin_numerator // 4095
        pin_mv = (pin_tenths + 5) // 10
        battery_numerator = pin_tenths * divider + 500
        battery_mv = battery_numerator // 1000
        require(0 <= max(pin_numerator, battery_numerator) <= 0xFFFFFFFF,
                f"VBAT: 32-bit intermediate overflow at raw ADC {raw}")
        require(battery_mv >= previous_mv, f"VBAT: non-monotonic at raw ADC {raw}")
        require(abs(battery_mv * scale - raw * vref * divider) <= 2 * scale,
                f"VBAT: conversion differs from ideal divider by over 2 mV at raw ADC {raw}")
        if raw in fixtures:
            require((pin_mv, battery_mv) == fixtures[raw], f"VBAT: unexpected result at raw ADC {raw}")
        previous_mv = battery_mv
    print("PASS VBAT: 4096 ADC inputs, bounded 32-bit intermediates and rounding fixtures")


def check_imu(config):
    divisor = config("MPU_YAW_DIV_10MS_Q100")
    deadband = config("MPU_GYRO_DEADBAND_Q100")
    for gz, bias, expected in (
        (655, 0, (10000, 0, 100)), (-655, 0, (-10000, 0, -100)),
        (65, 0, (992, 240, 9)), (-65, 0, (-992, -240, -9)),
        (4, 1, (0, 0, 0)), (-4, -1, (0, 0, 0)),
        (4, 0, (61, 45, 0)), (-4, 0, (-61, -45, 0)),
    ):
        corrected = gz * 100 - bias
        if -deadband < corrected < deadband:
            corrected = 0
        yaw = remainder = 0
        for _ in range(100):
            remainder += corrected
            step = c_div(remainder, divisor)
            remainder -= step * divisor
            yaw += step
        require((yaw, remainder, c_div(yaw, 100)) == expected, f"IMU: yaw scaling at gz={gz}, bias={bias}")
    print("PASS IMU: /655 scaling, signed remainder and deadband boundaries")


def check_steering(config):
    deadband = config("VISION_DX_DEADBAND_PX")
    turn_limit = config("VISION_TURN_MAX_RPM")
    wheel_limit = config("VEL_CRUISE_MAX_RPM")
    num, den = config("VISION_TURN_NUM"), config("VISION_TURN_DEN")
    chassis_src = (ROOT / "chassis_ctrl.c").read_text(encoding="utf-8", errors="replace")
    for idx, side in ((0, "left_rpm"), (1, "left_rpm"), (2, "right_rpm"), (3, "right_rpm")):
        require(re.search(rf"g_ch\.w\[{idx}\]\.target_drpm\s*=\s*{side}\s*\*\s*10;", chassis_src),
                f"chassis_ctrl.c: w[{idx}] must map to {side} (A=LF, B=LR, C=RR, D=RF)")
    for dx, linear, expected in (
        (23, 60, (60, 60, 60, 60)), (-23, 60, (60, 60, 60, 60)),
        (24, 60, (66, 66, 54, 54)), (-24, 60, (54, 54, 66, 66)),
        (320, 0, (65, 65, -65, -65)), (-320, 0, (-65, -65, 65, 65)),
        (320, 60, (110, 110, -5, -5)),
    ):
        turn = 0 if -deadband < dx < deadband else c_div(-dx * num, den)
        turn = max(-turn_limit, min(turn_limit, turn))
        left = max(-wheel_limit, min(wheel_limit, linear - turn))
        right = max(-wheel_limit, min(wheel_limit, linear + turn))
        require((left, left, right, right) == expected, f"Steering: wheel targets at dx={dx}, linear={linear}")
    print("PASS steering: dx polarity, deadband, A/B=left C/D=right mixer and saturation")


def artifact_stamp(path):
    if path.is_file():
        stat = path.stat()
        return stat.st_mtime_ns, stat.st_size
    return None


def check_map(path):
    link_map = path.read_text(encoding="utf-8", errors="replace")
    objects = set(re.findall(r"^[ \t]*(?:\d+[ \t]+){6}(\w+\.o)[ \t]*$", link_map, re.M))
    require(objects == {Path(name).with_suffix(".o").name for name in SOURCES},
            f"{path.name}: linked objects do not match the configured project sources")
    forbidden = sorted(set(re.findall(
        r"\b(?:__main|__aeabi_(?:u?ldivmod|[fd]\w*|[iul]+2[fd]\w*))\b", link_map,
    )))
    require(not forbidden, f"{path.name}: forbidden runtime symbols {forbidden}")
    totals = re.search(r"^\s*\d+\s+\d+\s+\d+\s+(\d+)\s+\d+\s+\d+\s+Grand Totals\b", link_map, re.M)
    require(totals and totals[1] == "0", f"{path.name}: missing size totals or nonzero RW-data")
    entry = re.search(r"Image Entry point\s*:\s*(0x[0-9a-fA-F]+)", link_map)
    reset = re.search(r"^\s*Reset_Handler\s+(0x[0-9a-fA-F]+)\s+Thumb Code\b", link_map, re.M)
    require(entry and reset and int(entry[1], 16) == int(reset[1], 16),
            f"{path.name}: image entry does not point to Reset_Handler")
    require(re.search(r"^\s*vector_table\s+0x08000000\s+Data\s+276\s+main\.o\(RESET\)", link_map, re.M),
            f"{path.name}: vector_table is missing from main.o RESET at 0x08000000")
    print(f"PASS {path.name}: RW-data=0, Reset_Handler/vector placement and runtime symbols")


def check_build():
    require(UV4.is_file(), f"Keil executable unavailable: {UV4}")
    log = ROOT / "build.txt"
    link_map = ROOT / "Objects" / "RescueCar.map"
    old_log, old_map = artifact_stamp(log), artifact_stamp(link_map)
    command = [str(UV4), "-b", PROJECT, "-j0", "-o", log.name]
    print("RUN " + " ".join(command), flush=True)
    result = subprocess.run(command, cwd=ROOT, timeout=180, check=False)
    new_log = artifact_stamp(log)
    have_log = new_log is not None and new_log != old_log
    build_log = log.read_text(encoding="utf-8", errors="replace") if have_log else ""
    require(result.returncode == 0,
            f"Keil exited {result.returncode}.\n{build_log.rstrip()}")
    require(have_log, "Keil did not write a fresh build.txt")
    status = re.findall(r"(\d+) Error\(s\),\s*(\d+) Warning\(s\)", build_log)
    require(status == [("0", "0")], f"Keil did not report a clean build.\n{build_log.rstrip()}")
    sizes = re.findall(r"^Program Size:[^\n]*\bRW-data=(\d+)[^\n]*", build_log, re.M)
    new_map = artifact_stamp(link_map)
    require(new_map is not None, f"Keil map missing: {link_map}")
    if "linking..." in build_log.lower() or new_map != old_map:
        require(new_map != old_map and sizes == ["0"],
                f"Keil did not report RW-data=0 with a fresh map.\n{build_log.rstrip()}")
    elif sizes:
        require(sizes == ["0"], f"Keil reported nonzero RW-data.\n{build_log.rstrip()}")
    print(build_log.strip())
    check_map(link_map)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-build", action="store_true", help="Run checks without invoking Keil")
    args = parser.parse_args()
    try:
        macros = check_header("car_config.h", BENCH_CONFIG)
        check_header("board_pins.h", BENCH_PINS)
        check_project()

        def config(name):
            return int(macros[name].strip("()").rstrip("Uu"), 0)

        check_k230()
        check_vbat(config)
        check_imu(config)
        check_steering(config)
        if args.skip_build:
            print("SKIP Keil build and map checks (--skip-build)")
        else:
            check_build()
    except (ValueError, OSError, ET.ParseError, subprocess.TimeoutExpired) as error:
        print(f"FAIL {error}", file=sys.stderr)
        return 1
    print("All selected firmware checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
