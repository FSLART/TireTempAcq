"""Build the SRAM-only MLX90620 probe and decode its I²C measurements."""

import math
import os
from pathlib import Path
import shutil
import struct
import subprocess


SYMBOL = "mlx90620_probe"
HEADER = struct.Struct("<5I")
CALIBRATION_BYTES = 256
FRAME = struct.Struct("<64hHh")
WORD_COUNT = (HEADER.size + CALIBRATION_BYTES + FRAME.size) // 4
MAGIC = 0x4D4C5831
ADDRESS = 0x60
ROWS = 4
RAM_BASE = "0x20000000"
FLASH_BASE = "0x08000000"


def build(project, directory):
    elf = directory / "mlx90620_probe.elf"
    binary = elf.with_suffix(".bin")
    driver = Path("Drivers/STM32F1xx_HAL_Driver")
    sources = [
        "tools/mlx90620_probe.c", "Core/Startup/startup_stm32f103cbtx.s",
        "Core/Src/system_stm32f1xx.c", "Core/Src/syscalls.c", "Core/Src/sysmem.c",
        *(str(driver / "Src" / f"stm32f1xx_hal{suffix}.c")
          for suffix in ("", "_cortex", "_gpio", "_i2c", "_rcc", "_dma")),
    ]
    commands = [
        ["arm-none-eabi-gcc", "-mcpu=cortex-m3", "-mthumb", "-Os",
         "-ffunction-sections", "-fdata-sections", "-DUSE_HAL_DRIVER",
         "-DSTM32F103xB", "-DUSER_VECT_TAB_ADDRESS", "-DVECT_TAB_SRAM",
         "-ICore/Inc", f"-I{driver / 'Inc'}", f"-I{driver / 'Inc/Legacy'}",
         "-IDrivers/CMSIS/Device/ST/STM32F1xx/Include", "-IDrivers/CMSIS/Include",
         "-Ttools/thermal_probe_ram.ld", "-Wl,--gc-sections", "--specs=nano.specs",
         "--specs=nosys.specs", *sources, "-o", str(elf)],
        ["arm-none-eabi-objcopy", "-O", "binary", str(elf), str(binary)],
    ]
    for command in commands:
        run(command, project, "Compilação do leitor MLX90620")
    return elf, binary


def run(command, directory, operation):
    result = subprocess.run(command, cwd=directory, text=True, errors="replace",
                            capture_output=True, timeout=30,
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if result.returncode:
        detail = "\n".join(filter(None, (result.stderr.strip(), result.stdout.strip())))
        if any(message in detail for message in (
            "Unable to get core ID", "No STM32 target found",
            "No ST-LINK detected", "No debug probe detected",
        )):
            raise ConnectionError(f"O ST-LINK não conseguiu ligar ao STM32 por SWD.\n{detail}")
        raise RuntimeError(f"{operation} falhou.\n{detail}")


def find_programmer(override):
    if override is not None:
        return str(override)
    if executable := shutil.which("STM32_Programmer_CLI"):
        return executable
    install = Path(os.environ.get("ProgramFiles", "C:/Program Files"))
    executable = install / "STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe"
    if executable.is_file():
        return str(executable)
    raise FileNotFoundError("STM32CubeProgrammer CLI em falta. Usa --cube-programmer com o caminho do executável.")


def programmer_command(executable, swd_khz):
    return [executable, "-c", "port=SWD", "mode=NORMAL", f"freq={swd_khz}", "reset=SWrst"]


def load(programmer, swd_khz, binary):
    run([*programmer_command(programmer, swd_khz), "-halt", "-w", str(binary),
         RAM_BASE, "-v", "-g", RAM_BASE], binary.parent, "Arranque do leitor MLX90620 via ST-LINK")


def resume_flash(programmer, swd_khz):
    run([*programmer_command(programmer, swd_khz), "-g", FLASH_BASE], None, "Arranque do firmware em flash")


def signed_byte(byte):
    return byte - 256 if byte >= 128 else byte


def temperatures(calibration, frame):
    # Melexis MLX90620 datasheet, section 7.3. Pixel index is row + 4 * column.
    vth, kt1_raw, kt2_raw = struct.unpack_from("<3h", calibration, 0xDA)
    kt1 = kt1_raw / 2**10
    kt2 = kt2_raw / 2**20
    ir = frame[:64]
    ptat, compensation_pixel = frame[64:]
    delta = ptat - vth
    ambient_delta = 2 * delta / (kt1 + math.sqrt(kt1**2 + 4 * kt2 * delta))
    ambient = 25.0 + ambient_delta
    kelvin_fourth = (ambient + 273.15)**4

    slope = ambient_delta / 2**calibration[0xD9]
    compensation = compensation_pixel - signed_byte(calibration[0xD4]) - signed_byte(calibration[0xD5]) * slope
    gradient = compensation * signed_byte(calibration[0xD8]) / 32
    common_sensitivity = int.from_bytes(calibration[0xE0:0xE2], "little") / 2**calibration[0xE2]
    pixel_sensitivity_scale = 2**calibration[0xE3]
    emissivity = int.from_bytes(calibration[0xE4:0xE6], "little") / 32768

    values = []
    for index, raw in enumerate(ir):
        offset = signed_byte(calibration[index]) + signed_byte(calibration[0x40 + index]) * slope
        sensitivity = common_sensitivity + calibration[0x80 + index] / pixel_sensitivity_scale
        corrected = (raw - offset - gradient) / (sensitivity * emissivity)
        values.append(math.sqrt(math.sqrt(corrected + kelvin_fourth)) - 273.15)
    return ambient, tuple(values[row + ROWS * col] for row in range(ROWS) for col in range(16))


def read_snapshot(read_words, connection, address):
    read = f"read_memory {address:#x} 32 {WORD_COUNT}"
    sequence_address = address + 4
    words = read_words(connection, f"set snapshot [{read}]; set seq [lindex $snapshot 1]; "
                       f"if {{($seq & 1) || $seq != [lindex [read_memory {sequence_address:#x} 32 1] 0]}} "
                       "{set snapshot {}}; set snapshot")
    if not words:
        return None
    if len(words) != WORD_COUNT or words[0] != MAGIC:
        raise ConnectionError("À espera de dados do leitor MLX90620 na RAM.")
    _, _, state, samples, errors = words[:5]
    if state != 3 or not samples:
        return state, samples, errors, ADDRESS, 0.0, 0.0, ()

    data = struct.pack(f"<{WORD_COUNT}I", *words)
    frame_offset = HEADER.size + CALIBRATION_BYTES
    try:
        ambient, pixels = temperatures(data[HEADER.size:frame_offset], FRAME.unpack_from(data, frame_offset))
    except (ValueError, ZeroDivisionError, OverflowError):
        return 6, samples, errors, ADDRESS, 0.0, 0.0, ()
    return state, samples, errors, ADDRESS, ambient, pixels[2 * 16 + 8], pixels
