#!/usr/bin/env python3
"""Mostra a matriz térmica do MLX90620 ou MLX90641 via STM32 e ST-LINK."""

import argparse
from collections import deque
from contextlib import contextmanager, suppress
from functools import partial
import math
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
from tkinter import ttk

from tools import mlx90620_probe


COLS = 16
ROWS = {"MLX90620": mlx90620_probe.ROWS, "MLX90641": 12}
POLL_HZ = {"MLX90620": 4, "MLX90641": 10}
HEADER = struct.Struct("<IIIIiIIIIIfffff")
PIXELS = struct.Struct(f"<{COLS * ROWS['MLX90641']}f")
WORD_COUNT = (HEADER.size + PIXELS.size) // 4
RAM_START, RAM_END = 0x20000000, 0x20005000
FLASH_START = 0x08000000
STATES = (
    "A detetar o sensor", "Sensor sem resposta", "A aguardar as duas subpáginas",
    "Leitura válida", "Falha no I²C", "PEC inválido", "Dados inválidos",
    "Falha na calibração", "Tempo de espera excedido",
)
PALETTE = ((28, 29, 94), (34, 91, 178), (22, 166, 162),
           (236, 218, 66), (234, 98, 36), (156, 25, 47))
BACKGROUND, FOREGROUND, MUTED = "#141921", "#edf3fb", "#a9b5c6"
CELL = 36


class FirmwareMismatch(ValueError):
    pass


def firmware_symbols(elf, symbol="sensor_test", byte_count=WORD_COUNT * 4):
    output = subprocess.run(
        ["arm-none-eabi-nm", "--defined-only", "-S", str(elf)],
        check=True, capture_output=True, text=True,
    ).stdout
    address = vectors = reset = None
    for line in output.splitlines():
        fields = line.split()
        if len(fields) == 4 and fields[-1] == symbol:
            address, size = (int(value, 16) for value in fields[:2])
            if (size != byte_count or address % 4 != 0
                    or not RAM_START <= address <= RAM_END - size):
                raise ValueError(f"A estrutura {symbol} do ELF é incompatível com o visualizador.")
        elif len(fields) >= 3 and fields[-1] == "g_pfnVectors":
            vectors = int(fields[0], 16)
        elif len(fields) >= 3 and fields[-1] == "Reset_Handler":
            reset = int(fields[0], 16) | 1
    if address is None or vectors is None or reset is None:
        raise ValueError("O ELF não contém os símbolos do firmware de teste.")
    return address, vectors, reset


@contextmanager
def open_probe(executable, swd_khz=4000):
    # O CubeIDE inclui OpenOCD, por vezes sem os ficheiros de configuração Tcl.
    commands = [
        "bindto 127.0.0.1", "gdb_port disabled", "telnet_port disabled",
        "adapter driver st-link",
        "st-link vid_pid 0x0483 0x3752 0x0483 0x3748 0x0483 0x374b "
        "0x0483 0x374e 0x0483 0x374f 0x0483 0x3753 0x0483 0x3754",
        "transport select dapdirect_swd", f"adapter speed {swd_khz}",
        "swd newdap stm32 cpu", "dap create stm32.dap -chain-position stm32.cpu",
        "target create stm32.cpu cortex_m -dap stm32.dap",
        "cortex_m reset_config sysresetreq",
    ]
    with socket.socket() as reservation:
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
    arguments = [executable]
    for command in commands + [f"tcl_port {port}", "init"]:
        arguments.extend(("-c", command))

    with tempfile.TemporaryFile() as log, subprocess.Popen(
        arguments, stdout=log, stderr=log,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
    ) as process:
        try:
            deadline = time.monotonic() + 5.0
            while process.poll() is None and time.monotonic() < deadline:
                try:
                    connection = socket.create_connection(("127.0.0.1", port), timeout=0.25)
                    break
                except OSError:
                    time.sleep(0.05)
            else:
                log.seek(0)
                details = log.read().decode(errors="replace").strip()
                if "Target voltage:" in details and "unable to connect to the target" in details:
                    raise ConnectionError(f"O ST-LINK não conseguiu ligar ao STM32 por SWD.\n{details}")
                raise ConnectionError(
                    "OpenOCD não conseguiu ligar ao STM32. Fecha a sessão Debug ou faz Disconnect "
                    f"no CubeProgrammer para libertar o ST-LINK.\n{details}"
                )

            with connection:
                connection.settimeout(1)
                try:
                    yield connection
                finally:
                    with suppress(OSError, subprocess.TimeoutExpired):
                        connection.sendall(b"shutdown\x1a")
                        process.wait(timeout=1)
        finally:
            if process.poll() is None:
                process.terminate()


def read_words(connection, command):
    connection.sendall(command.encode("ascii") + b"\x1a")
    reply = bytearray()
    while True:
        chunk = connection.recv(4096)
        if not chunk:
            raise ConnectionError("Ligação ao OpenOCD terminada.")
        reply.extend(chunk)
        if reply.endswith(b"\x1a"):
            break
    try:
        return [int(word, 16) for word in reply[:-1].split()]
    except ValueError as error:
        raise ConnectionError("O OpenOCD falhou ao ler a memória do STM32.") from error


def check_firmware(connection, vectors, reset):
    read_boot = ("set vtor [lindex [read_memory 0xe000ed08 32 1] 0]; "
                 "concat $vtor [read_memory [expr {$vtor + 4}] 32 1]")
    active = read_words(connection, read_boot)
    if (len(active) == 2 and vectors == FLASH_START and 0x1FFF0000 <= active[1] < RAM_START
            and read_words(connection, f"read_memory {vectors + 4:#x} 32 1") == [reset]):
        # A sessão de programação pode deixar o núcleo no bootloader mesmo com a flash válida.
        active = read_words(connection, f"reset run; sleep 100; {read_boot}")
    if len(active) != 2:
        raise ConnectionError("Falha na leitura da tabela de vetores.")
    active_vectors, active_reset = active
    # No arranque em flash, VTOR pode ficar em zero graças ao alias do STM32.
    aliased_flash = active_vectors == 0 and vectors == FLASH_START
    if (active_vectors != vectors and not aliased_flash) or active_reset != reset:
        raise FirmwareMismatch("O firmware em execução não corresponde ao ELF escolhido. Usa o ELF da build carregada no STM32.")


def read_snapshot(connection, address):
    read = f"read_memory {address:#x} 32"
    # Compara duas leituras completas da matriz para descartar uma publicação a meio.
    words = read_words(connection, f"set first [{read} {WORD_COUNT}]; "
                       f"if {{[lindex $first 5] == 0x33 && [lindex $first 0] == 3}} "
                       f"{{if {{$first ne [{read} {WORD_COUNT}]}} {{set first {{}}}}}}; set first")
    if not words:
        return None
    try:
        if len(words) != WORD_COUNT:
            raise ValueError
        data = struct.pack(f"<{WORD_COUNT}I", *words)
    except (ValueError, struct.error) as error:
        raise ValueError("Falha na leitura da RAM. Confirma o ST-LINK e o ELF em execução.") from error

    state, samples, errors, _, _, sensor, _, _, _, _, ambient, object_c, *_ = HEADER.unpack_from(data)
    if state >= len(STATES) or sensor not in (0, 0x33, 0x5A):
        raise ValueError("A RAM não contém sensor_test. Confirma que o firmware do ELF está em execução.")
    pixels = PIXELS.unpack_from(data, HEADER.size) if sensor == 0x33 and state == 3 and samples else ()
    if pixels and not all(math.isfinite(value) for value in pixels):
        return None
    return state, samples, errors, sensor, ambient, object_c, pixels


def read_live(executable, swd_khz, firmware, updates, stop, poll_hz, snapshot_reader=read_snapshot):
    address, vectors, reset = firmware
    poll_period = 1 / poll_hz
    last_error = ""
    while not stop.is_set():
        try:
            with open_probe(executable, swd_khz) as connection:
                check_firmware(connection, vectors, reset)
                next_poll = time.monotonic()
                boot_deadline = next_poll + 1 if vectors == FLASH_START else None
                while not stop.is_set():
                    snapshot = snapshot_reader(connection, address)
                    if snapshot is not None:
                        updates.append((snapshot, ""))
                        last_error = ""
                        if snapshot[:4] != (0, 0, 0, 0):
                            boot_deadline = None
                        elif boot_deadline is not None and time.monotonic() >= boot_deadline:
                            # Um reset do programador pode deixar um interrupt ativo antes da primeira leitura.
                            read_words(connection, "reset run; list")
                            boot_deadline = None
                    now = time.monotonic()
                    next_poll = max(next_poll + poll_period, now)
                    stop.wait(next_poll - now)
        except FirmwareMismatch as error:
            updates.append((None, str(error)))
            return
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            message = str(error) or "Falha temporária na leitura SWD."
            summary = message.splitlines()[0]
            updates.append((None, f"A tentar religar. {summary}"))
            if sys.stderr is not None and summary != last_error:
                print(message, file=sys.stderr)
            last_error = summary
            stop.wait(1)


def run_sensor(args, project, model, updates, stop):
    poll_hz = POLL_HZ[model]
    try:
        if model == "MLX90641":
            if not args.elf.is_file():
                raise FileNotFoundError(f"ELF não encontrado em {args.elf}. Indica o ELF da build em execução.")
            firmware = firmware_symbols(args.elf)
            read_live(args.openocd, args.swd_khz, firmware, updates, stop, poll_hz)
            return

        updates.append((None, "A preparar o leitor MLX90620 em RAM"))
        programmer = mlx90620_probe.find_programmer(args.cube_programmer)
        with tempfile.TemporaryDirectory(prefix="tiretemp-mlx90620-") as directory:
            elf, binary = mlx90620_probe.build(project, Path(directory))
            firmware = firmware_symbols(elf, mlx90620_probe.SYMBOL, mlx90620_probe.WORD_COUNT * 4)
            reported_error = False
            while not stop.is_set():
                try:
                    mlx90620_probe.load(programmer, args.swd_khz, binary)
                    break
                except ConnectionError as error:
                    updates.append((None, "À espera de ligação SWD ao STM32. A tentar novamente…"))
                    if not reported_error and sys.stderr is not None:
                        print(error, file=sys.stderr)
                        reported_error = True
                    stop.wait(2)
            else:
                return
            try:
                reader = partial(mlx90620_probe.read_snapshot, read_words)
                read_live(args.openocd, args.swd_khz, firmware, updates, stop, poll_hz, reader)
            finally:
                mlx90620_probe.resume_flash(programmer, args.swd_khz)
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        message = str(error) or "Falha temporária na comunicação com a placa."
        updates.append((None, message.splitlines()[0]))
        if sys.stderr is not None:
            print(message, file=sys.stderr)


def color(value, low, high):
    position = min(1.0, max(0.0, (value - low) / (high - low))) * (len(PALETTE) - 1)
    index = min(int(position), len(PALETTE) - 2)
    mix = position - index
    first, second = PALETTE[index:index + 2]
    return "#{:02x}{:02x}{:02x}".format(*(round(a + (b - a) * mix) for a, b in zip(first, second)))


def label_color(fill):
    red, green, blue = (int(fill[i:i + 2], 16) for i in (1, 3, 5))
    brightness = 299 * red + 587 * green + 114 * blue
    return "#10151a" if brightness >= 145000 else FOREGROUND


class ThermalViewer:
    def __init__(self, root, limits, model):
        self.low, self.high = limits
        self.root = root
        self.last_sample = None
        self.last_seen = time.monotonic()
        root.title("TireTempAcq · Câmara térmica")
        root.configure(bg=BACKGROUND)
        root.resizable(False, False)

        self.title = self.label("", 19, FOREGROUND)
        controls = tk.Frame(root, bg=BACKGROUND)
        controls.pack(anchor="w", padx=18, pady=(6, 4))
        tk.Label(controls, text="Sensor", bg=BACKGROUND, fg=FOREGROUND,
                 font=("Segoe UI", 10)).pack(side="left", padx=(0, 8))
        self.model = tk.StringVar(value=model)
        self.selector = ttk.Combobox(controls, textvariable=self.model, values=tuple(ROWS),
                                     state="readonly", width=14)
        self.selector.pack(side="left")
        self.details = self.label("", 11, MUTED)
        self.canvas = tk.Canvas(root, width=COLS * CELL, bg="#0b1017", highlightthickness=0)
        self.canvas.pack(padx=18, pady=(12, 8))

        legend = tk.Canvas(root, width=COLS * CELL, height=32, bg=BACKGROUND, highlightthickness=0)
        legend.pack(padx=18)
        for x in range(COLS * CELL):
            value = self.low + (self.high - self.low) * x / (COLS * CELL - 1)
            legend.create_line(x, 0, x, 12, fill=color(value, self.low, self.high))
        for x, value, anchor in ((0, self.low, "w"), (COLS * CELL // 2, (self.low + self.high) / 2, "center"),
                                 (COLS * CELL - 1, self.high, "e")):
            legend.create_text(x, 22, text=f"{value:g} °C", fill=MUTED, anchor=anchor)
        self.status = self.label("A aguardar a primeira amostra", 10, MUTED, pady=(1, 12))
        self.status.configure(wraplength=COLS * CELL, justify="left")
        self.set_layout(model)

    def set_layout(self, model):
        rows = ROWS[model]
        self.swd_rate = f"SWD {POLL_HZ[model]} Hz"
        self.last_sample = None
        self.last_seen = time.monotonic()
        self.title.configure(text=f"Matriz térmica  ·  {COLS} × {rows}")
        self.details.configure(text=self.swd_rate)
        self.status.configure(text="A ligar à placa")
        self.canvas.delete("all")
        self.canvas.configure(height=rows * CELL)
        self.cells = [
            self.canvas.create_rectangle(col * CELL, row * CELL, (col + 1) * CELL, (row + 1) * CELL,
                                         outline=BACKGROUND, fill="#212b37", tags=("matrix-cell",))
            for row in range(rows) for col in range(COLS)
        ]
        self.pixel_labels = [
            self.canvas.create_text((col + 0.5) * CELL, (row + 0.5) * CELL,
                                    font=("Consolas", 9, "bold"), text="—", fill=MUTED,
                                    tags=("matrix-value",))
            for row in range(rows) for col in range(COLS)
        ]

    def label(self, text, size, foreground, pady=0):
        label = tk.Label(self.root, text=text, bg=BACKGROUND, fg=foreground, font=("Segoe UI", size))
        label.pack(anchor="w", padx=18, pady=pady)
        return label

    def update(self, snapshot):
        state, samples, errors, sensor, ambient, object_c, pixels = snapshot
        counter = sensor, samples
        if counter != self.last_sample:
            self.last_seen = time.monotonic()
            self.last_sample = counter
        status = STATES[state]
        if state == 3 and time.monotonic() - self.last_seen > 2.5:
            status = "Sem amostras novas"
        self.status.configure(text=f"{status}  ·  {samples} amostras  ·  {errors} erros")

        if pixels:
            for cell, label, value in zip(self.cells, self.pixel_labels, pixels):
                fill = color(value, self.low, self.high)
                self.canvas.itemconfigure(cell, fill=fill)
                self.canvas.itemconfigure(label, text=f"{value:.1f}", fill=label_color(fill))
            model = self.model.get()
            self.details.configure(text=f"{model}  ·  Mín {min(pixels):.1f} °C  ·  Máx {max(pixels):.1f} °C  ·  {self.swd_rate}")
            return

        self.canvas.itemconfigure("matrix-cell", fill="#212b37")
        self.canvas.itemconfigure("matrix-value", text="—", fill=MUTED)
        if sensor == 0x5A and state == 3 and samples and math.isfinite(object_c):
            self.details.configure(text=f"MLX90614  ·  Objeto {object_c:.2f} °C  ·  Sensor {ambient:.1f} °C  ·  Grelha sem dados")
        else:
            self.details.configure(text=f"A aguardar dados da matriz · {self.swd_rate}")


def main():
    project = Path(__file__).resolve().parent
    default_elf = next(
        (path for path in (project / "Debug/TireTempAcq.elf", project / "Release/TireTempAcq.elf") if path.is_file()),
        project / "Debug/TireTempAcq.elf",
    )
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path, nargs="?", help="ELF correspondente ao firmware do MLX90641")
    parser.add_argument("--sensor", type=str.upper, choices=tuple(ROWS),
                        help="sensor selecionado ao abrir a janela")
    parser.add_argument("--openocd", default="openocd", help="caminho do openocd.exe se estiver fora do PATH")
    parser.add_argument("--cube-programmer", type=Path, help="caminho do STM32_Programmer_CLI.exe, para o MLX90620")
    parser.add_argument("--swd-khz", type=int, default=4000, help="frequência SWD em kHz (por omissão 4000)")
    parser.add_argument("--range", metavar=("MIN", "MAX"), type=float, nargs=2, default=(15, 40),
                        help="limites da escala fixa em °C (por omissão 15 a 40)")
    args = parser.parse_args()
    model = args.sensor or ("MLX90641" if args.elf else "MLX90620")
    args.elf = args.elf or default_elf
    if not all(map(math.isfinite, args.range)) or args.range[0] >= args.range[1]:
        parser.error("--range precisa de dois limites finitos e crescentes.")
    if args.swd_khz <= 0:
        parser.error("--swd-khz precisa de uma frequência maior que zero.")

    try:
        root = tk.Tk()
        viewer = ThermalViewer(root, args.range, model)
        updates = deque(maxlen=1)
        stop = threading.Event()
        worker = None

        def select_sensor(_event):
            stop.set()
            viewer.set_layout(viewer.model.get())

        viewer.selector.bind("<<ComboboxSelected>>", select_sensor)

        def display():
            nonlocal worker, stop
            if worker is None or (stop.is_set() and not worker.is_alive()):
                updates.clear()
                stop = threading.Event()
                worker = threading.Thread(target=run_sensor,
                                          args=(args, project, viewer.model.get(), updates, stop))
                worker.start()
            if updates and not stop.is_set():
                snapshot, error = updates.popleft()
                if error:
                    viewer.status.configure(text=error)
                else:
                    viewer.update(snapshot)
            root.after(50, display)

        try:
            display()
            root.mainloop()
        finally:
            stop.set()
            if worker is not None:
                worker.join()
    except (OSError, ValueError, subprocess.SubprocessError, tk.TclError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
