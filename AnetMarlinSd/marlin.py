"""Numbered Marlin serial writes to the printer's FAT microSD card."""

from functools import reduce
from operator import xor
from pathlib import PurePath
import re
from secrets import token_hex
from struct import pack
from time import monotonic

from . import heatshrink

MAX_COMMAND_BYTES = 95  # This Anet build has MAX_CMD_SIZE=96 including NUL.
ACK = re.compile(r"^ok(?:\s|$)", re.IGNORECASE)
ERROR = re.compile(
    r"^(?:echo:\s*)?(?:error(?::|\s)|resend:|!!|open failed|"
    r"no (?:media|sd card)|cannot open subdir|sd init fail|unknown command|printer halted)",
    re.IGNORECASE,
)
SD_ENTRY = re.compile(r"^([A-Z0-9_~!#$%&'()@^{}-]{1,8}\.[A-Z0-9]{1,3})\s+(\d+)(?:\s|$)", re.IGNORECASE)
COMMAND = re.compile(rb"^(?:[GMT]\d+(?:\.\d+)?)(?![\d.])", re.IGNORECASE)
RESERVED = re.compile(rb"^M28(?!\d)|M110|M29(?!\d)")
MOVE = re.compile(rb"^G[0-3](?![\d.])")
HEATER = re.compile(rb"^M(104|109|140|190)(?![\d.])")
HEATER_TARGET = re.compile(r"\b([TB])\d*:\s*-?[\d.]+\s*/\s*(-?[\d.]+)")
NOZZLE_STANDBY = 170  # °C: warm enough to save most heating time, too cool for PLA to ooze.


class MarlinError(RuntimeError):
    pass


def prepare_gcode(gcode):
    """Prepare an immutable serial-safe copy of the exact sliced job."""
    commands = []
    for line_number, raw in enumerate(gcode.splitlines(), 1):
        command = raw.partition(";")[0].strip()
        if not command:
            continue
        try:
            wire = command.encode("ascii")
        except UnicodeEncodeError as error:
            raise MarlinError(f"В строке {line_number} G-code есть символы вне ASCII.") from error
        if (
            not COMMAND.match(wire)
            or RESERVED.search(wire.upper())
            or any(byte < 32 or byte == 127 for byte in wire)
            or b"*" in wire
            or b"\\" in wire
        ):
            raise MarlinError(f"Строка {line_number} G-code несовместима с записью по USB.")
        numbered(len(commands) + 1, wire)
        commands.append(wire)
    if not commands:
        raise MarlinError("В нарезке нет команд G-code.")
    return tuple(commands)


def preheat_targets(commands):
    """Return (nozzle, bed) from the start block before the first move, or None."""
    nozzle = bed = None
    for command in commands:
        upper = command.upper()
        if MOVE.match(upper):
            break
        match = HEATER.match(upper)
        if not match:
            continue
        params = {token[:1]: token[1:] for token in upper.split()[1:]}
        if params.get(b"T", b"0") not in (b"0", b""):
            continue
        try:
            value = float(params.get(b"S") or params.get(b"R") or b"0")
        except ValueError:
            continue
        if value <= 0:
            continue
        if match[1] in (b"104", b"109"):
            nozzle = nozzle or min(value, NOZZLE_STANDBY)
        else:
            bed = bed or value
    return (nozzle, bed) if nozzle or bed else None


def numbered(index, command):
    body = f"N{index} ".encode("ascii") + command
    frame = body + b"*" + str(reduce(xor, body, 0)).encode("ascii")
    if len(frame) > MAX_COMMAND_BYTES:
        raise MarlinError(f"Команда {index} длиннее буфера Anet E12 ({MAX_COMMAND_BYTES} байт с номером и контрольной суммой).")
    return frame


def unique_name(job_name, used_names):
    stem = PurePath(job_name).stem.upper()
    if stem.startswith(("AE12_", "AE12-")):
        stem = stem[5:]
    prefix = re.sub(r"[^A-Z0-9]", "", stem)[:4] or "CURA"
    for _ in range(64):
        filename = f"{prefix}{token_hex(2).upper()}.GCO"
        if filename not in used_names:
            return filename
    raise MarlinError("Не удалось подобрать свободное имя файла на microSD.")



BINARY_CAPABILITY = "cap:binary_file_transfer:1"
BINARY_SYNC = re.compile(r"^ss(\d+),(\d+),0\.1\.\d+$")
BINARY_ACK = re.compile(r"^(ok|rs|fe)(\d+)$")
HEATSHRINK = re.compile(r":compression:heatshrink,(\d+),(\d+)$")


def fletcher16(data):
    low = high = 0
    for byte in data:
        low = (low + byte) % 255
        high = (high + low) % 255
    return (high << 8) | low


def binary_frame(sequence, protocol, packet_type, payload=b""):
    header = pack("<BBH", sequence, (protocol << 4) | packet_type, len(payload))
    content = header + pack("<H", fletcher16(header))
    if payload:
        content += payload
        content += pack("<H", fletcher16(content))
    return b"\xAD\xB5" + content


class BinaryTransfer:
    def __init__(self, stream):
        self._stream = stream
        self.sequence = 0
        self.block_size = 0
        self._pending = bytearray()

    def _write(self, frame):
        if self._stream.write(frame) != len(frame):
            raise MarlinError("USB-порт принял только часть двоичного пакета.")

    def _readline(self, deadline):
        while monotonic() < deadline:
            response = self._stream.readline()
            if response:
                self._pending.extend(response)
                if response.endswith(b"\n"):
                    line = self._pending.decode("ascii", "replace").strip()
                    self._pending.clear()
                    if line.lower() == "start" or line.lower().startswith("echo:marlin"):
                        raise MarlinError("Принтер перезапустился при двоичной передаче.")
                    return line
        raise TimeoutError("Marlin не подтвердил двоичный пакет.")

    def synchronize(self):
        self._write(binary_frame(0, 0, 1))
        deadline = monotonic() + 5
        while True:
            match = BINARY_SYNC.match(self._readline(deadline))
            if match:
                self.sequence, advertised_size = (int(value) for value in match.groups())
                if self.sequence < 256 and advertised_size >= 15:
                    self.block_size = min(advertised_size, 96)
                    return
                raise MarlinError("Некорректный размер или номер пакета Marlin.")

    def packet(self, protocol, packet_type, payload=b"", *, response=None, cleanup=False):
        frame = binary_frame(self.sequence, protocol, packet_type, payload)
        for _ in range(3):
            self._write(frame)
            deadline = monotonic() + 5
            failure = None
            while True:
                line = self._readline(deadline)
                if line.startswith(("PFT:fail", "PFT:busy", "PFT:ioerror", "PFT:invalid", "PTF:invalid")):
                    failure = line
                match = BINARY_ACK.match(line)
                if not match:
                    continue
                tag, sequence = match[1], int(match[2])
                if tag == "fe":
                    raise MarlinError(f"Двоичный протокол Marlin сообщил об ошибке {line}.")
                if sequence != self.sequence:
                    raise MarlinError(f"Двоичный ответ Marlin не совпал с номером пакета ({line}).")
                if tag == "rs":
                    break
                self.sequence = (self.sequence + 1) % 256
                if failure and not cleanup:
                    raise MarlinError(f"Marlin отклонил двоичную запись: {failure}.")
                if response:
                    while True:
                        line = self._readline(deadline)
                        if line.startswith(response):
                            return line
                        if line.startswith(("PFT:", "PTF:")) and not cleanup:
                            raise MarlinError(f"Marlin отклонил двоичную запись: {line}.")
                return None
        raise MarlinError("Marlin не принял двоичный пакет после трёх попыток.")


class MarlinConnection:
    def __init__(self, stream):
        self._stream = stream
        self._binary_supported = False
        self.start_sent = False
        self.sent_bytes = 0

    def request(self, command, timeout=8):
        wire = command + b"\n"
        if self._stream.write(wire) != len(wire):
            raise MarlinError("USB-порт принял только часть команды.")
        replies = []
        deadline = monotonic() + timeout
        pending = bytearray()
        while monotonic() < deadline:
            response = self._stream.readline()
            if not response:
                continue
            pending.extend(response)
            if not response.endswith(b"\n"):
                continue
            line = pending.decode("ascii", "replace").strip()
            pending.clear()
            if ERROR.search(line):
                raise MarlinError(line)
            if ACK.match(line):
                if line[2:].strip():  # M105 reports temperatures on its ok line.
                    replies.append(line[2:].strip())
                return replies
            if line:
                replies.append(line)
        label = command.split(b" ", 1)[0].decode("ascii")
        raise TimeoutError(f"Принтер не подтвердил команду {label}.")

    def identify_idle_printer(self):
        information = self.request(b"M115")
        if not any(line.startswith("FIRMWARE_NAME:") and "marlin" in line.lower() for line in information):
            raise MarlinError("Выбранный порт не ответил как принтер с Marlin.")
        status = self.request(b"M27")
        if not any("not sd printing" in line.lower() for line in status):
            raise MarlinError("Обнаружена активная или приостановленная печать с microSD.")
        self._binary_supported = any(line.strip().lower() == BINARY_CAPABILITY for line in information)
        return information

    def preheat(self, nozzle, bed):
        """Set heater targets without waiting. The job's start G-code waits for them."""
        if bed:
            self.request(f"M140 S{bed:g}".encode("ascii"))
        if nozzle:
            self.request(f"M104 S{nozzle:g}".encode("ascii"))

    def cool_down(self):
        """Turn both heaters off. True only when M105 reports zero targets."""
        try:
            self._stream.reset_input_buffer()
            self.request(b"M104 S0", timeout=3)
            self.request(b"M140 S0", timeout=3)
            targets = HEATER_TARGET.findall(" ".join(self.request(b"M105", timeout=3)))
        except (MarlinError, OSError):
            return False
        return {"T", "B"} <= {name for name, _ in targets} and all(float(value) == 0 for _, value in targets)

    def list_files(self):
        lines = self.request(b"M20", timeout=30)
        if not {"Begin file list", "End file list"}.issubset(lines):
            raise MarlinError("Принтер не вернул полный список файлов microSD.")
        entries = (SD_ENTRY.match(line) for line in lines)
        return {match[1].upper(): int(match[2]) for match in entries if match}

    def upload(self, commands, job_name, report_progress, cancelled):
        filename = unique_name(job_name, self.list_files())
        expected_size = sum(len(command) + 2 for command in commands)
        if self._binary_supported:
            self._upload_binary(filename, commands, report_progress, cancelled)
        else:
            self._upload_text(filename, commands, report_progress, cancelled)
            self.sent_bytes = expected_size
        size_on_card = self.list_files().get(filename)
        if size_on_card != expected_size:
            raise MarlinError(f"Размер {filename} на microSD не совпал ({size_on_card} вместо {expected_size} байт). Не запускайте этот файл.")
        return filename, expected_size

    def _upload_text(self, filename, commands, report_progress, cancelled):
        self.request(b"M110 N0")
        frame = filename.encode("ascii")
        write_attempted = False
        write_finished = False
        try:
            if cancelled():
                raise MarlinError("Запись отменена.")
            write_attempted = True
            response = self.request(b"M28 /" + frame)
            if not any(
                line.removeprefix("echo:").strip().upper() == f"WRITING TO FILE: {filename}"
                for line in response
            ):
                raise MarlinError("Marlin не подтвердил открытие файла на запись.")
            last_percent = 0
            for index, command in enumerate(commands, 1):
                if cancelled():
                    raise MarlinError("Запись отменена.")
                self.request(numbered(index, command))
                percent = index * 100 // len(commands)
                if percent > last_percent:
                    report_progress(percent)
                    last_percent = percent
            response = self.request(b"M29")
            write_finished = True
            if not any("done saving file" in line.lower() for line in response):
                raise MarlinError("Marlin не подтвердил завершение записи.")
        except Exception as error:
            if not write_attempted:
                raise
            if not write_finished:
                try:
                    self._stream.reset_input_buffer()
                    self.request(b"M29", timeout=3)
                except (MarlinError, OSError):
                    pass
            raise MarlinError(f"{error}\nЗапись {filename} не подтверждена. Не запускайте этот файл.") from error

    def _upload_binary(self, filename, commands, report_progress, cancelled):
        transfer = BinaryTransfer(self._stream)
        owns_file = False
        entered = False
        try:
            if cancelled():
                raise MarlinError("Запись отменена.")
            response = self.request(b"M28 B1")
            if not any("switching to binary protocol" in line.lower() for line in response):
                raise MarlinError("Marlin не подтвердил переход в двоичный режим.")
            entered = True
            transfer.synchronize()
            version = transfer.packet(1, 0, response="PFT:version:0.1.")
            data = b"\r\n".join(commands) + b"\r\n"
            compression = HEATSHRINK.search(version)
            if compression:
                window_bits, lookahead_bits = int(compression[1]), int(compression[2])
                try:
                    packed = heatshrink.encode(data, window_bits, lookahead_bits)
                except ValueError:
                    packed = data
                # The printer stores what it decodes, so check the stream before sending it.
                if len(packed) < len(data) and heatshrink.decode(packed, window_bits, lookahead_bits) == data:
                    data = packed
                else:
                    compression = None
            target = (b"\0\1/" if compression else b"\0\0/") + filename.encode("ascii") + b"\0"
            transfer.packet(1, 1, target, response="PFT:success")
            owns_file = True
            self.sent_bytes = len(data)
            last_percent = 0
            for offset in range(0, len(data), transfer.block_size):
                if cancelled():
                    raise MarlinError("Запись отменена.")
                end = min(offset + transfer.block_size, len(data))
                transfer.packet(1, 3, data[offset:end])
                percent = end * 100 // len(data)
                if percent > last_percent:
                    report_progress(percent)
                    last_percent = percent
            transfer.packet(1, 2, response="PFT:success")
            owns_file = False
        except Exception as error:
            if entered:
                try:
                    transfer.synchronize()
                    if owns_file:
                        transfer.packet(1, 4, response="PFT:success", cleanup=True)
                    transfer.packet(0, 2, cleanup=True)
                except (MarlinError, OSError):
                    pass
            raise MarlinError(f"{error}\nДвоичная запись {filename} не подтверждена. Не запускайте этот файл.") from error
        transfer.packet(0, 2)
        self.request(b"M21", timeout=15)

    def start_file(self, filename, expected_size, cancelled):
        response = self.request(b"M23 /" + filename.encode("ascii"))
        opened = re.compile(rf"^File opened:\s*{re.escape(filename)}\s+Size:\s*{expected_size}$", re.IGNORECASE)
        if not any(opened.match(line) for line in response) or not any("file selected" in line.lower() for line in response):
            raise MarlinError(f"Файл {filename} сохранён. Принтер не подтвердил его выбор для печати.")
        if cancelled():
            raise MarlinError(f"Файл {filename} сохранён. Запуск отменён.")
        # An ambiguous M24 response is never retried. The printer may have started.
        self.start_sent = True
        try:
            self.request(b"M24")
        except (MarlinError, OSError) as error:
            raise MarlinError(f"Статус запуска {filename} неизвестен. Проверьте экран принтера. {error}") from error
