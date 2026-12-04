"""Cura output destinations for the onboard microSD on an Anet E12."""

from html import escape
from io import StringIO
from threading import Event, Thread
from time import sleep

from PyQt6.QtWidgets import QInputDialog, QMessageBox
from serial import Serial
from serial.tools import list_ports

from UM.Backend.Backend import BackendState
from UM.Logger import Logger
from UM.Mesh.MeshWriter import MeshWriter
from UM.Message import Message
from UM.OutputDevice.OutputDevice import OutputDevice
from UM.OutputDevice.OutputDevicePlugin import OutputDevicePlugin

from .marlin import MarlinConnection, MarlinError, prepare_gcode


TITLE = "Anet E12 · microSD"
PRINTER_DEFINITION = "anet3d_e12"
PRINTER_USB_ID = (0x1A86, 0x7523)
BAUD_RATE = 115200


class SdOutputDevice(OutputDevice):
    def __init__(self, plugin, start_print):
        suffix = "start" if start_print else "save"
        super().__init__(f"AnetMarlinSd_{suffix}")
        self._plugin = plugin
        self._start_print = start_print
        label = "На microSD и печать" if start_print else "На microSD принтера"
        self.setName(label)
        self.setShortDescription(label)
        self.setDescription(label + " · Anet E12")
        self.setIconName("print" if start_print else "save_sd")
        self.setPriority(-2 if start_print else -1)

    def requestWrite(self, nodes, file_name=None, limit_mimetypes=False, file_handler=None, **kwargs):
        self._plugin.request(self, nodes, file_name, self._start_print)


class AnetMarlinSdPlugin(OutputDevicePlugin):
    def __init__(self, app):
        super().__init__()
        self._app = app
        self._devices = (SdOutputDevice(self, False), SdOutputDevice(self, True))
        self._registered = False
        self._busy = False
        self._cancel = Event()
        self._progress = None

    def start(self):
        self._cancel.clear()
        self._app.globalContainerStackChanged.connect(self._sync_devices)
        self._sync_devices()

    def stop(self):
        self._cancel.set()
        self._app.globalContainerStackChanged.disconnect(self._sync_devices)
        self._unregister_devices()

    def _sync_devices(self):
        stack = self._app.getGlobalContainerStack()
        if stack is None or stack.definition.getId() != PRINTER_DEFINITION:
            self._unregister_devices()
        elif not self._registered:
            for device in self._devices:
                self.getOutputDeviceManager().addOutputDevice(device)
            self._registered = True

    def _unregister_devices(self):
        if self._registered:
            for device in self._devices:
                self.getOutputDeviceManager().removeOutputDevice(device.getId())
            self._registered = False

    def request(self, device, nodes, file_name, start_print):
        if self._busy:
            self._notice("Передача на microSD уже выполняется.", Message.MessageType.WARNING)
            return
        try:
            self._ensure_slice()
            port = self._choose_port()
        except (MarlinError, OSError) as error:
            self._notice(str(error), Message.MessageType.ERROR)
            return
        if port is None:
            return
        job_name = file_name or self._app.getPrintInformation().jobName or "CURA"
        if start_print:
            question = ("Убедитесь, что принтер свободен, стол подготовлен и рядом никого "
                        "нет в зоне движения. Открытие USB-порта может перезапустить контроллер. "
                        "Начать печать сразу после проверки записи на microSD?")
            approve = "Записать и запустить"
        else:
            question = ("Убедитесь, что сейчас печать не идёт. Открытие USB-порта может "
                        "перезапустить контроллер. Записать файл на microSD?")
            approve = "Записать"
        dialog = QMessageBox()
        dialog.setWindowTitle(TITLE)
        dialog.setIcon(QMessageBox.Icon.Question)
        dialog.setText(question)
        dialog.setInformativeText(f"USB: {port} · 115200")
        confirm = dialog.addButton(approve, QMessageBox.ButtonRole.AcceptRole)
        dismiss = dialog.addButton(QMessageBox.StandardButton.Cancel)
        dialog.setDefaultButton(dismiss)
        dialog.exec()
        if dialog.clickedButton() != confirm:
            return

        self._busy = True
        self._cancel.clear()
        try:
            device.writeStarted.emit(device)
            # Cura's standard writeStarted signal runs configured post-processors first.
            commands = self._capture_slice(nodes)
            self._progress = Message(
                "Запись G-code на microSD принтера…", title=TITLE, progress=0,
                lifetime=0, dismissable=False, use_inactivity_timer=False,
            )
            self._progress.show()
            Thread(
                target=self._transfer, args=(device, port, job_name, commands, start_print),
                name="AnetMarlinSd", daemon=True,
            ).start()
        except Exception as error:
            self._finish(device, None, error)

    def _ensure_slice(self):
        backend = self._app.getBackend()
        scene = self._app.getController().getScene()
        plate = self._app.getMultiBuildPlateModel().activeBuildPlate
        if backend._backend_state != BackendState.Done or not getattr(scene, "gcode_dict", {}).get(plate):
            raise MarlinError("Сначала завершите нарезку текущего стола в Cura.")

    def _capture_slice(self, nodes):
        self._ensure_slice()
        writer = self._app.getMeshFileHandler().getWriterByMimeType("text/x-gcode")
        if writer is None:
            raise MarlinError("Модуль экспорта G-code Cura недоступен.")
        stream = StringIO()
        if not writer.write(stream, nodes, MeshWriter.OutputMode.TextMode):
            raise MarlinError("Cura не смогла экспортировать G-code.")
        return prepare_gcode(stream.getvalue())

    @staticmethod
    def _choose_port():
        devices = list_ports.comports()
        ports = sorted(entry.device for entry in devices
                       if (entry.vid, entry.pid) == PRINTER_USB_ID)
        if len(ports) == 1:
            return ports[0]
        if not ports:
            # Cura 5.14 bundles pySerial 3.4, which may omit USB IDs on macOS.
            fallback = [entry.device for entry in devices if entry.vid is None and
                        entry.device.startswith("/dev/cu.usbserial-")]
            if "/dev/cu.usbserial-21140" in fallback:
                return "/dev/cu.usbserial-21140"
            ports = sorted(fallback)
        if not ports:
            raise MarlinError("USB-адаптер принтера не найден. Проверьте кабель и питание.")
        port, approved = QInputDialog.getItem(None, TITLE, "USB-порт вашего Anet E12", ports, editable=False)
        return port if approved else None

    def _transfer(self, device, port, job_name, commands, start_print):
        try:
            # Open only on explicit action. Deassert modem lines before opening
            # to minimize resets on macOS and Arduino-style boards.
            serial_port = Serial(baudrate=BAUD_RATE, timeout=0.25, write_timeout=3, exclusive=True)
            serial_port.port = port
            serial_port.dtr = False
            serial_port.rts = False
            with serial_port:
                sleep(3)
                serial_port.reset_input_buffer()
                connection = MarlinConnection(serial_port)
                try:
                    connection.identify_idle_printer()
                except TimeoutError:
                    serial_port.reset_input_buffer()
                    connection.identify_idle_printer()
                filename, size = connection.upload(
                    commands, job_name,
                    lambda percent: self._app.callLater(self._update_progress, device, percent),
                    self._cancel.is_set,
                )
                started = start_print and not self._cancel.is_set()
                if started:
                    connection.start_file(filename, size, self._cancel.is_set)
            self._app.callLater(self._finish, device, (filename, size, started), None)
        except Exception as error:
            self._app.callLater(self._finish, device, None, error)

    def _update_progress(self, device, percent):
        if self._progress is not None:
            self._progress.setProgress(percent)
            device.writeProgress.emit(device, percent)

    def _finish(self, device, result, error):
        self._busy = False
        if self._progress is not None:
            self._progress.hide()
            self._progress = None
        device.writeFinished.emit(device)
        if error is not None:
            Logger.log("w", "Anet microSD: %s", str(error))
            device.writeError.emit(device)
            self._notice(str(error), Message.MessageType.ERROR)
        else:
            filename, size, started = result
            detail = "Принтер принял команду запуска с карты." if started else "Файл доступен в меню печати принтера."
            device.writeSuccess.emit(device)
            self._notice(f"{filename} записан и проверен ({size} байт).\n{detail}", Message.MessageType.POSITIVE)

    @staticmethod
    def _notice(message, kind):
        Message(escape(message), title=TITLE, lifetime=30, message_type=kind).show()
