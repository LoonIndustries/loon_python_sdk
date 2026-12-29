"""Installing firmware on the arm. Use Loon5Arm.update_firmware()."""

import http.client
import json
import zipfile
import zlib
from typing import Callable, Dict, Tuple
from urllib.parse import urlsplit

UPLOAD_CHUNK = 4096
UPLOAD_TIMEOUT_S = 20.0  # without any progress
USB_BAUD = 460800
NEEDS_USB = "needs one update over USB first"  # as the firmware words it


class FirmwareUpdateError(RuntimeError):
    """The firmware was not updated, or not that we know of; str() says why."""


class UsbUpdateNeeded(FirmwareUpdateError):
    """This arm has firmware from before 1.0.0, which can't be updated over
    WiFi. After one update over USB, it can."""


class ReconnectError(FirmwareUpdateError):
    """The firmware was installed, but the arm didn't come back on this
    connection. Over WiFi, the computer may have joined another network: rejoin
    the arm's, then start() again and check get_firmware_version()."""


class FirmwarePackage:
    """A firmware release: loon-firmware-<version>.zip."""

    def __init__(self, path):
        """Raises ValueError if the file isn't a complete firmware package."""
        self.files: Dict[str, Tuple[int, bytes]] = {}  # name -> (flash address, content)
        try:
            with zipfile.ZipFile(path) as package:
                manifest = json.loads(package.read("manifest.json"))
                self.version: str = manifest["version"]
                for name, address in manifest["flash"].items():
                    self.files[name] = (address, package.read(name))
            self.firmware = self.files["firmware.bin"][1]
        except (zipfile.BadZipFile, zlib.error, KeyError, ValueError) as e:
            raise ValueError(f"{path} is not a firmware package: {e}") from e


def install_over_wifi(ws_url: str, package: FirmwarePackage, on_progress: Callable[[float], None]) -> None:
    """Returns once the arm has checked the firmware and is about to restart."""
    url = urlsplit(ws_url)

    def request(method, send_body=None):
        conn = http.client.HTTPConnection(url.hostname, url.port or 80, timeout=UPLOAD_TIMEOUT_S)
        try:
            conn.putrequest(method, "/update")
            if send_body is not None:
                conn.putheader("Content-Type", "application/octet-stream")
                conn.putheader("Content-Length", str(len(package.firmware)))
            conn.endheaders()
            if send_body is not None:
                send_body(conn)
            response = conn.getresponse()
            return response.status, response.read().decode(errors="replace")
        finally:
            conn.close()

    def upload(conn):
        total = len(package.firmware)
        for start in range(0, total, UPLOAD_CHUNK):
            conn.send(package.firmware[start:start + UPLOAD_CHUNK])
            on_progress(min(1.0, (start + UPLOAD_CHUNK) / total))

    try:
        # Ask first: the arm only answers an upload once all of it has arrived.
        status, text = request("GET")
        if status == 404 or text == NEEDS_USB:
            raise UsbUpdateNeeded(f"the arm {NEEDS_USB}")
        if status == 200:
            status, text = request("POST", upload)
    except (OSError, http.client.HTTPException) as e:
        raise FirmwareUpdateError(f"lost the connection during the update: {e}") from e
    if status != 200:
        raise FirmwareUpdateError(f"the arm refused the update: {text}")


def install_over_usb(port: str, package: FirmwarePackage, on_progress: Callable[[float], None]) -> None:
    """Flashes everything but the arm's settings, and restarts it. The port must
    be closed. Also works on an arm whose firmware doesn't start."""
    try:
        import esptool
        from esptool.logger import log
        from serial import SerialException
    except ImportError as e:
        raise ImportError(
            "esptool 5 is required to update over USB. Run: pip install 'loon-python-sdk[usb-update]'"
        ) from e

    total = sum(len(zlib.compress(content, 9)) for _, content in package.files.values())
    sent = 0

    log.set_verbosity("silent")
    try:
        with esptool.detect_chip(port) as rom:
            if rom.CHIP_NAME != "ESP32":
                raise FirmwareUpdateError(f"the device on {port} is not a Loon arm ({rom.CHIP_NAME})")
            esp = esptool.run_stub(rom)
            esp.change_baud(USB_BAUD)
            esptool.attach_flash(esp)

            send_block = esp.flash_defl_block

            def send_and_count(data, *args, **kwargs):
                nonlocal sent
                send_block(data, *args, **kwargs)
                sent += len(data)
                on_progress(min(1.0, sent / total))

            esp.flash_defl_block = send_and_count
            esptool.write_flash(esp, list(package.files.values()))  # also verifies it
            esptool.reset_chip(esp, "hard-reset")
    except (esptool.FatalError, SerialException, OSError) as e:
        raise FirmwareUpdateError(f"updating over USB failed: {e}") from e
    finally:
        log.set_verbosity("auto")
