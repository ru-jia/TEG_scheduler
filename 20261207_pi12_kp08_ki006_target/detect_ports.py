"""Resolve the fan controller and temperature sensor USB serial ports."""

import sys
from pathlib import Path

from serial.tools import list_ports


def resolve_port(ports, override, board, vid, pid, known_serial):
    if override:
        if Path(override).exists():
            return override
        raise ValueError(f"{board} serial port {override} is unavailable.")

    matches = [port for port in ports if (port.vid, port.pid) == (vid, pid)]
    if len(matches) == 1:
        return matches[0].device
    if matches:
        known = [port for port in matches if port.serial_number == known_serial]
        if len(known) == 1:
            return known[0].device
        paths = ", ".join(port.device for port in matches)
        raise ValueError(f"Multiple {board} ports found ({paths}). Pass the port explicitly.")
    raise ValueError(f"{board} USB serial port not found. Reconnect its USB data cable and retry.")


def main(esp_override, nrf_override):
    ports = list_ports.comports()
    try:
        esp = resolve_port(ports, esp_override, "ESP32 controller", 0x303A, 0x1001, "44:B1:76:5F:BE:E8")
        nrf = resolve_port(ports, nrf_override, "nRF52840 sensor", 0x2FE3, 0x0004, "0CC4B82FAC9F9F19")
        if esp == nrf:
            raise ValueError("The ESP32 and nRF52840 must use different serial ports.")
    except ValueError as error:
        print(error, file=sys.stderr)
        return 1
    print(esp, nrf, sep="\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
