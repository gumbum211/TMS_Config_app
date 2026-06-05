import time

try:
    import serial
    import serial.tools.list_ports
    SERIAL_TOOLS_AVAILABLE = True
except ImportError:
    SERIAL_TOOLS_AVAILABLE = False

from PySide6.QtCore import QObject, Signal, Slot, QTimer, QMutex, QMutexLocker

from packet_builder import *
from packet_parser import *

__all__ = ["ModbusMasterWorker"]

state_store = None
save_app_state = lambda: None

LIVE_PACKET_HEADER = 0xCC
LIVE_PACKET_RESPONSE_LENGTHS = {
    0x04: 19,  # CC 04 <card> <16 bytes>
    0x03: 5,   # CC 03 <card> <2 bytes>
    0x02: 5,   # CC 02 <card> <2 bytes>
    0x05: 10,  # CC 05 <card> DD MM YH YL HH MM SS
}
LIVE_POLL_GAP_S = 0.1
LIVE_AI_IDLE_VALUES = [0.0] * 8


class ModbusMasterWorker(QObject):
    """
    Real serial-port worker.  All public send_* slots are safe to call from
    the GUI thread — they acquire a mutex before writing so concurrent calls
    cannot interleave bytes on the wire.
    """
    log_signal          = Signal(str)
    connection_complete = Signal(bool)
    device_error        = Signal(str)         # unexpected disconnect / fatal TX error
    ip_read_success     = Signal(list)
    modbus_read_result  = Signal(dict)
    data_refreshed      = Signal()
    di_read_result      = Signal(int, dict)   # (card_id, parsed_dict)
    ai_read_result      = Signal(int, dict)   # (card_id, parsed_dict)
    do_mapping_read_result = Signal(int, int, object)   # (card, channel, mapping_state)
    do_mapping_clear_card_success = Signal(int)
    do_mapping_clear_card_error = Signal(int, str)
    read_error          = Signal(str)         # human-readable error
    write_success       = Signal(str)         # human-readable success message
    avr_read_result     = Signal(dict)
    live_ai_result      = Signal(int, object)
    live_di_result      = Signal(int, object)
    live_do_result      = Signal(int, object)
    live_poll_complete  = Signal(int)
    rtc_read_result     = Signal(dict)   # {card, day, month, year, hour, minute, second}

    def __init__(self):
        super().__init__()
        self._port     = None          # serial.Serial or None  (real device)
        self._wlock    = QMutex()      # guards write calls
        self._live_rx_buffer = bytearray()

    # ── Connection management ─────────────────────────────────────────────

    def is_connected(self) -> bool:
        return (SERIAL_TOOLS_AVAILABLE
                and self._port is not None
                and self._port.is_open)

    @Slot(str, int, str, int, int)
    def connect_port(self, port_name: str, baud: int,
                     parity: str = "N", data_bits: int = 8, stop_bits: int = 1):
        """Open the serial port.  Emits connection_complete(True/False)."""
        if not SERIAL_TOOLS_AVAILABLE:
            self.log_signal.emit("❌ pyserial not installed — cannot connect")
            self.connection_complete.emit(False)
            return
        try:
            if self._port and self._port.is_open:
                self._port.close()

            parity_map = {"N": serial.PARITY_NONE,
                          "E": serial.PARITY_EVEN,
                          "O": serial.PARITY_ODD}
            stop_map   = {1: serial.STOPBITS_ONE, 2: serial.STOPBITS_TWO}
            data_map   = {7: serial.SEVENBITS, 8: serial.EIGHTBITS}

            self._port = serial.Serial(
                port      = port_name,
                baudrate  = baud,
                bytesize  = data_map.get(data_bits, serial.EIGHTBITS),
                parity    = parity_map.get(parity, serial.PARITY_NONE),
                stopbits  = stop_map.get(stop_bits, serial.STOPBITS_ONE),
                timeout   = 1.0,
                write_timeout = 2.0,
            )
            self._live_rx_buffer.clear()
            self.log_signal.emit(
                f"✅ Connected to {port_name} @ {baud} baud  "
                f"({data_bits}{parity}{stop_bits})"
            )
            self.connection_complete.emit(True)
        except serial.SerialException as e:
            self.log_signal.emit(f"❌ Connection failed: {e}")
            self._port = None
            self.connection_complete.emit(False)
        except Exception as e:
            self.log_signal.emit(f"❌ Unexpected error opening port: {e}")
            self._port = None
            self.connection_complete.emit(False)

    @Slot()
    def disconnect_port(self):
        try:
            if self._port and self._port.is_open:
                self._port.close()
                self.log_signal.emit("🔌 Serial port closed")
        except Exception as e:
            self.log_signal.emit(f"⚠️ Disconnect error: {e}")
        finally:
            self._live_rx_buffer.clear()
            self._port = None

    # ── Internal write helper ─────────────────────────────────────────────

    def _write(self, packet: bytes, description: str) -> bool:
        """
        Thread-safe byte write. Logs TX hex and returns True on success.
        """
        if not self.is_connected():
            self.log_signal.emit(f"❌ [{description}] — port not open")
            return False

        hex_str = " ".join(f"{b:02X}" for b in packet)
        try:
            with QMutexLocker(self._wlock):
                self._port.write(packet)
                self._port.flush()
            self.log_signal.emit(f"[TX] - {hex_str}")
            return True
        except serial.SerialTimeoutException:
            self.log_signal.emit(f"❌ TX Timeout [{description}]")
            self.read_error.emit(f"TX Timeout — no response from device [{description}]")
            return False
        except serial.SerialException as e:
            self.log_signal.emit(f"❌ TX Error [{description}]: {e}")
            try:
                self._port.close()
            except Exception:
                pass
            self._port = None
            with QMutexLocker(state_store.lock):
                state_store.connection_status = "Disconnected"
            self.device_error.emit(
                f"Device communication lost during [{description}]:\n{e}\n\n"
                "The port has been closed. Please reconnect."
            )
            return False

    # ── Public send slots ─────────────────────────────────────────────────

    def _read_exact(self, expected_len: int, description: str, timeout_s: float | None = None) -> bytes:
        """
        Read until the full packet arrives or the timeout window expires.
        """
        if not self.is_connected():
            return b""

        base_timeout = getattr(self._port, "timeout", 1.0) or 1.0
        deadline = time.monotonic() + (timeout_s if timeout_s is not None else max(base_timeout * 2, 1.0))
        data = bytearray()
        try:
            with QMutexLocker(self._wlock):
                while len(data) < expected_len and time.monotonic() < deadline:
                    chunk = self._port.read(expected_len - len(data))
                    if chunk:
                        data.extend(chunk)
            return bytes(data)
        except Exception as e:
            self.log_signal.emit(f"Operation Failed: {description}: {e}")
            return bytes(data)

    def _read_ai_response(
        self,
        description: str,
        expected_len: int,
        expected_len_with_crc: int,
    ) -> bytes:
        raw = bytearray(self._read_exact(expected_len, description))

        remaining = expected_len_with_crc - len(raw)
        if remaining > 0 and len(raw) >= expected_len and self.is_connected():
            time.sleep(0.05)
            try:
                extra_available = int(getattr(self._port, "in_waiting", 0) or 0)
                if extra_available > 0:
                    with QMutexLocker(self._wlock):
                        chunk = self._port.read(min(extra_available, remaining))
                    if chunk:
                        raw.extend(chunk[:remaining])
            except Exception as e:
                self.log_signal.emit(f"[DEBUG] {description} trailing-byte read failed: {e}")

        return bytes(raw)

    def _perform_ai_read_step(
        self,
        *,
        card_id: int,
        command_label: str,
        packet: bytes,
        parser,
        expected_len: int,
        expected_len_with_crc: int,
    ) -> dict:
        description = f"AI Read {command_label} card={card_id}"
        self.log_signal.emit(f"[DEBUG] {command_label.upper()} TX: {' '.join(f'{b:02X}' for b in packet)}")
        if not self._write(packet, description):
            raise RuntimeError(f"could not send AI {command_label.lower()} read request")

        raw = self._read_ai_response(description, expected_len, expected_len_with_crc)
        hex_r = " ".join(f"{b:02X}" for b in raw) if raw else "(empty)"
        self.log_signal.emit(f"[RX] - {hex_r}")

        result = parser(bytes(raw))
        if result.get("card_id") != (card_id & 0xFF):
            raise ValueError(f"AI {command_label.lower()} response card mismatch: {hex_r}")

        self.log_signal.emit(f"[DEBUG] AI {command_label.upper()} PARSED card={card_id}: {result}")
        return result

    def _send_do_mapping_packet(self, packet: bytes, description: str):
        valid, error = _validate_do_mapping_write_packet(packet)
        if not valid:
            self.log_signal.emit(f"Operation Failed: {description} invalid packet ({error})")
            self.read_error.emit(f"Operation Failed: invalid DO mapping packet: {error}")
            return

        addr = packet[1]
        channel = packet[3]
        if not self._write(packet, description):
            self.read_error.emit("Operation Failed: could not send DO mapping write")
            return

        try:
            echo = self._read_exact(DO_MAPPING_WRITE_PACKET_LEN, f"{description} echo")
            hex_r = " ".join(f"{b:02X}" for b in echo) if echo else "(no echo)"
            self.log_signal.emit(f"[RX] - {hex_r}")

            if len(echo) != DO_MAPPING_WRITE_PACKET_LEN:
                self.log_signal.emit(
                    f"Operation Failed: DO Mapping Write echo length mismatch addr={addr}"
                )
                self.read_error.emit(
                    f"Operation Failed: DO mapping echo length mismatch: expected "
                    f"{DO_MAPPING_WRITE_PACKET_LEN}, got {len(echo)}"
                )
                return

            valid, error = _validate_do_mapping_write_packet(
                echo,
                expected_addr=addr,
                expected_channel=channel,
            )
            if not valid:
                self.log_signal.emit(
                    f"Operation Failed: DO Mapping Write echo invalid addr={addr} ch={channel} ({error})"
                )
                self.read_error.emit(f"Operation Failed: invalid DO mapping echo: {error}")
                return

            if echo != packet:
                self.log_signal.emit(
                    f"Operation Failed: DO Mapping Write echo mismatch addr={addr} ch={channel}"
                )
                self.read_error.emit("Operation Failed: DO mapping echo payload mismatch")
                return

            self.log_signal.emit(
                f"Operation Successful: DO Mapping Write addr={addr} ch={channel}"
            )
        except Exception as e:
            self.log_signal.emit(f"Operation Failed: DO Mapping Write: {e}")
            self.read_error.emit(f"Operation Failed: {e}")

    @Slot(bytes, str)
    def send_internal_config_packet(self, packet: bytes, description: str):
        if _looks_like_do_mapping_write_packet(packet):
            self._send_do_mapping_packet(packet, description)
            return
        self._write(packet, description)

    @Slot(int, int, int, int, int, int)
    def send_modbus_write(
        self,
        card: int,
        baud: int,
        slave_id: int,
        parity: int = 0,
        data_bits: int = 8,
        stop_bits: int = 1,
    ):
        packet = build_modbus_write_packet(card, baud, slave_id, parity, data_bits, stop_bits)
        if not self._write(packet, "MODBUS WRITE"):
            return

        echo = self._read_exact(len(packet), "MODBUS WRITE echo")
        hex_r = " ".join(f"{b:02X}" for b in echo) if echo else "(no echo)"
        self.log_signal.emit(f"[RX] - {hex_r}")
        if echo == packet:
            self.write_success.emit("Modbus config written successfully")
        else:
            self.log_signal.emit("Operation Failed: MODBUS WRITE echo mismatch")
            self.read_error.emit("Modbus write echo mismatch — device may not have accepted config")

    @Slot(int)
    def send_modbus_read(self, card: int):
        # Response: BB [card] 06 [baud] [slave_id]  — 5 bytes, no CRC
        packet = build_modbus_read_packet(card)
        if not self._write(packet, "MODBUS READ"):
            return

        resp = self._read_exact(5, "MODBUS READ")
        self.log_signal.emit(f"[RX] - {' '.join(f'{b:02X}' for b in resp)}")
        parsed = parse_modbus_response(resp)

        if parsed:
            self.modbus_read_result.emit(parsed)
        else:
            self.read_error.emit("Invalid Modbus read response")

    @Slot(int, int, str, int, int)
    def send_slave_config_packet(self, baud: int, slave_id: int,
                                 parity: str, data: int, stop: int):
        baud_codes = {
            9600: 0x00,
            19200: 0x01,
            38400: 0x02,
            57600: 0x03,
            115200: 0x04,
        }
        parity_codes = {"N": 0x00, "E": 0x01, "O": 0x02}
        parity_byte = parity_codes.get(parity.upper(), 0x00)
        self.log_signal.emit(
            f"Sending Slave Config: ID={slave_id}, {baud}bps, "
            f"Parity={parity}, {data}{parity}{stop}"
        )
        self.send_modbus_write(
            0x01,
            baud_codes.get(baud, int(baud) & 0xFF),
            slave_id,
            parity_byte,
            int(data) & 0xFF,
            int(stop) & 0xFF,
        )

    @Slot()
    def request_read_ip(self):
        # Request: AA 08 CRC_Hi CRC_Lo
        payload = bytes([0xAA, 0x08])
        crc     = crc16_modbus(payload)
        pkt     = payload + bytes(_pack16(crc))
        self.log_signal.emit("📤 Sending Read IP Request...")
        if self._write(pkt, "Read IP Request"):
            QTimer.singleShot(300, self._read_ip_response)

    def _read_ip_response(self):
        if not self.is_connected():
            return
        try:
            with QMutexLocker(self._wlock):
                data = self._port.read(8)   # AA 08 IP1 IP2 IP3 IP4 CRC_Hi CRC_Lo
            hex_r = " ".join(f"{b:02X}" for b in data) if data else "(empty)"
            self.log_signal.emit(f"[RX] - {hex_r}")
            if len(data) == 8 and data[0] == 0xAA and data[1] == 0x08:
                received_crc = (data[6] << 8) | data[7]
                calc_crc     = crc16_modbus(bytes(data[:6]))
                if received_crc != calc_crc:
                    self.log_signal.emit(
                        f"❌ IP Read: CRC mismatch  "
                        f"(got 0x{received_crc:04X}, expected 0x{calc_crc:04X})"
                    )
                    return
                ip = list(data[2:6])
                self.log_signal.emit(f"✅ IP Read: {'.'.join(map(str, ip))}")
                self.ip_read_success.emit(ip)
                with QMutexLocker(state_store.lock):
                    state_store.master_config["ip_address"] = ip
                save_app_state()
            else:
                hex_r = " ".join(f"{b:02X}" for b in data) if data else "(no data)"
                self.log_signal.emit(f"⚠️ IP Read: unexpected response — {hex_r}")
        except Exception as e:
            self.log_signal.emit(f"❌ IP Read error: {e}")

    @Slot(list)
    def send_ip_config_packet(self, ip_address: list):
        ip4     = list(ip_address)[:4]
        payload = bytes([0xAA, 0x08] + ip4)
        crc     = crc16_modbus(payload)
        pkt     = payload + bytes(_pack16(crc))
        self.log_signal.emit(f"Sending IP Config: {'.'.join(map(str, ip4))}")
        if self._write(pkt, "IP Config"):
            with QMutexLocker(state_store.lock):
                state_store.master_config["ip_address"] = ip4
            save_app_state()

    @Slot(int, dict)
    def send_avr_write(self, card: int, config: dict):
        # droop/r_comp/x_comp/deadband are already protocol-encoded bytes (0–255)
        # mode/ct_ratio/max_tap/voltage are direct integers
        packet = build_avr_write_packet(
            int(card) & 0xFF,
            int(config.get("mode", 0)) & 0xFF,
            int(config.get("droop", 100)) & 0xFF,
            int(config.get("r_comp", 100)) & 0xFF,
            int(config.get("x_comp", 100)) & 0xFF,
            int(config.get("ct_ratio", 100)),
            int(config.get("max_tap", 10)) & 0xFF,
            int(config.get("deadband", 100)) & 0xFF,
            int(config.get("voltage", 220)),
        )
        if not self._write(packet, f"AVR WRITE card=0x{int(card):02X}"):
            return
        echo = self._read_exact(len(packet), "AVR WRITE echo")
        self.log_signal.emit(f"[RX] - {' '.join(f'{b:02X}' for b in echo)}")
        self.write_success.emit("AVR config written successfully")

    @Slot(int)
    def send_avr_read(self, card: int):
        packet = build_avr_read_packet(card)
        if not self._write(packet, "AVR READ"):
            return

        resp = bytearray(self._read_exact(13, "AVR READ"))
        if self.is_connected():
            time.sleep(0.05)
            try:
                extra_available = int(getattr(self._port, "in_waiting", 0) or 0)
                if extra_available > 0:
                    with QMutexLocker(self._wlock):
                        chunk = self._port.read(min(extra_available, 2))
                    if chunk:
                        resp.extend(chunk)
            except Exception as e:
                self.log_signal.emit(f"[DEBUG] AVR READ trailing-byte read failed: {e}")

        self.log_signal.emit(f"[RX] - {' '.join(f'{b:02X}' for b in resp)}")
        parsed = parse_avr_response(bytes(resp))

        if parsed:
            self.avr_read_result.emit(parsed)
        else:
            self.read_error.emit("Invalid AVR response")
            
    @Slot(str)
    def send_iec_config_packet(self, ied_name: str):
        name_bytes = ied_name.encode("ascii", errors="replace")[:32]
        payload    = bytes([0xAA, 0x05]) + name_bytes
        crc        = crc16_modbus(payload)
        pkt        = payload + bytes(_pack16(crc))
        self._write(pkt, f"IEC 61850 — IED: {ied_name}")

    # ── DI read / write ───────────────────────────────────────────────────

    @Slot(int)
    def request_di_read(self, card_id: int):
        """Send BB read request; parse response and emit di_read_result."""
        pkt = build_di_read_packet(card_id)
        self.log_signal.emit(f"[DEBUG] DI READ TX: {pkt.hex(' ').upper()}")
        if not self._write(pkt, f"DI Read card={card_id}"):
            self.read_error.emit("Operation Failed: could not send DI read request")
            return
        try:
            raw = self._read_exact(37, f"DI Read card={card_id}")
            hex_r = " ".join(f"{b:02X}" for b in raw) if raw else "(empty)"
            self.log_signal.emit(f"[RX] - {hex_r}")
            self.log_signal.emit(f"[DEBUG] DI RX RAW: {bytes(raw).hex(' ').upper()}")
            self.log_signal.emit(f"[DEBUG] DI RX LEN: {len(raw)}")
            result = parse_di_response_compat(bytes(raw))
            if result.get("nonc", 0) == 0:
                self.log_signal.emit("WARNING: NONC is zero — device may reject writes")
            self.log_signal.emit(f"[DEBUG] DI PARSED card={card_id}: {result}")
            self.log_signal.emit(f"Operation Successful: DI Read card={card_id}")
            self.di_read_result.emit(card_id, result)
        except Exception as e:
            self.log_signal.emit(f"Operation Failed: DI Read: {e}")
            self.read_error.emit(f"Operation Failed: {e}")

    @Slot(int, int, list)
    def request_di_write(self, card_id: int, nonc: int, debounce: list):
        """Send AA write packet for DI config; read echo and report success/failure."""
        nonc &= 0xFFFF
        if nonc == 0:
            self.log_signal.emit("WARNING: All channels set to NO — device may reject this")
        self.log_signal.emit(f"[DEBUG] NONC (bin): {bin(nonc)}")
        self.log_signal.emit(f"[DEBUG] NONC (hex): {hex(nonc)}")
        pkt = build_di_write_packet(card_id, nonc, debounce)
        if len(pkt) != 41:
            self.log_signal.emit("ERROR: DI packet length incorrect")
            return
        self.log_signal.emit(
            f"[DEBUG] DI WRITE TX: {' '.join(f'{b:02X}' for b in pkt)}"
        )
        if not self._write(pkt, f"DI Write card={card_id}"):
            self.read_error.emit("Operation Failed: could not send DI write")
            return
        try:
            with QMutexLocker(self._wlock):
                echo = self._port.read(len(pkt))
            hex_r = " ".join(f"{b:02X}" for b in echo) if echo else "(no echo)"
            self.log_signal.emit(f"[RX] - {hex_r}")
            if echo and len(echo) == len(pkt):
                if echo != pkt:
                    self.log_signal.emit(
                        f"Operation Failed: DI Write echo mismatch card={card_id+1}"
                    )
                    self.read_error.emit("Operation Failed: echo content mismatch on DI write")
                else:
                    self.log_signal.emit(f"Operation Successful: DI Write card={card_id+1}")
                    self.write_success.emit(f"DI configuration written successfully (card {card_id+1}).")
            else:
                self.log_signal.emit(f"Operation Failed: DI Write echo mismatch card={card_id+1}")
                self.read_error.emit("Operation Failed: echo mismatch on DI write")
        except Exception as e:
            self.log_signal.emit(f"Operation Failed: DI Write: {e}")
            self.read_error.emit(f"Operation Failed: {e}")

    # ── AI read / write ───────────────────────────────────────────────────

    @Slot(int)
    def request_ai_read(self, card_id: int):
        """Read AI config via separate min/max and threshold commands."""
        try:
            min_max = self._perform_ai_read_step(
                card_id=card_id,
                command_label="Min/Max",
                packet=build_ai_read_min_max_packet(card_id),
                parser=parse_ai_min_max_response,
                expected_len=AI_READ_MIN_MAX_RESPONSE_LEN,
                expected_len_with_crc=AI_READ_MIN_MAX_RESPONSE_LEN_WITH_CRC,
            )
            thresholds = self._perform_ai_read_step(
                card_id=card_id,
                command_label="Threshold",
                packet=build_ai_read_threshold_packet(card_id),
                parser=parse_ai_threshold_response,
                expected_len=AI_READ_THRESHOLD_RESPONSE_LEN,
                expected_len_with_crc=AI_READ_THRESHOLD_RESPONSE_LEN_WITH_CRC,
            )

            result = {
                "card_id": card_id & 0xFF,
                "eng_min": min_max["min"],
                "eng_max": min_max["max"],
                "low_th":  thresholds["low"],
                "high_th": thresholds["high"],
            }
            self.log_signal.emit(f"[DEBUG] AI COMBINED PARSED card={card_id}: {result}")
            self.log_signal.emit(f"Operation Successful: AI Read card={card_id}")
            self.ai_read_result.emit(card_id, result)
        except Exception as e:
            message = f"Operation Failed: AI Read card={card_id}: {e}"
            self.log_signal.emit(message)
            self.read_error.emit(message)

    @Slot(int, int)
    def request_do_mapping_read(self, do_addr: int, do_channel: int):
        ui_card = int(do_addr) + 1
        protocol_card = ui_card - 1
        protocol_channel = int(do_channel)
        pkt = build_do_mapping_read_packet(protocol_card, protocol_channel)
        self.log_signal.emit(f"[DEBUG] DO MAP READ TX: {' '.join(f'{b:02X}' for b in pkt)}")
        if not self._write(pkt, f"DO Mapping Read addr={do_addr} ch={do_channel}"):
            self.read_error.emit("Operation Failed: could not send DO mapping read request")
            return
        try:
            expected_len = 14
            raw = self._read_exact(
                expected_len,
                f"DO Mapping Read addr={do_addr} ch={do_channel}",
            )
            hex_r = " ".join(f"{b:02X}" for b in raw) if raw else "(empty)"
            self.log_signal.emit(f"[RX] - {hex_r}")
            mapping_state = parse_do_mapping_response(
                bytes(raw),
                expected_addr=protocol_card,
                expected_channel=protocol_channel,
            )
            if mapping_state is None:
                self.log_signal.emit("Operation Failed: DO Mapping Read bad response")
                self.read_error.emit(f"Operation Failed: bad DO mapping response: {hex_r}")
            else:
                self.log_signal.emit(f"[DEBUG] DO MAP PARSED: {mapping_state}")
                self.do_mapping_read_result.emit(
                    int(mapping_state["card"]),
                    int(mapping_state["channel"]),
                    mapping_state,
                )
        except Exception as e:
            self.log_signal.emit(f"Operation Failed: DO Mapping Read: {e}")
            self.read_error.emit(f"Operation Failed: {e}")

    @Slot(int)
    def send_do_mapping_clear_card(self, card: int):
        card = int(card)
        failure_message = "Failed to clear DO mappings for selected card"
        try:
            packet = build_do_mapping_clear_card_packet(card)
        except Exception as e:
            self.log_signal.emit(f"Operation Failed: DO Mapping Clear addr={card}: {e}")
            self.do_mapping_clear_card_error.emit(card, failure_message)
            self.read_error.emit(failure_message)
            return

        description = f"DO Mapping Clear addr={card}"
        if not self._write(packet, description):
            self.do_mapping_clear_card_error.emit(card, failure_message)
            self.read_error.emit(failure_message)
            return

        try:
            echo = self._read_exact(len(packet), f"{description} echo")
            hex_r = " ".join(f"{b:02X}" for b in echo) if echo else "(no echo)"
            self.log_signal.emit(f"[RX] - {hex_r}")

            if len(echo) != len(packet):
                self.log_signal.emit(
                    f"Operation Failed: DO Mapping Clear echo length mismatch addr={card}"
                )
                self.do_mapping_clear_card_error.emit(card, failure_message)
                self.read_error.emit(failure_message)
                return

            if echo != packet:
                self.log_signal.emit(
                    f"Operation Failed: DO Mapping Clear echo mismatch addr={card}"
                )
                self.do_mapping_clear_card_error.emit(card, failure_message)
                self.read_error.emit(failure_message)
                return

            self.log_signal.emit(f"Operation Successful: DO Mapping Clear addr={card}")
            self.do_mapping_clear_card_success.emit(card)
            self.write_success.emit("Successfully wiped all mappings for selected DO card")
        except Exception as e:
            self.log_signal.emit(f"Operation Failed: DO Mapping Clear: {e}")
            self.do_mapping_clear_card_error.emit(card, failure_message)
            self.read_error.emit(failure_message)

    def _extract_live_frame_from_buffer(self) -> bytes | None:
        while True:
            header_index = self._live_rx_buffer.find(bytes([LIVE_PACKET_HEADER]))
            if header_index < 0:
                self._live_rx_buffer.clear()
                return None
            if header_index > 0:
                del self._live_rx_buffer[:header_index]
            if len(self._live_rx_buffer) < 2:
                return None

            candidate_command = self._live_rx_buffer[1]
            candidate_len = LIVE_PACKET_RESPONSE_LENGTHS.get(candidate_command)
            if candidate_len is None:
                self.log_signal.emit(
                    f"[DEBUG] LIVE RX dropping unknown command 0x{candidate_command:02X}"
                )
                del self._live_rx_buffer[0]
                continue

            if len(self._live_rx_buffer) < candidate_len:
                return None

            frame = bytes(self._live_rx_buffer[:candidate_len])
            del self._live_rx_buffer[:candidate_len]
            return frame

    def _read_live_packet(self, packet: bytes, description: str,
                          command: int, card_id: int, payload_len: int) -> bytes | None:
        expected_len = LIVE_PACKET_RESPONSE_LENGTHS.get(command, 3 + payload_len)
        if not self._write(packet, description):
            return None

        base_timeout = getattr(self._port, "timeout", 1.0) or 1.0
        deadline = time.monotonic() + max(base_timeout * 2, 1.0)

        try:
            while time.monotonic() < deadline:
                frame = self._extract_live_frame_from_buffer()
                if frame is not None:
                    hex_r = " ".join(f"{b:02X}" for b in frame)
                    self.log_signal.emit(f"[RX] - {hex_r}")
                    if len(frame) != expected_len:
                        continue
                    if frame[1] != command or frame[2] != (card_id & 0xFF):
                        continue
                    return frame
                available = int(getattr(self._port, "in_waiting", 0) or 0)
                read_size = available if available > 0 else 1
                with QMutexLocker(self._wlock):          # ← lock only for the read
                    chunk = self._port.read(read_size)
                if chunk:
                    self._live_rx_buffer.extend(chunk)
                else:
                    time.sleep(0.01)
        except Exception as e:
            self.log_signal.emit(f"[DEBUG] {description} read error: {e}")
            return None
        self.log_signal.emit(
            f"[DEBUG] {description} timed out waiting for 0x{LIVE_PACKET_HEADER:02X} frame"
        )
        return None

    @Slot(int)
    def poll_live_data(self, card_id: int):
        try:
            self._live_rx_buffer.clear()

            ai_raw = self._read_live_packet(
                build_ai_live_poll_packet(card_id),
                f"AI Live card={card_id}",
                0x04,
                card_id,
                16,
            )
            ai_values = list(LIVE_AI_IDLE_VALUES)
            if ai_raw is not None:
                ai_words = parse_ai_live_response(ai_raw)
                if ai_words is not None:
                    ai_values = ai_live_words_to_current(ai_words)
            self.log_signal.emit(f"[DEBUG] AI LIVE PARSED card={card_id}: {ai_values}")
            self.live_ai_result.emit(card_id, ai_values)

            time.sleep(LIVE_POLL_GAP_S)

            di_raw = self._read_live_packet(
                build_di_live_poll_packet(card_id),
                f"DI Live card={card_id}",
                0x03,
                card_id,
                2,
            )
            if di_raw is not None:
                di_values = parse_di_do_live_response(di_raw, 0x03)
                if di_values is not None:
                    self.log_signal.emit(f"[DEBUG] DI LIVE PARSED card={card_id}: {di_values}")
                    self.live_di_result.emit(card_id, di_values)

            time.sleep(LIVE_POLL_GAP_S)

            do_raw = self._read_live_packet(
                build_do_live_poll_packet(card_id),
                f"DO Live card={card_id}",
                0x02,
                card_id,
                2,
            )
            if do_raw is not None:
                do_values = parse_di_do_live_response(do_raw, 0x02)
                if do_values is not None:
                    self.log_signal.emit(f"[DEBUG] DO LIVE PARSED card={card_id}: {do_values}")
                    self.live_do_result.emit(card_id, do_values)
        finally:
            self.live_poll_complete.emit(card_id)

    @Slot(int, list, list, list, list)
    def request_ai_write(self, card_id: int, eng_min: list, eng_max: list,
                         low_th: list, high_th: list):
        """Send AI config as 2 packets with 75 ms gap; read echo for each."""
        pkt1 = build_ai_write_packet_1(card_id, eng_min, eng_max, low_th)
        pkt2 = build_ai_write_packet_2(card_id, high_th)
        if self._write(pkt1, f"AI Write-1 card={card_id}"):
            try:
                with QMutexLocker(self._wlock):
                    echo1 = self._port.read(len(pkt1))
                hex_r1 = " ".join(f"{b:02X}" for b in echo1) if echo1 else "(no echo)"
                self.log_signal.emit(f"[RX] - {hex_r1}")
                if echo1 and len(echo1) == len(pkt1):
                    self.log_signal.emit(f"Operation Successful: AI Write-1 card={card_id+1}")
                else:
                    self.log_signal.emit(f"Operation Failed: AI Write-1 echo mismatch card={card_id+1}")
            except Exception as e:
                self.log_signal.emit(f"Operation Failed: AI Write-1: {e}")
            QTimer.singleShot(75, lambda: self._ai_write_pkt2(card_id, pkt2))
        else:
            self.read_error.emit("Operation Failed: could not send AI write packet 1")

    def _ai_write_pkt2(self, card_id: int, pkt2: bytes):
        if self._write(pkt2, f"AI Write-2 card={card_id}"):
            try:
                with QMutexLocker(self._wlock):
                    echo2 = self._port.read(len(pkt2))
                hex_r2 = " ".join(f"{b:02X}" for b in echo2) if echo2 else "(no echo)"
                self.log_signal.emit(f"[RX] - {hex_r2}")
                if echo2 and len(echo2) == len(pkt2):
                    if echo2 != pkt2:
                        self.log_signal.emit(f"Operation Failed: AI Write-2 echo mismatch card={card_id+1}")
                    else:
                        self.log_signal.emit(f"Operation Successful: AI Write-2 card={card_id+1}")
                        self.write_success.emit(f"AI configuration written successfully (card {card_id+1}).")
                else:
                    self.log_signal.emit(f"Operation Failed: AI Write-2 echo mismatch card={card_id+1}")
            except Exception as e:
                self.log_signal.emit(f"Operation Failed: AI Write-2: {e}")
        else:
            self.read_error.emit("Operation Failed: could not send AI write packet 2")

    @Slot()
    def send_and_parse_load_config(self):
        self.log_signal.emit("Reading config from device...")
        payload = bytes([0xAA, 0xFF])
        crc     = crc16_modbus(payload)
        pkt     = payload + bytes(_pack16(crc))
        if self._write(pkt, "Read All Config"):
            QTimer.singleShot(600, self._complete_load_config)
        else:
            self.data_refreshed.emit()

    def _complete_load_config(self):
        self.log_signal.emit("✓ Config read sequence complete")
        self.data_refreshed.emit()

    @Slot(int)
    def request_rtc_read(self, card_id: int = 1):
        """Send CC 05 <card> CRC — read RTC date/time from device."""
        packet = build_rtc_read_packet(card_id)
        frame = self._read_live_packet(
            packet,
            f"RTC Read card={card_id}",
            0x05,
            card_id,
            7,
        )
        if frame is None:
            self.read_error.emit("RTC read timed out or no response")
            return
        parsed = parse_rtc_response(bytes(frame))
        if parsed is None:
            self.read_error.emit("RTC read response invalid")
            return
        self.log_signal.emit(
            f"[RTC] {parsed['year']:04d}-{parsed['month']:02d}-{parsed['day']:02d} "
            f"{parsed['hour']:02d}:{parsed['minute']:02d}:{parsed['second']:02d}"
        )
        self.rtc_read_result.emit(parsed)