__all__ = [
    "crc16_modbus",
    "_pack16",
    "_pack16_le",
    "_crc_le",
    "DO_MAPPING_DI_CARD_COUNT",
    "DO_MAPPING_DI_CHANNEL_COUNT",
    "DO_MAPPING_AI_CARD_COUNT",
    "DO_MAPPING_AI_CHANNELS_PER_CARD",
    "DO_MAPPING_AI_CHANNEL_COUNT",
    "AI_CONFIG_CHANNEL_COUNT",
    "AI_CONFIG_SECTION_BYTES",
    "AI_READ_BLOCK_DATA_BYTES",
    "AI_READ_MIN_MAX_RESPONSE_LEN",
    "AI_READ_MIN_MAX_RESPONSE_LEN_WITH_CRC",
    "AI_READ_THRESHOLD_RESPONSE_LEN",
    "AI_READ_THRESHOLD_RESPONSE_LEN_WITH_CRC",
    "DO_MAPPING_CHANNEL_COUNT",
    "DO_MAPPING_WRITE_PAYLOAD_LEN",
    "DO_MAPPING_WRITE_PACKET_LEN",
    "DO_MAPPING_READ_PACKET_LEN",
    "DO_MAPPING_RESPONSE_LEN",
    "make_empty_do_mapping_state",
    "normalize_do_mapping_state",
    "normalize_do_mapping_channels",
    "ai_card_channel_to_global",
    "global_ai_channel_to_card_channel",
    "_looks_like_do_mapping_write_packet",
    "_validate_do_mapping_write_packet",
    "build_di_read_packet",
    "build_di_write_packet",
    "build_ai_read_min_max_packet",
    "build_ai_read_threshold_packet",
    "build_ai_write_packet_1",
    "build_ai_write_packet_2",
    "build_ai_live_poll_packet",
    "build_di_live_poll_packet",
    "build_do_live_poll_packet",
    "build_di_packet",
    "build_do_mapping_write_packet",
    "build_do_mapping_clear_card_packet",
    "build_do_mapping_packet",
    "build_do_mapping_read_packet",
    "build_do_packet",
    "build_modbus_write_packet",
    "build_modbus_read_packet",
    "build_avr_write_packet",
    "build_avr_read_packet",
    "build_avr_packet",
    "build_rtc_read_packet",
    "RTC_READ_RESPONSE_LEN",
]


def crc16_modbus(data: bytes) -> int:
    """CRC-16/MODBUS — standard industrial CRC used for hardware comms."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def _pack16(value: int) -> list:
    """Big-endian [MSB, LSB] — used for AVR/legacy packets."""
    v = int(value) & 0xFFFF
    return [(v >> 8) & 0xFF, v & 0xFF]


def _pack16_le(value: int) -> list:
    """Little-endian [LSB, MSB] — required by DI/AI/DO protocol."""
    v = int(value) & 0xFFFF
    return [v & 0xFF, (v >> 8) & 0xFF]


def _crc_le(payload: bytes) -> list:
    """CRC16 appended as [CRC_L, CRC_H] per protocol spec."""
    crc = crc16_modbus(payload)
    return [crc & 0xFF, (crc >> 8) & 0xFF]


DO_MAPPING_CHANNEL_COUNT = 16
DO_MAPPING_DI_CARD_COUNT = 4
DO_MAPPING_DI_CHANNEL_COUNT = 16
DO_MAPPING_AI_CARD_COUNT = 2
DO_MAPPING_AI_CHANNELS_PER_CARD = 8
DO_MAPPING_AI_CHANNEL_COUNT = DO_MAPPING_AI_CARD_COUNT * DO_MAPPING_AI_CHANNELS_PER_CARD
DO_MAPPING_DI_WORD_BYTES = DO_MAPPING_DI_CARD_COUNT * 2
DO_MAPPING_AI_BYTES = 2
DO_MAPPING_WRITE_PAYLOAD_LEN = 4 + DO_MAPPING_DI_WORD_BYTES + DO_MAPPING_AI_BYTES
DO_MAPPING_WRITE_PACKET_LEN = DO_MAPPING_WRITE_PAYLOAD_LEN + 2
DO_MAPPING_READ_PACKET_LEN = 7
DO_MAPPING_RESPONSE_LEN = 4 + DO_MAPPING_DI_WORD_BYTES + DO_MAPPING_AI_BYTES
DO_MAPPING_CLEAR_CARD_CHANNEL = 0x14

AI_CONFIG_CHANNEL_COUNT = 8
AI_CONFIG_SECTION_BYTES = AI_CONFIG_CHANNEL_COUNT * 2
AI_READ_BLOCK_DATA_BYTES = AI_CONFIG_SECTION_BYTES * 2
AI_READ_MIN_MAX_RESPONSE_LEN = 3 + AI_READ_BLOCK_DATA_BYTES
AI_READ_MIN_MAX_RESPONSE_LEN_WITH_CRC = AI_READ_MIN_MAX_RESPONSE_LEN + 2
AI_READ_THRESHOLD_RESPONSE_LEN = 3 + AI_READ_BLOCK_DATA_BYTES
AI_READ_THRESHOLD_RESPONSE_LEN_WITH_CRC = AI_READ_THRESHOLD_RESPONSE_LEN + 2


def _normalize_channel_list(values, *, low: int, high: int) -> list[int]:
    fixed = {
        int(value)
        for value in (values or [])
        if low <= int(value) <= high
    }
    return sorted(fixed)


def make_empty_do_mapping_state() -> dict:
    return {
        "di": {card: [] for card in range(DO_MAPPING_DI_CARD_COUNT)},
        "ai": [],
    }


def ai_card_channel_to_global(card: int, channel: int) -> int:
    card = int(card)
    channel = int(channel)
    if not 0 <= card < DO_MAPPING_AI_CARD_COUNT:
        raise ValueError(f"AI card must be 0-{DO_MAPPING_AI_CARD_COUNT - 1}, got {card}")
    if not 1 <= channel <= DO_MAPPING_AI_CHANNELS_PER_CARD:
        raise ValueError(
            f"AI channel must be 1-{DO_MAPPING_AI_CHANNELS_PER_CARD}, got {channel}"
        )
    return card * DO_MAPPING_AI_CHANNELS_PER_CARD + channel


def global_ai_channel_to_card_channel(channel: int) -> tuple[int, int]:
    channel = int(channel)
    if not 1 <= channel <= DO_MAPPING_AI_CHANNEL_COUNT:
        raise ValueError(
            f"Global AI channel must be 1-{DO_MAPPING_AI_CHANNEL_COUNT}, got {channel}"
        )
    zero_based = channel - 1
    card, offset = divmod(zero_based, DO_MAPPING_AI_CHANNELS_PER_CARD)
    return card, offset + 1


def normalize_do_mapping_state(state: dict | None) -> dict:
    normalized = make_empty_do_mapping_state()
    if not isinstance(state, dict):
        return normalized

    di_source = state.get("di", {})
    if isinstance(di_source, dict):
        for card in range(DO_MAPPING_DI_CARD_COUNT):
            normalized["di"][card] = _normalize_channel_list(
                di_source.get(card, di_source.get(str(card), [])),
                low=1,
                high=DO_MAPPING_DI_CHANNEL_COUNT,
            )

    normalized["ai"] = _normalize_channel_list(
        state.get("ai", []),
        low=1,
        high=DO_MAPPING_AI_CHANNEL_COUNT,
    )
    return normalized


def normalize_do_mapping_channels(states: list[dict] | tuple[dict, ...] | None) -> list[dict]:
    fixed = []
    source = list(states or [])
    for idx in range(DO_MAPPING_CHANNEL_COUNT):
        fixed.append(normalize_do_mapping_state(source[idx] if idx < len(source) else None))
    return fixed


def _looks_like_do_mapping_write_packet(packet: bytes) -> bool:
    return len(packet) == DO_MAPPING_WRITE_PACKET_LEN and packet[0] == 0xAA and packet[2] == 0x04


def _validate_do_mapping_write_packet(
    packet: bytes,
    expected_addr: int | None = None,
    expected_channel: int | None = None,
) -> tuple[bool, str]:
    if len(packet) != DO_MAPPING_WRITE_PACKET_LEN:
        return False, f"invalid length {len(packet)} (expected {DO_MAPPING_WRITE_PACKET_LEN})"
    if packet[0] != 0xAA or packet[2] != 0x04:
        return False, "invalid DO mapping write header"
    if expected_addr is not None and packet[1] != (expected_addr & 0xFF):
        return False, f"unexpected address {packet[1]} (expected {expected_addr & 0xFF})"
    if not 0 <= packet[1] < DO_MAPPING_DI_CARD_COUNT:
        return False, f"invalid DO card {packet[1]}"
    if expected_channel is not None and packet[3] != (expected_channel & 0xFF):
        return False, f"unexpected channel {packet[3]} (expected {expected_channel & 0xFF})"
    if not 0 <= packet[3] < DO_MAPPING_CHANNEL_COUNT:
        return False, f"invalid DO channel {packet[3]}"
    received_crc = packet[-2] | (packet[-1] << 8)
    calc_crc = crc16_modbus(packet[:-2])
    if received_crc != calc_crc:
        return False, f"CRC mismatch (got 0x{received_crc:04X}, expected 0x{calc_crc:04X})"
    return True, ""


# ── DI Packets ────────────────────────────────────────────────────────────────

def build_di_read_packet(card_id: int) -> bytes:
    """BB [card_id] 01 [CRC_L][CRC_H]"""
    raw = [0xBB, card_id & 0xFF, 0x01]
    crc = crc16_modbus(bytes(raw))
    return bytes(raw + [crc & 0xFF, (crc >> 8) & 0xFF])


def build_di_write_packet(card_id: int, nonc: int, debounce: list) -> bytes:
    """
    AA [card_id] 01 [NONC_L][NONC_H] [debounce×16 LE] [CRC_L][CRC_H]
    nonc: 0=NO, 1=NC (applied to all 16 channels via single 16-bit word)
    debounce: list of 16 ints (10–3000 ms each)
    Total payload before CRC = 3 + 2 + 32 = 37 bytes → +2 CRC = 39 bytes
    """
    nonc_low = nonc & 0xFF
    nonc_high = (nonc >> 8) & 0xFF

    packet = bytearray()
    packet.append(0xAA)
    packet.append(card_id & 0xFF)
    packet.append(0x01)

    # NONC bytes
    packet.append(nonc_low)
    packet.append(nonc_high)

    # REQUIRED filler bytes
    packet.append(0x00)
    packet.append(0x00)

    # debounce values (LSB first)
    for i in range(16):
        val = debounce[i] if i < len(debounce) else 0
        packet.append(val & 0xFF)
        packet.append((val >> 8) & 0xFF)

    crc = crc16_modbus(packet)
    packet.append(crc & 0xFF)
    packet.append((crc >> 8) & 0xFF)

    return bytes(packet)


# ── AI Packets ────────────────────────────────────────────────────────────────

def build_ai_read_min_max_packet(card_id: int) -> bytes:
    """BB [card_id] 02 [CRC_L][CRC_H]"""
    payload = [0xBB, card_id & 0xFF, 0x02]
    crc = crc16_modbus(bytes(payload))
    payload.extend([crc & 0xFF, (crc >> 8) & 0xFF])
    return bytes(payload)


def build_ai_read_threshold_packet(card_id: int) -> bytes:
    """BB [card_id] 05 [CRC_L][CRC_H]"""
    payload = [0xBB, card_id & 0xFF, 0x05]
    crc = crc16_modbus(bytes(payload))
    payload.extend([crc & 0xFF, (crc >> 8) & 0xFF])
    return bytes(payload)


def build_ai_write_packet_1(card_id: int, eng_min: list, eng_max: list, low_th: list) -> bytes:
    """
    AA [card_id] 02 [min×8 LE][max×8 LE][low_th×8 LE] [CRC_L][CRC_H]
    Total payload = 3 + 48 = 51 bytes → +2 CRC = 53 bytes
    """
    raw = [0xAA, card_id & 0xFF, 0x02]
    for v in eng_min[:8]:
        raw += _pack16_le(int(round(v)))
    for v in eng_max[:8]:
        raw += _pack16_le(int(round(v)))
    for v in low_th[:8]:
        raw += _pack16_le(int(round(v)))
    payload = bytes(raw)
    return payload + bytes(_crc_le(payload))


def build_ai_write_packet_2(card_id: int, high_th: list) -> bytes:
    """
    AA [card_id] 03 [high_th×8 LE] [CRC_L][CRC_H]
    Total payload = 3 + 16 = 19 bytes → +2 CRC = 21 bytes
    """
    raw = [0xAA, card_id & 0xFF, 0x03]
    for v in high_th[:8]:
        raw += _pack16_le(int(round(v)))
    payload = bytes(raw)
    return payload + bytes(_crc_le(payload))


# ── Legacy / unchanged builders ───────────────────────────────────────────────

def _build_live_poll_packet(command: int, card_id: int) -> bytes:
    payload = bytes([0xCC, command & 0xFF, card_id & 0xFF])
    return payload + bytes(_crc_le(payload))


def build_ai_live_poll_packet(card_id: int) -> bytes:
    return _build_live_poll_packet(0x04, card_id)


def build_di_live_poll_packet(card_id: int) -> bytes:
    return _build_live_poll_packet(0x03, card_id)


def build_do_live_poll_packet(card_id: int) -> bytes:
    return _build_live_poll_packet(0x02, card_id)


def build_di_packet(card_id: int, ch: int, config: dict) -> bytes:
    """Kept for backward-compat; wraps new write builder.
    Sets bit (ch-1) in the NONC word if this channel is NC, clears all others.
    """
    nonc = (1 << (ch - 1)) if config.get("polarity", "NO") == "NC" else 0
    deb  = [config.get("debounce", 10)] * 16
    return build_di_write_packet(card_id, nonc, deb)


def build_modbus_write_packet(
    card: int,
    baud: int,
    slave_id: int,
    parity: int = 0,
    data_bits: int = 8,
    stop_bits: int = 1,
) -> bytes:
    """AA [card] 05 [baud] [slave_id] [parity] [data_bits] [stop_bits] [CRC_L] [CRC_H] — 10 bytes."""
    payload = bytes([
        0xAA,
        card & 0xFF,
        0x05,
        baud & 0xFF,
        slave_id & 0xFF,
        parity & 0xFF,
        data_bits & 0xFF,
        stop_bits & 0xFF,
    ])
    return payload + bytes(_crc_le(payload))


def build_modbus_read_packet(card: int) -> bytes:
    payload = [0xBB, card & 0xFF, 0x06]
    return bytes(payload + _crc_le(bytes(payload)))


# NEW DO mapping protocol: AA [DO_card] 04 [DO_channel] [DI words x4][AI bytes x2][CRC_L][CRC_H]
def build_do_mapping_write_packet(
    do_card: int,
    do_channel: int,
    di_map: dict[int, list[int]],
    ai_map: list[int],
) -> bytes:
    do_card = int(do_card)
    do_channel = int(do_channel)
    if not 0 <= do_card < DO_MAPPING_DI_CARD_COUNT:
        raise ValueError(f"DO card must be 0-{DO_MAPPING_DI_CARD_COUNT - 1}, got {do_card}")
    if not 0 <= do_channel < DO_MAPPING_CHANNEL_COUNT:
        raise ValueError(f"DO channel must be 0-{DO_MAPPING_CHANNEL_COUNT - 1}, got {do_channel}")

    mapping_state = normalize_do_mapping_state({"di": di_map, "ai": ai_map})
    payload = bytearray([0xAA, do_card & 0xFF, 0x04, do_channel & 0xFF])

    for di_card in range(DO_MAPPING_DI_CARD_COUNT):
        word = 0
        for channel in mapping_state["di"][di_card]:
            word |= (1 << (channel - 1))
        payload.extend([(word >> 8) & 0xFF, word & 0xFF])

    ai_byte_1 = 0
    ai_byte_2 = 0
    for channel in mapping_state["ai"]:
        if channel <= 8:
            ai_byte_1 |= (1 << (channel - 1))
        else:
            ai_byte_2 |= (1 << (channel - 9))
    payload.extend([ai_byte_1 & 0xFF, ai_byte_2 & 0xFF])

    if len(payload) != DO_MAPPING_WRITE_PAYLOAD_LEN:
        raise ValueError(
            f"DO mapping payload must be {DO_MAPPING_WRITE_PAYLOAD_LEN} bytes before CRC, got {len(payload)}"
        )
    return bytes(payload) + bytes(_crc_le(payload))


def build_do_mapping_clear_card_packet(do_card: int) -> bytes:
    do_card = int(do_card)
    if not 0 <= do_card < DO_MAPPING_DI_CARD_COUNT:
        raise ValueError(f"DO card must be 0-{DO_MAPPING_DI_CARD_COUNT - 1}, got {do_card}")

    payload = [
        0xAA,
        do_card & 0xFF,
        0x04,
        DO_MAPPING_CLEAR_CARD_CHANNEL,  # special wipe command
    ]
    payload.extend([0x00] * DO_MAPPING_DI_WORD_BYTES)
    payload.extend([0x00] * DO_MAPPING_AI_BYTES)

    if len(payload) != DO_MAPPING_WRITE_PAYLOAD_LEN:
        raise ValueError(
            f"DO mapping clear payload must be {DO_MAPPING_WRITE_PAYLOAD_LEN} bytes before CRC, got {len(payload)}"
        )

    crc = crc16_modbus(bytes(payload))
    payload.extend([crc & 0xFF, (crc >> 8) & 0xFF])

    if len(payload) != DO_MAPPING_WRITE_PACKET_LEN:
        raise ValueError(
            f"DO mapping clear packet must be {DO_MAPPING_WRITE_PACKET_LEN} bytes, got {len(payload)}"
        )
    return bytes(payload)


def build_do_mapping_packet(
    do_card: int,
    do_channel: int,
    di_map: dict[int, list[int]],
    ai_map: list[int],
) -> bytes:
    return build_do_mapping_write_packet(do_card, do_channel, di_map, ai_map)


def build_do_mapping_read_packet(do_card: int, do_channel: int) -> bytes:
    do_card = int(do_card)
    do_channel = int(do_channel)
    if not 0 <= do_card < DO_MAPPING_DI_CARD_COUNT:
        raise ValueError(f"DO card must be 0-{DO_MAPPING_DI_CARD_COUNT - 1}, got {do_card}")
    if not 0 <= do_channel < DO_MAPPING_CHANNEL_COUNT:
        raise ValueError(f"DO channel must be 0-{DO_MAPPING_CHANNEL_COUNT - 1}, got {do_channel}")

    # DO mapping reads require a trailing 0x00 dummy byte before the CRC.
    payload = bytes([0xBB, do_card & 0xFF, 0x04, do_channel & 0xFF, 0x00])
    packet = payload + bytes(_crc_le(payload))
    if len(packet) != DO_MAPPING_READ_PACKET_LEN:
        raise ValueError(
            f"DO mapping read request must be {DO_MAPPING_READ_PACKET_LEN} bytes, got {len(packet)}"
        )
    return packet


def build_do_packet(addr: int, ch: int, config: dict) -> bytes:
    """
    DO Internal Value Config packet:
      [0xAA] [Card-id=2] [Add] [DO#] [status] [Pulse MSB] [Pulse LSB] [CRC MSB] [CRC LSB]

    status byte:  bit1=PulseMode(1=Pulse,0=Continuous)  bit0=Enable
    Pulse duration is 16-bit (ms or sec depending on unit — unit is stored in config
    but not encoded in packet; hardware interprets the raw value).
    """
    CARD_ID_DO = 0x02
    enable    = 1 if config.get("enabled", False)               else 0
    is_pulse  = 1 if config.get("mode", "Continuous") == "Pulse" else 0
    status    = (is_pulse << 1) | enable
    duration  = max(0, min(65535, int(config.get("pulse_duration", 100))))
    payload   = bytes([0xAA, CARD_ID_DO, addr & 0xFF, ch & 0xFF, status]
                      + _pack16(duration))
    crc = crc16_modbus(payload)
    return payload + bytes(_pack16(crc))


def build_avr_packet(config: dict) -> bytes:
    """
    AVR Configuration packet:
      [0xAA] [Card-id=4]
      [VS MSB][VS LSB]          Voltage Setpoint (V, integer)
      [DB MSB][DB LSB]          Deadband (×100, e.g. 1.5% → 150)
      [TS MSB][TS LSB]          Tap Step (×100)
      [TM MSB][TM LSB]          Tap Max (integer)
      [R MSB][R LSB]            R Compensation (×100)
      [X MSB][X LSB]            X Compensation (×100)
      [CT MSB][CT LSB]          CT Ratio numerator
      [PT MSB][PT LSB]          PT Ratio numerator
      [Mode byte]               0=Master, 1=Follower
      [Droop MSB][Droop LSB]    Droop (×100, signed)
      [CRC MSB][CRC LSB]
    """
    CARD_ID_AVR = 0x04

    def s(v, f=100):   # scale float → signed 16-bit
        return _pack16(int(round(float(v) * f)) & 0xFFFF)

    payload = bytes(
        [0xAA, CARD_ID_AVR]
        + _pack16(int(config.get("voltage_setpoint", 220)))
        + s(config.get("deadband", 1.0))
        + s(config.get("tap_step", 1.0))
        + _pack16(int(config.get("tap_max", 10)))
        + s(config.get("r_comp", 0.0))
        + s(config.get("x_comp", 0.0))
        + _pack16(int(config.get("ct_ratio", 100)))
        + _pack16(int(config.get("pt_ratio", 110)))
        + [1 if config.get("parallel_mode", "Master") == "Follower" else 0]
        + s(config.get("droop", 0.0))
    )
    crc = crc16_modbus(payload)
    return payload + bytes(_pack16(crc))


def build_avr_write_packet(card, mode, droop, r_comp, x_comp,
                           ct_ratio, max_tap, deadband, voltage) -> bytes:
    payload = [
        0xAA, card & 0xFF, 0x07,
        mode & 0xFF,
        droop & 0xFF,
        r_comp & 0xFF,
        x_comp & 0xFF,
    ]

    payload += _pack16_le(ct_ratio)
    payload.append(max_tap & 0xFF)
    payload.append(deadband & 0xFF)
    payload += _pack16_le(voltage)

    return bytes(payload + _crc_le(bytes(payload)))


def build_avr_read_packet(card: int) -> bytes:
    payload = [0xBB, card & 0xFF, 0x07]
    return bytes(payload + _crc_le(bytes(payload)))

# RTC Read: CC 05 <card> [CRC_L][CRC_H]  → response CC 05 <card> DD MM YY_H YY_L HH MM SS
RTC_READ_RESPONSE_LEN = 10   # CC 05 card  day month year_h year_l hour min sec

def build_rtc_read_packet(card_id: int = 0x01) -> bytes:
    payload = bytes([0xCC, 0x05, card_id & 0xFF])
    return payload + bytes(_crc_le(payload))