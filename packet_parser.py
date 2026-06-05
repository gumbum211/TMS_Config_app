from packet_builder import (
    AI_CONFIG_CHANNEL_COUNT,
    AI_READ_BLOCK_DATA_BYTES,
    AI_READ_MIN_MAX_RESPONSE_LEN,
    AI_READ_MIN_MAX_RESPONSE_LEN_WITH_CRC,
    AI_READ_THRESHOLD_RESPONSE_LEN,
    AI_READ_THRESHOLD_RESPONSE_LEN_WITH_CRC,
    DO_MAPPING_DI_CARD_COUNT,
    DO_MAPPING_DI_CHANNEL_COUNT,
    DO_MAPPING_RESPONSE_LEN,
    normalize_do_mapping_state,
    RTC_READ_RESPONSE_LEN,
)

__all__ = [
    "parse_di_response",
    "parse_di_response_compat",
    "parse_ai_min_max_response",
    "parse_ai_threshold_response",
    "parse_ai_live_payload",
    "parse_ai_live_response",
    "ai_live_words_to_current",
    "parse_live_bits",
    "parse_di_do_live_response",
    "parse_modbus_response",
    "parse_avr_response",
    "parse_do_mapping_response",
    "parse_rtc_response",
]


def _extract_ai_read_payload(
    data: bytes,
    *,
    expected_cmd: int,
    expected_len: int,
    expected_len_with_crc: int,
    label: str,
) -> bytes:
    if len(data) not in (expected_len, expected_len_with_crc):
        raise ValueError(
            f"{label} response length mismatch: expected {expected_len} or "
            f"{expected_len_with_crc} bytes, got {len(data)}"
        )
    if data[0] != 0xBB or data[2] != expected_cmd:
        raise ValueError(f"Invalid {label} response header")

    payload = bytes(data[3:])
    if len(payload) == AI_READ_BLOCK_DATA_BYTES:
        return payload
    if len(payload) == AI_READ_BLOCK_DATA_BYTES + 2:
        return payload[:-2]

    raise ValueError(
        f"{label} payload length mismatch: expected {AI_READ_BLOCK_DATA_BYTES} "
        f"or {AI_READ_BLOCK_DATA_BYTES + 2} bytes, got {len(payload)}"
    )


def parse_di_response(data: bytes) -> dict:
    if len(data) < 37:
        raise ValueError("DI response too short")
    if data[0] != 0xBB or data[2] != 0x01:
        raise ValueError("Invalid DI response header")
    card_id = data[1]
    nonc = data[3] | (data[4] << 8)
    debounce = []
    off = 7  # Skip the 2 filler bytes (data[5], data[6]).
    for _ in range(16):
        debounce.append(data[off] | (data[off + 1] << 8))
        off += 2
    return {"card_id": card_id, "nonc": nonc, "debounce": debounce}

def parse_rtc_response(data: bytes) -> dict | None:
    """Parse RTC read response: CC 05 <card> DD MM YY_H YY_L HH MM SS (9 bytes, no CRC)."""
    if len(data) != RTC_READ_RESPONSE_LEN:
        return None
    if data[0] != 0xCC or data[1] != 0x05:
        return None
    return {
        "card":   data[2],
        "day":    data[3],
        "month":  data[4],
        "year":   (data[5] << 8) | data[6],
        "hour":   data[7],
        "minute": data[8],
        "second": data[9] if len(data) > 9 else 0,
    }

def parse_ai_min_max_response(data: bytes) -> dict:
    payload = _extract_ai_read_payload(
        data,
        expected_cmd=0x02,
        expected_len=AI_READ_MIN_MAX_RESPONSE_LEN,
        expected_len_with_crc=AI_READ_MIN_MAX_RESPONSE_LEN_WITH_CRC,
        label="AI min/max",
    )

    result = {"card_id": data[1], "min": [], "max": []}
    idx = 0

    for _ in range(AI_CONFIG_CHANNEL_COUNT):
        value = payload[idx] | (payload[idx + 1] << 8)
        result["min"].append(value)
        idx += 2

    for _ in range(AI_CONFIG_CHANNEL_COUNT):
        value = payload[idx] | (payload[idx + 1] << 8)
        result["max"].append(value)
        idx += 2

    return result


def parse_ai_threshold_response(data: bytes) -> dict:
    payload = _extract_ai_read_payload(
        data,
        expected_cmd=0x05,
        expected_len=AI_READ_THRESHOLD_RESPONSE_LEN,
        expected_len_with_crc=AI_READ_THRESHOLD_RESPONSE_LEN_WITH_CRC,
        label="AI threshold",
    )

    result = {"card_id": data[1], "low": [], "high": []}
    idx = 0

    for _ in range(AI_CONFIG_CHANNEL_COUNT):
        value = payload[idx] | (payload[idx + 1] << 8)
        result["low"].append(value)
        idx += 2

    for _ in range(AI_CONFIG_CHANNEL_COUNT):
        value = payload[idx] | (payload[idx + 1] << 8)
        result["high"].append(value)
        idx += 2

    return result


def _scale_ai_live_word_to_current(word: int) -> float:
    return round(word / 100.0, 2)

def parse_ai_live_payload(data: bytes) -> list[int] | None:
    if len(data) != 16:
        return None
    values = []
    for i in range(0, 16, 2):
        raw = (data[i] << 8) | data[i + 1]
        values.append(raw)
    return values


def parse_ai_live_response(data: bytes) -> list[int] | None:
    if len(data) != 19 or data[0] != 0xCC or data[1] != 0x04:
        return None
    return parse_ai_live_payload(data[3:])


def ai_live_words_to_current(words: list[int] | tuple[int, ...]) -> list[float]:
    values = [_scale_ai_live_word_to_current(word) for word in words[:8]]
    while len(values) < 8:
        values.append(0.0)
    return values


def parse_live_bits(byte1: int, byte2: int) -> list[int]:
    val = ((byte2 & 0xFF) << 8) | (byte1 & 0xFF)
    return [(val >> i) & 1 for i in range(16)]


def parse_di_do_live_response(data: bytes, command: int) -> list[int] | None:
    if len(data) != 5 or data[0] != 0xCC or data[1] != command:
        return None
    return parse_live_bits(data[3], data[4])


def parse_modbus_response(data: bytes) -> dict | None:
    if len(data) < 5:
        return None
    if data[0] != 0xBB or data[2] != 0x06:
        return None
    return {
        "card":      data[1],
        "baud":      data[3],
        "slave_id":  data[4],
        "parity":    data[5] if len(data) > 5 else 0,
        "data_bits": data[6] if len(data) > 6 else 8,
        "stop_bits": data[7] if len(data) > 7 else 1,
    }


def parse_avr_response(data: bytes) -> dict | None:
    if len(data) < 13:
        return None
    if data[0] != 0xBB or data[2] != 0x07:
        return None

    return {
        "card": data[1],
        "mode": data[3],
        "droop": data[4],
        "r_comp": data[5],
        "x_comp": data[6],
        "ct_ratio": data[7] | (data[8] << 8),
        "max_tap": data[9],
        "deadband": data[10],
        "voltage": data[11] | (data[12] << 8),
    }


def parse_do_mapping_response(
    data: bytes,
    expected_addr: int | None = None,
    expected_channel: int | None = None,
) -> dict | None:
    if len(data) != DO_MAPPING_RESPONSE_LEN:
        return None
    if data[0] != 0xBB or data[2] != 0x04:
        return None
    card = data[1]
    do_channel = data[3]
    if expected_addr is not None and card != (expected_addr & 0xFF):
        return None
    if expected_channel is not None and do_channel != (expected_channel & 0xFF):
        return None

    idx = 4
    di_map = {}
    for di_card in range(DO_MAPPING_DI_CARD_COUNT):
        msb = data[idx]
        lsb = data[idx + 1]
        word = (msb << 8) | lsb
        idx += 2
        di_map[di_card] = [
            bit + 1
            for bit in range(DO_MAPPING_DI_CHANNEL_COUNT)
            if word & (1 << bit)
        ]

    ai_map = []
    for byte_index in range(2):
        value = data[idx]
        idx += 1
        base_channel = byte_index * 8
        for bit in range(8):
            if value & (1 << bit):
                ai_map.append(base_channel + bit + 1)

    parsed = normalize_do_mapping_state({"di": di_map, "ai": ai_map})
    return {
        "card": card,
        "channel": do_channel,
        "di": parsed["di"],
        "ai": parsed["ai"],
    }


def parse_di_response_compat(data: bytes) -> dict:
    if len(data) not in (37, 39):
        raise ValueError(
            f"DI response length mismatch: expected 37 or 39 bytes, got {len(data)}"
        )
    if data[0] != 0xBB or data[2] != 0x01:
        raise ValueError("Invalid DI response header")
    card_id = data[1]
    nonc = data[3] | (data[4] << 8)
    debounce = []

    # Device reads have been observed both with and without the 2 filler bytes
    # that are present in the write packet, so parse either form safely.
    off = 7 if len(data) >= 39 and data[5] == 0x00 and data[6] == 0x00 else 5
    if len(data) < off + 32:
        raise ValueError(
            f"DI response payload too short for debounce values: expected at least "
            f"{off + 32} bytes, got {len(data)}"
        )
    for _ in range(16):
        debounce.append(data[off] | (data[off + 1] << 8))
        off += 2
    return {"card_id": card_id, "nonc": nonc, "debounce": debounce}
