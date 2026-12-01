"""Robot setting values: float or integer, text <-> uint32 bits, value checks."""
import math
import re
import struct
from decimal import Decimal
from pathlib import Path

MAX_KEY_LENGTH = 15  # NVS key limit, robot rejects longer keys

FLOAT_KEYS = set()


def load_float_keys(default_config):
    """Keys stored as float bits in robot/main/ConfigurationReader/defaultConfig.hh."""
    try:
        text = Path(default_config).read_text()
    except OSError:
        print(f"WARN  {default_config} not found, float settings equal to 0 are shown as integers")
        return
    FLOAT_KEYS.update(re.findall(r'\{"(\w+)",\s*std::bit_cast', text))


def is_float(key, bits):
    if key in FLOAT_KEYS:
        return True
    return bits >= (1 << 23)  # key not in defaultConfig: small numbers are integers, floats have big bits


def bits_to_float(bits):
    return struct.unpack("<f", struct.pack("<I", bits))[0]


def float_to_bits(value):
    return struct.unpack("<I", struct.pack("<f", value))[0]


def format_value(key, bits):
    """Text shown in the text box: shortest text that gives the same float32 back."""
    if not is_float(key, bits):
        return str(bits)
    value = bits_to_float(bits)
    for digits in range(1, 10):
        text = f"{value:.{digits}g}"
        if float_to_bits(float(text)) == bits:
            return format(Decimal(text), "f")  # 2500 instead of 2.5e+03
    return repr(value)


def parse_value(key, bits, text):
    """New value as uint32 bits, or raises ValueError with a message for the user."""
    text = text.strip()
    if is_float(key, bits):
        try:
            value = float(text)
        except ValueError:
            raise ValueError(f"{key}: '{text}' is not a number")
        if not math.isfinite(value) or abs(value) > 3.4e38:
            raise ValueError(f"{key}: '{text}' is out of float range")
        return float_to_bits(value)
    if not re.fullmatch(r"\d+", text):
        raise ValueError(f"{key}: '{text}' is not a non-negative integer")
    value = int(text)
    if value > 0xFFFFFFFF:
        raise ValueError(f"{key}: '{text}' is bigger than uint32")
    return value
