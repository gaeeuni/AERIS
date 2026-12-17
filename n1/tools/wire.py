"""COBS and CRC framing for AERIS PC UART messages."""

import binascii
import struct

MAGIC = 0x34375241


def cobs_encode(raw):
    encoded = bytearray(b'\x00')
    code_index = 0
    code = 1
    for byte in raw:
        if byte == 0:
            encoded[code_index] = code
            code_index = len(encoded)
            encoded.append(0)
            code = 1
        else:
            encoded.append(byte)
            code += 1
            if code == 255:
                encoded[code_index] = code
                code_index = len(encoded)
                encoded.append(0)
                code = 1
    encoded[code_index] = code
    return bytes(encoded) + b'\x00'


def cobs_decode(data):
    decoded = bytearray()
    index = 0
    while index < len(data):
        code = data[index]
        end = index + code
        if code == 0 or end > len(data):
            raise ValueError("Invalid COBS block length")
        block = data[index + 1:end]
        if 0 in block:
            raise ValueError("Zero byte inside a COBS block")
        decoded.extend(block)
        index = end
        if index < len(data) and code != 255:
            decoded.append(0)
    return bytes(decoded)


def pack(kind, token, sequence, words=()):
    payload = struct.pack(f'<{len(words)}I', *words)
    raw = struct.pack('<5I', MAGIC, kind, token, sequence, len(payload)) + payload
    return cobs_encode(raw + struct.pack('<H', binascii.crc_hqx(raw, 0xFFFF)))


def unpack(wire):
    if not wire.endswith(b'\0') or len(wire) > 120:
        raise ValueError("Invalid frame length or delimiter")
    raw = cobs_decode(wire[:-1])
    if len(raw) < 22 or binascii.crc_hqx(raw[:-2], 0xFFFF) != struct.unpack('<H', raw[-2:])[0]:
        raise ValueError("Invalid frame CRC")
    magic, kind, token, sequence, length = struct.unpack('<5I', raw[:20])
    if magic != MAGIC or length > 96 or length % 4 or len(raw) != 22 + length:
        raise ValueError("Invalid AERIS frame header")
    return kind, token, sequence, struct.unpack(f'<{length // 4}I', raw[20:-2])

