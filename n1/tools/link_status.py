"""Read N1 or N2 STATUS over the PC USB serial port."""

import argparse
import json
import secrets

from wire import pack, unpack


STATUS = 46
STATUS_REPLY = 47
FIELDS = (
    "role", "revision", "session_token", "sequence", "source", "stream_enabled",
    "fault", "done", "rx1_errors", "rx2_errors", "pc_tx_errors", "rx3_errors",
    "stack_min_words", "heap_min_bytes", "capability",
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM3")
    args = parser.parse_args()

    import serial

    token = secrets.randbelow(0xFFFFFFFF) + 1
    request = pack(STATUS, token, 1)
    with serial.Serial(args.port, 460800, timeout=0.5, write_timeout=0.5) as port:
        port.reset_input_buffer()
        if port.write(request) != len(request):
            raise RuntimeError("Incomplete STATUS request")
        kind, reply_token, sequence, words = unpack(port.read_until(b"\0", 120))

    if (kind, reply_token, sequence) != (STATUS_REPLY, token, 1) or len(words) != len(FIELDS):
        raise RuntimeError("Unexpected STATUS response")
    print(json.dumps(dict(zip(FIELDS, words)), indent=2))


if __name__ == "__main__":
    main()
