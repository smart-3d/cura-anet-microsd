"""Heatshrink LZSS encoder for Marlin's compressed binary file transfer.

The stream format matches heatshrink_decoder in Marlin: MSB-first bits, a 1-bit
tag, then either a literal byte or a backreference of (offset - 1, length - 1)
in window_bits and lookahead_bits. The decoder window starts empty, so matches
never reach before the first byte. Trailing pad bits are zero and decode as an
incomplete backreference, which the decoder ignores.
"""

MIN_MATCH = 2  # A 13-bit backreference beats two 9-bit literals.


def encode(data, window_bits=8, lookahead_bits=4):
    if not 4 <= window_bits <= 15 or not 3 <= lookahead_bits < window_bits:
        raise ValueError("Unsupported heatshrink parameters.")
    data = bytes(data)
    window = 1 << window_bits
    max_length = 1 << lookahead_bits
    tag_shift = window_bits + lookahead_bits
    size = len(data)
    out = bytearray()
    bits = 0
    bit_count = 0
    position = 0
    while position < size:
        limit = min(max_length, size - position)
        best_length = best_offset = 0
        if limit >= MIN_MATCH:
            low = max(0, position - window)
            length = MIN_MATCH
            while length <= limit:
                # The source may overlap the bytes being encoded, as in the decoder.
                source = data.rfind(data[position:position + length], low, position + length - 1)
                if source < 0:
                    break
                while length < limit and data[source + length] == data[position + length]:
                    length += 1
                best_length, best_offset = length, position - source
                length += 1
        if best_length:
            bits = (bits << (1 + tag_shift)) | ((best_offset - 1) << lookahead_bits) | (best_length - 1)
            bit_count += 1 + tag_shift
            position += best_length
        else:
            bits = (bits << 9) | 0x100 | data[position]
            bit_count += 9
            position += 1
        while bit_count >= 8:
            bit_count -= 8
            out.append((bits >> bit_count) & 0xFF)
        bits &= (1 << bit_count) - 1
    if bit_count:
        out.append((bits << (8 - bit_count)) & 0xFF)
    return bytes(out)


def decode(packed, window_bits=8, lookahead_bits=4):
    """Reference decoder used to check every encoded job before it is sent."""
    packed = bytes(packed) + b"\0\0\0"
    total = (len(packed) - 3) * 8
    out = bytearray()
    position = 0

    def read(count):
        nonlocal position
        if position + count > total:
            return None
        byte = position >> 3
        chunk = int.from_bytes(packed[byte:byte + 3], "big")
        value = (chunk >> (24 - (position & 7) - count)) & ((1 << count) - 1)
        position += count
        return value

    while True:
        tag = read(1)
        if tag is None:
            break
        if tag:
            literal = read(8)
            if literal is None:
                break
            out.append(literal)
            continue
        index = read(window_bits)
        count = None if index is None else read(lookahead_bits)
        if count is None:
            break
        offset, length = index + 1, count + 1
        if offset > len(out):
            raise ValueError("Backreference before the start of the stream.")
        for _ in range(length):
            out.append(out[-offset])
    return bytes(out)
