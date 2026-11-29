"""Choose LZ77 tokens by bit cost for the firmware startup decoder."""
from collections import defaultdict


def fixed_symbol(symbol):
    if symbol < 144:
        return 48 + symbol, 8
    if symbol < 256:
        return 400 + symbol - 144, 9
    if symbol < 280:
        return symbol - 256, 7
    return 192 + symbol - 280, 8


def encode(data):
    lengths = [None] * 3
    for index in range(28):
        extra = max(0, (index >> 2) - 1)
        lengths.extend((257 + index, extra, value) for value in range(1 << extra))
    lengths[258] = (285, 0, 0)
    distances = [None]
    for index in range(30):
        extra = max(0, (index >> 1) - 1)
        distances.extend((index, extra, value) for value in range(1 << extra))
    length_cost = [0, 0, 0] + [fixed_symbol(sym)[1] + n for sym, n, _ in lengths[3:]]
    previous = [-1] * len(data)
    heads = defaultdict(lambda: -1)
    for i in range(len(data) - 2):
        key = data[i:i+3]
        previous[i] = heads[key]
        heads[key] = i
    cost = [0] * (len(data) + 1)
    token = [(1, 0)] * len(data)
    for i in reversed(range(len(data))):
        best = fixed_symbol(data[i])[1] + cost[i+1]
        j, longest = previous[i], 2
        limit = min(258, len(data) - i)
        while j >= 0 and i-j <= 32768 and longest < limit:
            if data[j+longest] == data[i+longest]:
                n = 3
                while n < limit and data[j+n] == data[i+n]:
                    n += 1
                distance_cost = 5 + distances[i-j][1]
                for size in range(longest+1, n+1):
                    bits = length_cost[size] + distance_cost + cost[i+size]
                    if bits < best:
                        best, token[i] = bits, (size, i-j)
                longest = max(longest, n)
            j = previous[j]
        cost[i] = best
    out = bytearray()
    register, count = 3, 3  # BFINAL=1, BTYPE=01
    def write(value, n):
        nonlocal register, count
        register |= value << count
        count += n
        while count >= 8:
            out.append(register & 255)
            register >>= 8
            count -= 8
    def huffman(value, n):
        for bit in reversed(range(n)):
            write((value >> bit) & 1, 1)
    i = 0
    while i < len(data):
        size, back = token[i]
        if not back:
            huffman(*fixed_symbol(data[i]))
        else:
            sym, n, value = lengths[size]
            huffman(*fixed_symbol(sym))
            write(value, n)
            sym, n, value = distances[back]
            huffman(sym, 5)
            write(value, n)
        i += size
    huffman(*fixed_symbol(256))
    if count:
        out.append(register)
    return bytes(out)
