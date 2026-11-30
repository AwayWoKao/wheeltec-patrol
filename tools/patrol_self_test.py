from wheeltec_patrol.map_store import MapStore
from wheeltec_patrol.protocol import MessageAssembler, ProtocolError, encode_message


def main():
    payload = {
        'command': 'start_patrol',
        'points': [{'x': index, 'y': -index} for index in range(12)],
    }
    chunks = encode_message(payload, 42, mtu=48)
    assembler = MessageAssembler()
    assert assembler.add(chunks[-1]) is None
    assert assembler.add(chunks[-1]) is None
    result = None
    for chunk in chunks[:-1]:
        result = assembler.add(chunk) or result
    assert result == (42, payload)

    damaged = bytearray(encode_message({'command': 'cancel'}, 8, mtu=64)[0])
    damaged[-1] ^= 1
    try:
        MessageAssembler().add(damaged)
    except ProtocolError:
        pass
    else:
        raise AssertionError('Damaged payload was not rejected')

    map_info = MapStore('maps').list_maps()[0]
    assert (map_info['width'], map_info['height']) == (452, 226)
    print('protocol/map self-test: PASS')


if __name__ == '__main__':
    main()
