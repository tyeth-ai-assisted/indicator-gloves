"""Exercise the v1 GATT contract and short-disconnect replay with bleak."""
import asyncio
import secrets
import struct

from bleak import BleakClient, BleakScanner

SERVICE = "9a21f100-fb67-48e1-a035-cc7907acb031"
TX = SERVICE.replace("f100", "f101")
CONTROL = SERVICE.replace("f100", "f102")
RECORD = struct.Struct("<IH6hBb")


async def main():
    device = await BleakScanner.find_device_by_filter(
        lambda _, adv: SERVICE in adv.service_uuids, timeout=12)
    if device is None:
        raise RuntimeError("No glove advertising")
    ticket = secrets.token_bytes(8)
    last = b""
    count = dropped = elapsed = 0

    def receive(_, packet):
        nonlocal count, dropped, elapsed, last
        for values in RECORD.iter_unpack(packet):
            us, seq = values[:2]
            if last:
                old_us, old_seq = struct.unpack("<IH", last)
                elapsed += (us - old_us) % 2**32
                dropped += (seq - old_seq - 1) % 65536
            count += 1
            last = struct.pack("<IH", us, seq)

    for phase in range(2):
        before = count
        async with BleakClient(device) as glove:
            await glove.start_notify(TX, receive)
            await glove.write_gatt_char(CONTROL, ticket + last, response=True)
            await asyncio.sleep(8)
            await glove.stop_notify(TX)
        if count == before:
            raise RuntimeError("No samples received")
        print(f"phase {phase+1}, {count} records, {dropped} missing, "
              f"{(count-1)*1e6/max(1,elapsed):.1f} Hz")
        if phase == 0:
            await asyncio.sleep(1)
    if dropped:
        raise RuntimeError("Stream or replay gap")


if __name__ == "__main__":
    asyncio.run(main())
