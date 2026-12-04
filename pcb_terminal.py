# Run this to check the BLE connection and stream EEG data from the Soft NeuroKit PCB. 
# This is a replace for the mobile app in case the mobile app is not available. 
# It is a simple terminal interface that allows you to start and stop streaming EEG data from the Soft NeuroKit PCB.
# Since the PCB BLE is advertising "Soft NeuroKit PCB" this terminal will automatically connect to the PCB when the power is on.

import asyncio
import struct
import time
import msvcrt

from bleak import BleakScanner, BleakClient

DEVICE_NAME = "Soft NeuroKit"

sample_count = 0
start_time = None
streaming = False

PRINT_INTERVAL = 5


def notification_handler(sender, data):
    global sample_count, start_time

    if not streaming:
        return

    if len(data) != 8:
        print(f"Invalid packet: {data.hex()}")
        return

    # Big-endian signed 32-bit integers
    ch3, ch4 = struct.unpack(">ii", data)

    if start_time is None:
        start_time = time.monotonic()

    sample_count += 1

    elapsed = time.monotonic() - start_time
    rate = (sample_count - 1) / elapsed if elapsed > 0 else 0

    # Reduce terminal printing overhead
    if sample_count % PRINT_INTERVAL == 0:
        print(
            f"Sample={sample_count:06d} | "
            f"CH3={ch3:7d} uV | "
            f"CH4={ch4:7d} uV | "
            f"Rate={rate:.2f} SPS"
        )


async def main():
    global streaming, sample_count, start_time

    print("Scanning for Soft NeuroKit...")

    device = await BleakScanner.find_device_by_name(
        DEVICE_NAME, timeout=20.0
    )

    if device is None:
        print("Soft NeuroKit not found.")
        return

    async with BleakClient(device) as client:

        print("Connected to Soft NeuroKit.")

        characteristics = []

        for service in client.services:
            for char in service.characteristics:
                if "notify" in char.properties:
                    characteristics.append(char)

        if not characteristics:
            print("No notification characteristic found.")
            return

        for i, char in enumerate(characteristics):
            print(f"{i}: {char.uuid}")

        if len(characteristics) == 1:
            selected = characteristics[0]
        else:
            index = int(input("Select EEG characteristic: "))
            selected = characteristics[index]

        print("\n===== Soft NeuroKit Terminal =====")
        print("[S] Start streaming")
        print("[K] Stop streaming")
        print("[Q] Disconnect and exit")
        print("==================================")

        try:
            while client.is_connected:

                if msvcrt.kbhit():

                    key = msvcrt.getwch().lower()

                    if key == "s":

                        if not streaming:

                            sample_count = 0
                            start_time = None
                            streaming = True

                            try:
                                await client.start_notify(
                                    selected,
                                    notification_handler
                                )
                            except Exception:
                                streaming = False
                                raise

                            print("\n[START] Streaming started.")

                        else:
                            print("\nAlready streaming.")

                    elif key == "k":

                        if streaming:

                            await client.stop_notify(selected)
                            streaming = False

                            print("\n[STOP] Streaming stopped.")
                            print(f"Total samples: {sample_count}")
                            print("BLE connection maintained.")

                        else:
                            print("\nAlready stopped.")

                    elif key == "q":

                        print("\nDisconnecting...")
                        break

                await asyncio.sleep(0.01)

        finally:
            if streaming and client.is_connected:
                await client.stop_notify(selected)

            streaming = False

    print("PCB disconnected.")


try:
    asyncio.run(main())

except KeyboardInterrupt:
    print("\nProgram terminated.")
