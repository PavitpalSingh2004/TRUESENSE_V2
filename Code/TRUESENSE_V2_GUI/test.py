"""
Minimal FTDI Channel B UART bring-up test.

Opens physical Channel B (index 1) as an async UART and repeatedly
writes a test string, so you can probe the TX pin with a scope and
confirm you're actually seeing pulses / correct baud/framing.

Nothing fancy - no threads, no queues, no GUI. Just open, configure,
write, loop.
"""

import time
import ftd2xx as ftdi

BAUD = 115200
TEST_STRING = b"START\n"
PERIOD_SEC = 0.5   # time between writes


def main():
    devices = ftdi.listDevices()
    print(f"FTDI devices found: {devices}")

    if not devices or len(devices) < 2:
        print("ERROR: need at least 2 FTDI channels enumerated (got fewer). "
              "Check the board is powered and USB-recognized.")
        return

    # index 1 == physical Channel B on your board
    dev = ftdi.open(1)
    print("Opened device index 1 (Channel B)")

    try:
        dev.resetDevice()

        # IMPORTANT: force bit mode back to reset/UART. If this channel was
        # previously run in synchronous FIFO mode (0x40), that setting can
        # stick until explicitly cleared - resetDevice() alone doesn't
        # reliably do it, and you'd get silent writes with no serial output.
        dev.setBitMode(0x00, 0x00)
        time.sleep(0.01)

        dev.setBaudRate(BAUD)
        dev.setDataCharacteristics(8, 0, 0)   # 8 data bits, 1 stop, no parity
        dev.setFlowControl(ftdi.defines.FLOW_NONE, 0, 0)
        dev.setDtr()
        dev.setRts()
        dev.purge(ftdi.defines.PURGE_RX | ftdi.defines.PURGE_TX)

        print(f"Configured UART @ {BAUD} baud, 8N1. Writing {TEST_STRING!r} "
              f"every {PERIOD_SEC}s. Ctrl+C to stop.")

        count = 0
        while True:
            written = dev.write(TEST_STRING)
            count += 1
            if count % 200 == 0:
                print(f"[{count}] wrote {written} bytes -> {TEST_STRING!r}")

            n = dev.getQueueStatus()
            if n > 0:
                resp = dev.read(n)
                print(f"    RX: {resp!r}")

            # no sleep - keep the line continuously busy so a scope
            # trigger has something to catch at any timebase

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        dev.close()
        print("Device closed.")


if __name__ == "__main__":
    main()