#!/usr/bin/python
import subprocess

try:
    print("Fixing pin 31...")
    subprocess.run(["sudo", "busybox", "devmem", "0x2430070", "w", "0x8"], capture_output=True, text=True)
    print("Fixing pin 33...")
    subprocess.run(["sudo", "busybox", "devmem", "0x2434040", "w", "0x4"], capture_output=True, text=True)
    print("Fixing pin 35...")
    subprocess.run(["sudo", "busybox", "devmem", "0x24340A0", "w", "0x1006"], capture_output=True, text=True)
    print("Fixing pin 37...")
    subprocess.run(["sudo", "busybox", "devmem", "0x243D048", "w", "0x5"], capture_output=True, text=True)
    print("Done!")
except:
    print("PLEASE RUN WITH SUDO LMFAO")
