# Relaybot

## Build the Nano firmware with Docker

With Docker Desktop running in Linux container mode, run this from the project root:

```powershell
docker buildx build --output "type=local,dest=.pio/docker" .
```

The build exports `firmware.hex` and `firmware.elf` to `.pio/docker`. Use PlatformIO on Windows for USB upload, and run the Python tools on Windows to access the Bluetooth COM port.
