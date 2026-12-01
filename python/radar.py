import argparse
import math
from time import monotonic

import matplotlib.pyplot as plt
import serial
from serial.tools import list_ports


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("port", nargs="?", help="Serial port, for example COM7 for Bluetooth")
    args = parser.parse_args()

    porte = sorted(list_ports.comports())
    disponibili = ", ".join(f"{porta.device} ({porta.description})" for porta in porte)
    if args.port is None and len(porte) != 1:
        parser.error(f"Specify the serial port. Detected ports: {disponibili or 'none'}")

    nome_porta = args.port or porte[0].device
    try:
        collegamento = serial.Serial(nome_porta, 9600, timeout=0)
    except serial.SerialException as errore:
        causa = errore.__context__
        if isinstance(causa, PermissionError) or "PermissionError" in str(errore):
            parser.exit(1, f"Access denied on {nome_porta}. Close the PlatformIO serial monitor "
                        "and any other programs using this port, then try again.\n")
        parser.exit(1, f"Could not open {nome_porta}. "
                    f"Detected ports: {disponibili or 'none'}.\n{errore}\n")

    with collegamento as nano:
        mostra_radar(nano)


def mostra_radar(nano):
    # Keep the latest valid measurement for each angle.
    punti_per_angolo = {}
    buffer = bytearray()
    ultimo_dato = None
    ultima_lettura = None
    messaggio = ""

    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(projection="3d")
    stato = fig.text(0.05, 0.95, "", va="top")
    ax.set(zlim=(-15, 15))
    ax.set(xlabel="Side to side (cm)", ylabel="Forward (cm)", zlabel="Height (cm)")
    ax.set_box_aspect((2, 1, 0.25))
    ax.view_init(elev=55, azim=-75)
    ax.scatter(0, 0, 0, color="red", label="Sensor")
    (nuvola,) = ax.plot([], [], [], ".", color="tab:cyan", markersize=9)
    ax.legend()

    def aggiorna():
        nonlocal ultimo_dato, ultima_lettura, messaggio
        try:
            dati = nano.read(min(nano.in_waiting, 4096))
        except serial.SerialException:
            stato.set_text(f"{nano.port} | Connection lost. Restart the radar.")
            timer.stop()
            fig.canvas.draw_idle()
            return
        ora = monotonic()
        if dati:
            ultimo_dato = ora
        buffer.extend(dati)
        righe = buffer.split(b"\n")
        buffer[:] = righe.pop()  # Keep any partial line for the next read.
        if len(buffer) > 4096:
            buffer.clear()

        for riga in righe:
            campi = riga.decode("ascii", errors="replace").strip().split(",")
            if len(campi) != 3 or campi[0] != "RADAR":
                continue

            try:
                angolo = int(campi[1])
                if campi[2] == "NO_ECHO":
                    punti_per_angolo.pop(angolo, None)
                    ultima_lettura = ora
                    messaggio = f"{angolo}° | No echo"
                    continue
                distanza = float(campi[2])
            except ValueError:
                continue

            if not 0 <= angolo <= 180 or not math.isfinite(distanza) or distanza < 0:
                continue
            ultima_lettura = ora
            messaggio = f"{angolo}° | {distanza:.1f} cm"
            # At 90 degrees the sensor points straight ahead.
            direzione = math.radians(angolo - 90)
            x = -distanza * math.sin(direzione)
            y = distanza * math.cos(direzione)
            punti_per_angolo[angolo] = (x, y, 0.0)

        if ultimo_dato is None:
            stato.set_text(f"{nano.port} | Waiting for serial data")
        elif ora - ultimo_dato > 3:
            stato.set_text(f"{nano.port} | No data in the last 3 seconds")
        elif ultima_lettura is None or ora - ultima_lettura > 3:
            stato.set_text(f"{nano.port} | Data received, but no valid RADAR readings")
        else:
            stato.set_text(f"{nano.port} | {messaggio} | {len(punti_per_angolo)} points")
        punti = list(punti_per_angolo.values())
        distanza_max = max((math.hypot(x, y) for x, y, _ in punti), default=0)
        limite = max(80, 20 * math.ceil((distanza_max + 5) / 20))
        ax.set(xlim=(-limite, limite), ylim=(0, limite))
        x, y, z = zip(*punti) if punti else ([], [], [])
        nuvola.set_data_3d(x, y, z)
        fig.canvas.draw_idle()

    timer = fig.canvas.new_timer(interval=50)
    timer.add_callback(aggiorna)
    timer.start()
    aggiorna()
    plt.show()
    timer.stop()


if __name__ == "__main__":
    main()
