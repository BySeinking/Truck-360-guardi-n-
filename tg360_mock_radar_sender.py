#!/usr/bin/env python3
# =============================================================================
# Truck 360 Guardian (TG360) — Sistema de Mitigación de Colisiones
# Versión: 1.0
# Archivo: tg360_mock_radar_sender.py
#
# Simulador independiente de radar: empaqueta tramas binarias RadarFrame
# (según el layout definido en tg360_bus_types.hpp / Documento Técnico 1) y
# las transmite por UDP hacia el Módulo 1. Permite ver el módulo de
# ingestión funcionando en tiempo real sin necesitar hardware de radar.
#
# Uso:
#   python3 tg360_mock_radar_sender.py --host 127.0.0.1 --port 45001 --rate 20
#
# Autor / Propiedad: José Eduardo Beltrán Palacios — Todos los derechos
# reservados.
# =============================================================================
import argparse
import math
import socket
import struct
import time

# --- Layout binario (debe coincidir exactamente con RadarTarget/RadarFrame) --
# RadarTarget: id(u32) + 5 floats = 24 bytes útiles, alineado a 16 -> 32 bytes
# RadarFrame:  timestamp_ns(u64) + sequence_id(u32) + num_targets(u16) +
#              sensor_id(u16) + targets[64]

RADAR_TARGET_FORMAT = "<Ifffff"          # id, dx, dy, vel_rel, accel_rel, confidence
RADAR_TARGET_PACKED_SIZE = struct.calcsize(RADAR_TARGET_FORMAT)
RADAR_TARGET_ALIGNED_SIZE = 32           # alignas(16) redondea la estructura a 32 bytes

FRAME_HEADER_FORMAT = "<QIHH"            # timestamp_ns, sequence_id, num_targets, sensor_id
FRAME_HEADER_SIZE = struct.calcsize(FRAME_HEADER_FORMAT)

MAX_TARGETS = 64


def build_target_bytes(target_id: int, distance_x: float, distance_y: float,
                        relative_velocity: float, relative_accel: float,
                        confidence: float) -> bytes:
    packed = struct.pack(RADAR_TARGET_FORMAT, target_id, distance_x, distance_y,
                          relative_velocity, relative_accel, confidence)
    # Relleno hasta el tamaño alineado real de la estructura en C++.
    return packed.ljust(RADAR_TARGET_ALIGNED_SIZE, b"\x00")


def build_frame_bytes(sequence_id: int, sensor_id: int, targets: list) -> bytes:
    timestamp_ns = time.time_ns()
    num_targets = len(targets)

    header = struct.pack(FRAME_HEADER_FORMAT, timestamp_ns, sequence_id,
                          num_targets, sensor_id)

    payload = bytearray()
    for i in range(MAX_TARGETS):
        if i < num_targets:
            payload += build_target_bytes(*targets[i])
        else:
            payload += bytes(RADAR_TARGET_ALIGNED_SIZE)  # objetivos vacíos

    return header + bytes(payload)


def make_synthetic_target(index: int, elapsed_s: float) -> tuple:
    # Un objeto que se aproxima de forma oscilante, sólo para tener datos
    # visualmente interesantes en las pruebas.
    distance_x = max(2.0, 40.0 - elapsed_s * 3.0 + math.sin(elapsed_s + index) * 2.0)
    distance_y = math.sin(elapsed_s * 0.5 + index) * 1.5
    relative_velocity = -3.0
    relative_accel = 0.0
    confidence = 0.9
    return (index + 1, distance_x, distance_y, relative_velocity, relative_accel, confidence)


def main():
    parser = argparse.ArgumentParser(description="Simulador de radar TG360 (Módulo 1)")
    parser.add_argument("--host", default="127.0.0.1", help="IP destino del Módulo 1")
    parser.add_argument("--port", type=int, required=True, help="Puerto UDP del Módulo 1")
    parser.add_argument("--rate", type=float, default=20.0, help="Tramas por segundo (Hz)")
    parser.add_argument("--sensor-id", type=int, default=0, choices=[0, 1, 2],
                         help="0=Frontal, 1=Izq, 2=Der")
    parser.add_argument("--targets", type=int, default=3, help="Cantidad de objetos simulados")
    parser.add_argument("--corrupt-every", type=int, default=0,
                         help="Si > 0, envía una trama corrupta cada N tramas (para probar rechazo)")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period_s = 1.0 / args.rate
    sequence_id = 0
    start = time.monotonic()

    print(f"Enviando tramas simuladas a {args.host}:{args.port} a {args.rate} Hz "
          f"(Ctrl+C para detener)")

    try:
        while True:
            elapsed = time.monotonic() - start

            if args.corrupt_every > 0 and sequence_id % args.corrupt_every == 0 and sequence_id > 0:
                # Trama deliberadamente corta/corrupta para ejercitar el
                # camino de rechazo por validación estructural del Módulo 1.
                frame_bytes = b"\x00" * 4
            else:
                targets = [make_synthetic_target(i, elapsed) for i in range(args.targets)]
                frame_bytes = build_frame_bytes(sequence_id, args.sensor_id, targets)

            sock.sendto(frame_bytes, (args.host, args.port))
            sequence_id = (sequence_id + 1) & 0xFFFFFFFF
            time.sleep(period_s)
    except KeyboardInterrupt:
        print("\nDetenido por el usuario.")
    finally:
        sock.close()


if __name__ == "__main__":
    main()
