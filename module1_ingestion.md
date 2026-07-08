# TG360 — Módulo 1: Ingestión de Red Ethernet UDP

**Versión: 1.0**

Recibe tramas binarias del radar por UDP, valida su estructura, detecta
pérdida de paquetes por número de secuencia, y las deposita en el
`RadarFrameBus` para el Módulo 2. Único punto de entrada de datos externos
al sistema — por eso concentra la mayor parte del blindaje de seguridad de
entrada del proyecto.

## Flujo de datos

```mermaid
flowchart TD
    A[Socket UDP] --> B["wait_readable() — poll(), no bloqueante"]
    B -->|datos disponibles| C[receive]
    C --> D{"bytes >= cabecera minima?"}
    D -->|No| E[Rechazado: malformado]
    D -->|Si| F["validate_frame_structure()<br/>rango + NaN/Inf"]
    F -->|Invalido| E
    F -->|Valido| G["¿simulation_mode?"]
    G -->|Si| H["timestamp_ns = steady_clock"]
    G -->|No| I["timestamp_ns = PTP hardware"]
    H --> J[push a RadarFrameBus]
    I --> J
```

## Piezas clave

- **`ISocketWrapper`** (`tg360_socket_wrapper.hpp`): abstracción pura del
  socket, con `PosixUdpSocketWrapper` como implementación real. Permite
  inyectar un doble de prueba en CI/CD sin necesitar una interfaz de red
  real — motivación original de esta abstracción.
- **Modo no bloqueante + `poll()`**: evita gastar ciclos de CPU
  esperando datos, y permite apagar el módulo sin esperar un timeout de
  socket.
- **`simulation_mode`**: inyecta un timestamp vía `steady_clock` cuando no
  hay hardware PTP disponible (pruebas de escritorio / CI). **Importante**:
  si se usa junto al Módulo 3, hay que desactivar
  `TTCCoreConfig::enable_latency_validation`, porque `steady_clock` no es
  comparable con la época que espera esa validación (ver
  [ARCHITECTURA](ARCHITECTURE.md#limitaciones-conocidas-y-honestas)).
- **`compute_diagnostics()`**: PPS, Mbps y % de descarte, calculados bajo
  demanda a partir de contadores atómicos (sin coste en el bucle crítico).

## Herramienta de prueba

[`tools/tg360_mock_radar_sender.py`](../tools/tg360_mock_radar_sender.py)
simula un radar enviando tramas UDP binarias reales (mismo layout que
`RadarFrame`), incluyendo un modo de inyección de tramas corruptas
(`--corrupt-every N`) para ejercitar el camino de rechazo por validación
estructural.

```bash
python3 tools/tg360_mock_radar_sender.py --port 45010 --rate 20 --targets 3
```

## Archivos

- [`tg360_module1_udp_ingestion.hpp`](../src/module1_ingestion/tg360_module1_udp_ingestion.hpp) / `.cpp`
- [`tg360_socket_wrapper.hpp`](../src/module1_ingestion/tg360_socket_wrapper.hpp) / `.cpp`
