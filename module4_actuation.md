# TG360 — Módulo 4: Máquina de Estados de Actuación y HMI

**Versión: 1.0**

Gobierna la máquina de estados de actuación completa: HMI incremental en
Zona Amarilla, frenado autónomo de autoridad máxima en Zona Roja,
enclavamiento de freno de estacionamiento, seguridad pasiva, y anulación
manual del conductor con protección anti-pánico.

## Grafo de estados

Ver diagrama Mermaid completo en
[`docs/ARCHITECTURE.md`](ARCHITECTURE.md#máquina-de-estados-del-módulo-4-referencia-rápida)
y, con notas extendidas por transición, directamente en el Doxygen del
[`.hpp`](../src/module4_actuation/tg360_module4_actuation_state_machine.hpp).

## Puntos de diseño más relevantes

- **Histéresis temporal en Zona Roja**: además de la histéresis de umbral
  (2.5s / 3.0s), se exige un tiempo mínimo de permanencia
  (`red_min_dwell_seconds`) antes de poder salir por la vía normal, con
  una válvula de escape (`red_emergency_escape_ttc`) que permite salir de
  inmediato solo si el TTC sube muy por encima incluso de ese umbral.
- **Anti-Panic Override Abort**: si durante una anulación manual aparece
  una amenaza *nueva* (ID distinto) en Zona Roja o Amarilla, la supresión
  se cae automáticamente y la protección se reactiva en el mismo ciclo —
  sin esperar intervención externa.
- **Watchdog de tiempo real**: mide tiempo real de pared
  (`std::chrono::steady_clock`, interno, independiente del timestamp
  externo) entre invocaciones de `tick()`, y detecta por separado si el
  reloj externo (PTP) parece congelado. Ante cualquiera de las dos
  condiciones, transiciona a `FaultDegraded`.
- **Enclavamiento permanente**: `ParkBrakeLocked`, `PassiveSafetyActivated`
  y `FaultDegraded` nunca regresan solos a `Idle`. Requieren
  `reset_to_idle(ResetAuthorization)`, que exige declarar explícitamente
  el origen de la autorización (ciclo de ignición o técnico de servicio).
- **Interfaz de actuadores con verificación de eco**: todos los métodos de
  `PhysicalActuatorInterface` retornan `bool` (confirmación de hardware);
  las fallas en canales críticos (frenado autónomo, seguridad pasiva,
  freno de estacionamiento) se cuentan por separado de las cosméticas.

## Cambios de API a tener en cuenta al integrar

- `PhysicalActuatorInterface`: todos los métodos ahora retornan `bool`
  (antes `void`).
- `reset_to_idle()` ahora requiere un parámetro `ResetAuthorization`.

## Archivos

- [`tg360_module4_actuation_state_machine.hpp`](../src/module4_actuation/tg360_module4_actuation_state_machine.hpp) / `.cpp`
