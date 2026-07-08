# Pruebas de integración

`test_full_integration.cpp` conecta los 6 módulos con sus buses reales
(no mocks de los buses, solo de las interfaces de hardware: actuadores,
almacenamiento, uplink, HSM) e inyecta una trama de radar sintética que
representa un objeto en colisión inminente. Verifica que:

1. Los 6 módulos se construyen y enlazan sin errores de tipos.
2. El Módulo 6 produce telemetría ambiental consumible por los Módulos 2 y 3.
3. El Módulo 2 valida y emite el objetivo tras suficiente persistencia.
4. El Módulo 3 calcula el TTC y clasifica Zona Roja.
5. El Módulo 4 reacciona entrando en `RedEmergency`.
6. El Módulo 5 recibe el disparo de caja negra correspondiente.

Es la única prueba que se versiona en el repositorio (las pruebas
unitarias por módulo, escritas durante el desarrollo de cada mejora, no
se incluyeron aquí para mantener el repositorio enfocado — ver el
histórico de PRs/commits si se necesitan como referencia).

```bash
cd build
ctest --output-on-failure
# o directamente:
./tg360_integration_test
```
