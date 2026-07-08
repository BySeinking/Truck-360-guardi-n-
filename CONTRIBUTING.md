# Contribuir a TG360

Gracias por tu interés en este proyecto. Antes de nada, una aclaración
importante: este repositorio se publica bajo **todos los derechos
reservados** (ver [`LICENSE`](LICENSE)), no bajo una licencia de código
abierto tipo MIT o Apache. Eso condiciona cómo funcionan las
contribuciones aquí:

## Qué sí es bienvenido

- **Issues**: reportar bugs, errores de diseño, huecos de seguridad, o
  preguntas técnicas sobre las decisiones de arquitectura.
- **Discusiones**: propuestas de mejora, revisión de la lógica de los
  documentos técnicos, sugerencias de nuevas mejoras por módulo.
- **Pull Requests de corrección**: si encontrás un bug real (por ejemplo,
  un caso límite no cubierto en la histéresis de algún módulo), un PR con
  el fix y una prueba que lo demuestre es bienvenido.

## Qué implica enviar un Pull Request

Dado que el proyecto no tiene una licencia de código abierto, cualquier
código que envíes en un PR y que sea aceptado se entiende cedido al
propietario del repositorio bajo los mismos términos que el resto del
código (todos los derechos reservados), salvo que se acuerde explícitamente
lo contrario por escrito. Si no estás de acuerdo con esto, por favor abrí
un Issue describiendo el problema en vez de un PR con el fix.

## Estilo de código

- C++17, sin dependencias de terceros, cero asignación dinámica en rutas
  críticas de tiempo real (ver comentarios de cada módulo).
- Cada módulo mantiene su propio `Version: 1.0` en el encabezado del
  archivo; los cambios de comportamiento se documentan como comentarios
  `// Mejora #N` o `// NOTA DE INGENIERIA` inline, no en un CHANGELOG
  separado (por ahora).
- Toda mejora de comportamiento debe venir acompañada de una prueba
  funcional real (no solo compilación) que demuestre el caso que corrige.
  El propio autor ha seguido esta disciplina en cada módulo — ver los
  comentarios de "nota de honestidad de ingeniería" a lo largo del código
  como ejemplo del nivel de rigor esperado.

## Cómo compilar y probar localmente

```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Debug
cmake --build .
ctest --output-on-failure
```

Ver [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) para el mapa completo
del sistema antes de proponer cambios que crucen la frontera entre
módulos (los tipos compartidos viven en `src/common/tg360_bus_types.hpp`
y son el contrato entre módulos: cualquier cambio ahí debe verificarse
contra los 6 módulos, no solo contra el que estás tocando).

## Contacto

José Eduardo Beltrán Palacios — byseinking@gmail.com
