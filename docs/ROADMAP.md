# Roadmap técnico — Robot Digital Twin

Este documento reúne las mejoras aprobadas para las fases 1 a 6. La expansión multi-robot y la gestión de flotas (propuesta 7) quedan expresamente fuera de este alcance.

## Principios

- El backend sigue siendo una simulación virtual; no controla hardware real.
- Cada capacidad debe tener pruebas automatizadas y criterios verificables antes de marcarse como completa.
- ROS 2 y Gazebo son integraciones opcionales, no dependencias para ejecutar la API y el dashboard.
- Mantener compatibilidad de contratos REST/WebSocket o versionarlos cuando haya cambios incompatibles.

## Fase 1 — Estabilización y entrega reproducible

- [ ] Corregir y verificar compilación TypeScript, Vite y Docker Compose desde un checkout limpio.
- [ ] Alinear los proxies HTTP y WebSocket del dashboard con el servicio backend de Compose.
- [ ] Añadir pruebas de integración API–WebSocket para inicio, pausa, reset, navegación, cancelación y errores.
- [ ] Ejecutar en CI: pytest con cobertura, Ruff, MyPy y build de producción frontend.
- [ ] Añadir healthchecks y documentar puertos, variables de entorno y diagnóstico de fallos.
- [ ] Probar instalación local con una versión de Python soportada y dependencias fijadas.

Criterio de aceptación: una instalación limpia levanta API y dashboard con `docker compose up --build`, los checks de CI pasan y la documentación reproduce los mismos pasos.

## Fase 2 — Física del AMR más representativa

- [ ] Separar consignas, velocidades de rueda y velocidades medidas.
- [ ] Añadir límites de aceleración y frenado por rueda, además de saturación de motores.
- [ ] Incorporar un modelo configurable de respuesta del motor (constante de tiempo y límite de esfuerzo/par).
- [ ] Añadir deslizamiento longitudinal y lateral como parámetros reproducibles con semilla.
- [ ] Modelar consumo energético en función de velocidad, giro, aceleración y carga simulada.
- [ ] Exponer parámetros físicos en configuración y documentar unidades SI.
- [ ] Añadir tests de cinemática, saturación, frenado, deriva y consumo.

Criterio de aceptación: escenarios deterministas producen resultados repetibles; los límites físicos nunca se exceden y las métricas se contrastan con casos analíticos sencillos.

## Fase 3 — Navegación autónoma y entorno dinámico

- [ ] Incorporar evitación dinámica que use LiDAR y mantenga separación de seguridad.
- [ ] Mejorar replanificación con cooldown, límite de intentos y motivos observables.
- [ ] Añadir zonas prohibidas y zonas con velocidad máxima configurable.
- [ ] Considerar orientación del robot en el planificador y suavizar waypoints.
- [ ] Detectar y reportar objetivos fuera del mapa, ocupados o inaccesibles.
- [ ] Publicar métricas de longitud de ruta, tiempo, desvío y cantidad de replanificaciones.
- [ ] Crear escenarios de prueba con obstáculos estáticos, dinámicos y pasillos estrechos.

Criterio de aceptación: el robot no atraviesa obstáculos, informa por qué rechaza un objetivo y puede recuperar rutas cuando el entorno cambia.

## Fase 4 — Dashboard profesional y observabilidad

- [ ] Renderizar los rayos LiDAR sobre el mapa con rango y orientación correctos.
- [ ] Añadir mapa de ocupación y leyenda de escala/unidades.
- [ ] Incorporar gráficas temporales de velocidad lineal/angular, batería y estado.
- [ ] Mostrar trayectoria recorrida, ruta planificada y diferencia entre ambas.
- [ ] Añadir panel de parámetros del robot y del escenario.
- [ ] Mostrar eventos, alarmas, colisiones y fallos de navegación.
- [ ] Mejorar exportación de sesiones con metadatos, configuración y versión del esquema.
- [ ] Añadir manejo de desconexión, reconexión, datos inválidos y estados de carga.

Criterio de aceptación: el dashboard puede explicar qué está haciendo el robot, qué perciben sus sensores y por qué cambió o falló una misión.

## Fase 5 — Integración ROS 2 y Gazebo

- [ ] Crear modelo URDF/Xacro del AMR con geometría, ruedas, sensores y marcos.
- [ ] Publicar y consumir LaserScan, Odometry, IMU y TF con convenciones REP-103/105.
- [ ] Añadir puente de comandos opcional y explícitamente deshabilitado por defecto.
- [ ] Sincronizar reloj simulado y marcas temporales.
- [ ] Completar el mundo Gazebo con modelo móvil, colisiones y plugins de sensores.
- [ ] Definir un adaptador de co-simulación y pruebas end-to-end en entorno ROS 2/Gazebo.
- [ ] Documentar versiones compatibles, instalación, launch files y limitaciones.

Criterio de aceptación: un escenario de prueba permite observar el robot en Gazebo y comparar estado/sensores con el gemelo digital. No declarar esta fase completa sin pruebas ejecutadas en un runtime ROS 2/Gazebo.

## Fase 6 — Calidad, seguridad y mantenibilidad

- [ ] Ampliar tests unitarios, integración y regresión para API, WebSocket, física, sensores y navegación.
- [ ] Validar límites, tipos, NaN/Inf, geometrías y tamaños máximos de payload.
- [ ] Añadir logging estructurado con identificadores de evento y misión.
- [ ] Centralizar configuración por variables de entorno y validar al arrancar.
- [ ] Añadir límites de frecuencia/tamaño para operaciones y telemetría.
- [ ] Definir autenticación/autorización antes de cualquier despliegue público o control externo.
- [ ] Versionar los esquemas de telemetría y los formatos de escenarios/sesiones.
- [ ] Documentar arquitectura, decisiones técnicas, amenazas y procedimientos de diagnóstico.

Criterio de aceptación: fallos y entradas inválidas son reproducibles, observables y controlados; las operaciones sensibles no quedan expuestas sin protección.

## Fuera de alcance

- Multi-robot, coordinación de flota, despacho centralizado y gestión de múltiples AMR (propuesta 7).
- Control directo de hardware real. Cualquier futura conexión física requiere una arquitectura y revisión de seguridad independientes.

## Estado actual

Este roadmap es un plan de implementación, no una declaración de que todas estas capacidades ya existan. El dashboard, la API, el simulador diferencial, A*, sensores virtuales, obstáculos dinámicos y esqueletos iniciales ROS 2/Gazebo están en la rama de desarrollo. La compilación frontend y el runtime de ROS 2/Gazebo aún deben validarse en el entorno de ejecución correspondiente.
