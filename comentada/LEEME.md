# Código final FRC 4010: elevador + tanque (versión COMENTADA)

Esta carpeta es para aprender. Cada clase y función trae comentarios en español con ejemplos.
Para poner en el robot puedes usar esta o la carpeta `limpia` (mismo código, sin comentarios).

- Todos los números (CAN IDs, inversiones, PID, feedforward, alturas) están en `src/main/java/frc/robot/Constants.java`.
- Equipo: 9997 (`.wpilib/wpilib_preferences.json`). WPILib 2026.2.1 + REVLib 2026.0.5.
- Pruebas: `WPILib: Test Robot Code` (15 pruebas).
- Simulación: `WPILib: Simulate Robot Code` → Sim GUI.

## Controles (puerto 0)
| Control | Teleop |
|---|---|
| Stick izq. arriba/abajo | Avanzar / retroceder |
| Stick der. izq/der | Girar |
| A / B / Y | Elevador ABAJO / MEDIO / ARRIBA |
| X | Elevador a PISO (0.50 m, para agarrar cubos del piso) |
| Gatillo der. / izq. | Elevador manual subir / bajar |
| Start | Elevador = 0 m (carro hasta abajo) y quita el modo atasco |
| RB (mantener) | Intake agarrar cubo (al detectarlo se queda sosteniéndolo) |
| LB (mantener) | Intake soltar cubo, en cuanto el elevador llega a su altura |
| LB + Back | Soltar ya, sin esperar al elevador (emergencia) |

| Control | Modo Test (3 V) |
|---|---|
| LB + flecha arriba / abajo | Motor 1 / motor 2 (tanque izq.) |
| RB + flecha arriba / abajo | Motor 3 / motor 4 (tanque der.) |
| Flecha der. / izq. | Los 2 NEO del elevador +3 V / -3 V |
| LB + flecha der. / izq. | Solo NEO 5 |
| RB + flecha der. / izq. | Solo NEO 6 |
| X (en Test) | NEO del intake +3 V |
