# Código FRC 4010: elevador + tanque, versión COMENTADA migrada a 2027 (Systemcore)

Esta carpeta es `comentada` migrada a **WPILib 2027 Beta 1** (Java 25) y **REVLib 2027.0.0-alpha-9**.
Es la migración directa de `comentada`: el mismo código que tenía `limpia-2027` antes de pasarla a la librería `frc.lib`, pero con los comentarios para aprender. Así ves solo los cambios de 2027, sin mezclarlos con la librería nueva.

**Para ver qué cambió:** busca `[2027]` en VS Code (Ctrl+Shift+F). Cada cambio de 2026 a 2027 tiene
un comentario con esa marca que explica cómo era antes y cómo es ahora. Las carpetas `comentada`
y `limpia` de 2026 siguen en WPILib 2026, así que también puedes compararlas lado a lado.

> Estado: el código compila (revisado con `javac` contra el código fuente de WPILib 2027 Beta 1
> y el jar de REVLib alpha-9) y pasan las 15 pruebas. **Gradle todavía no lo acepta** porque
> REVLib alpha-9 usa el campo viejo `wpilibYear`. Cuando REV publique REVLib para la Beta,
> actualízalo en *Manage Vendor Libraries*.

- Todos los números (CAN IDs, inversiones, PID, feedforward, alturas) están en `src/main/java/frc/robot/Constants.java`.
- Equipo: 9997 (`.wpilib/wpilib_preferences.json`). WPILib 2027 Beta 1 + REVLib 2027.0.0-alpha-9.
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
| Menu (antes Start) | Elevador = 0 m (carro hasta abajo) y quita el modo atasco |
| RB (mantener) | Intake agarrar cubo (al detectarlo se queda sosteniéndolo) |
| LB (mantener) | Intake soltar cubo, en cuanto el elevador llega a su altura |
| LB + View (antes Back) | Soltar ya, sin esperar al elevador (emergencia) |

| Control | Modo Utility, antes Test (3 V) |
|---|---|
| LB + flecha arriba / abajo | Motor 1 / motor 2 (tanque izq.) |
| RB + flecha arriba / abajo | Motor 3 / motor 4 (tanque der.) |
| Flecha der. / izq. | Los 2 NEO del elevador +3 V / -3 V |
| LB + flecha der. / izq. | Solo NEO 5 |
| RB + flecha der. / izq. | Solo NEO 6 |
| X (en Utility) | NEO del intake +3 V |
