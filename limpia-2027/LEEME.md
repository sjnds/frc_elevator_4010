# Código FRC 4010: elevador + tanque, migrado a 2027 (Systemcore)

Esta carpeta es `limpia` migrada a **WPILib 2027 Beta 1** (GradleRIO `2027.1-1.0-beta`, Java 25)
y **REVLib 2027.0.0-alpha-9**, para el controlador **Systemcore**. La carpeta `limpia` original
(2026, roboRIO) no se tocó.

> Estado: el código compila (revisado con `javac` contra el código fuente de WPILib 2027 Beta 1
> y el jar de REVLib alpha-9) y pasan las 12 pruebas. **Gradle todavía no lo acepta**: GradleRIO
> 2027.1-1.0-beta rechaza REVLib 2027.0.0-alpha-9 porque usa el campo viejo `wpilibYear`. Hay que
> esperar a que REV publique REVLib para la Beta y actualizarlo en *Manage Vendor Libraries*.
> No edites `REVLib.json` a mano: GradleRIO avisa que eso se rompe en el robot.

Cambios principales respecto a 2026:

- Paquetes `edu.wpi.first.*` → `org.wpilib.*` (por ejemplo `org.wpilib.command2`).
- SmartDashboard ya no existe: los datos se mandan con `Telemetry.log(...)` (verlos en AdvantageScope o Elastic).
- El selector de autónomo ya no es un `SendableChooser`: cada autónomo es un *OpMode* y se elige en la Driver Station 2027.
- Modo **Test** ahora se llama **Utility**; `testInit()` → `utilityStart()`, `*Init()` → `*Start()`, `*Exit()` → `*End()`.
- Botón **Start** del control ahora se llama **Menu** (es el mismo botón físico). Las flechas usan `dpadUp()`, etc.
- SPARK MAX: el constructor pide el bus CAN (`Constants.CAN_BUS`) y las lecturas regresan un `Signal` (`.get()`).
- Firmware 27 de SPARK quita los factores de conversión: el encoder del elevador da rotaciones y el código las convierte a metros.
- `TrapezoidProfile` cambió: ahora se usa `TrapezoidProfile.generate(...).sampleAt(0.02)`.
- `MathUtil.clamp` ya no existe: se usa `Math.clamp` de Java.

- Todos los números (CAN IDs, inversiones, PID, feedforward, alturas) están en `src/main/java/frc/robot/Constants.java`.
- Equipo: 9997 (`.wpilib/wpilib_preferences.json`). WPILib 2027 Beta 1 + REVLib 2027.0.0-alpha-9.
- Pruebas: `WPILib: Test Robot Code` (12 pruebas).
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
