# frc.lib: la librería del equipo

`frc.lib` es código propio que se monta encima de WPILib 2027. Guarda lo que se repite en cada
mecanismo (motores, perfil de movimiento, protección contra atascos, detección de pieza,
telemetría), para que un mecanismo nuevo sea solo una configuración.

Regla principal: `frc.lib` nunca importa nada de `frc.robot`, y solo
`frc.lib.motor.rev.SparkMaxMotorIO` importa REVLib.

## Capas

```
frc.robot (código de este año)
  Elevator, Intake, ejemplos/GarraReefscape, ejemplos/Lanzador
        │ usan
frc.lib.mechanism   PositionMechanism · VelocityMechanism · RollerMechanism
        │ usan
frc.lib.motor       MotorIO (interfaz) ── ClosedLoopMotorIO (PID, límites, ±12 V)
                        ├── rev/SparkMaxMotorIO   (robot real)
                        └── sim/SimMotorIO + SimPlants (simulación y pruebas)
frc.lib.safety      StallDetector
frc.lib.telemetry   MotorTelemetry
```

## Qué mecanismos se pueden armar

| Mecanismo | Clase de la librería | Unidades | Física simulada | Ejemplo en el código |
| --- | --- | --- | --- | --- |
| Elevador (1 o más etapas, varios motores) | `PositionMechanism` + `Gravity.CONSTANT` | metros | `SimPlants.elevator` | `subsystems/elevator/Elevator` |
| Brazo, muñeca, pivote de intake | `PositionMechanism` + `Gravity.COSINE` | radianes (0 = horizontal) | `SimPlants.arm` | muñeca de `ejemplos/GarraReefscape` |
| Torreta o mecanismo horizontal | `PositionMechanism` + `Gravity.NONE` | radianes | `SimPlants.arm` sin gravedad o `roller` | (sin ejemplo todavía) |
| Intake de rodillos | `RollerMechanism` | radianes del rodillo | `SimPlants.roller` | `subsystems/intake/Intake` |
| Garra de coral o de alga (Reefscape 2025) | `RollerMechanism` (pieza por corriente o sensor) | radianes | `SimPlants.roller` con `setBlocked` | `ejemplos/GarraReefscape` |
| Lanzador de volante | `VelocityMechanism` | rad/s (ayuda `rpm()`) | `SimPlants.flywheel` | `ejemplos/Lanzador` |
| Alimentador / indexer | `RollerMechanism` | radianes | `SimPlants.roller` | alimentador de `ejemplos/Lanzador` |
| Mecanismos combinados | varias clases + `Commands.sequence` | | | `GarraReefscape.agarrarCoral()` |

Lo que todavía no cubre: chasis (el tanque sigue con su código propio; un swerve conviene hacerlo
con una librería probada como YAGSL o la plantilla de AdvantageKit), visión y autónomos con rutas.

## Cómo hacer un mecanismo nuevo

Ejemplo: una muñeca con un NEO y reducción 45:1.

```java
MotorConfig motor = MotorConfig.single("Muneca", 20, false, 40, MotorConfig.angular(45.0));

PositionMechanismConfig cfg = PositionMechanismConfig.builder("Muneca")
    .limits(-0.8, 1.6)          // radianes
    .startAt(1.4)               // donde está al prender el robot
    .motion(6.0, 12.0)          // rad/s y rad/s² del perfil
    .tolerance(0.04)
    .feedforward(0.1, 0.45, 0.91, 0.02)   // kS, kG, kV, kA
    .gravity(Gravity.COSINE)
    .stall(35.0, 0.05, 0.5)     // apaga si pasa de 35 A sin moverse 0.5 s
    .build();

MotorIO io = RobotBase.isReal()
    ? new SparkMaxMotorIO(Constants.CAN_BUS, motor, new PidGains(8.0, 0, 0.2))
    : new SimMotorIO(motor, new PidGains(8.0, 0, 0.2),
        SimPlants.arm(DCMotor.getNeo(1), 45.0, 0.09, 0.30, -0.8, 1.6, 1.4));

PositionMechanism muneca = new PositionMechanism(io, cfg);
```

Comandos que ya trae cada `PositionMechanism`: `goTo(pos)`, `follow(supplier)`, `manual(palanca)`,
`probar(volts)`, `probarMotor(indice, volts)`, `zero()`, `resetFault()` y el `Trigger atGoal`.

`RollerMechanism`: `agarrar()`, `agarrarHastaTener()`, `soltar()`, `probar(volts)` y el `Trigger`
`hasPieceTrigger`. Si tiene un sensor de pieza se pasa como `BooleanSupplier`; si no, detecta por
corriente.

`VelocityMechanism`: `runAt(radPorSeg)`, `probar(volts)` y el `Trigger atSpeed`.

## Pruebas

`./gradlew test` corre 42 pruebas. Las de `frc/lib` y `frc/robot/ejemplos` usan la física de
WPILib con un reloj que avanza 20 ms por ciclo (`SimHarness`), así que comprueban de verdad que el
elevador llega a cada altura, que la muñeca sostiene horizontal, que la garra detecta el coral y
que el lanzador no alimenta antes de llegar a velocidad.

Ojo: REVLib 2027.0.0-alpha-9 (la última publicada) todavía usa el campo `wpilibYear`, y GradleRIO
2027.1-1.0-beta lo rechaza. Hasta que REV publique una versión para la beta, el proyecto no compila
con el vendordep tal cual. Las pruebas de esta librería se corrieron quitando el vendordep y
compilando `SparkMaxMotorIO` contra el jar de REVLib alpha-9 solo para revisar tipos.

## Antes de usarlo en el robot real

Nada de esto se ha probado en hardware. El primer paso en el taller es el elevador actual:
`probarMotor` para cada NEO, revisar que `Elevador/Contesta por CAN` esté en verdadero para los dos,
y luego `goTo` a cada altura. Los CAN ID y medidas de `ejemplos/` son inventados.
