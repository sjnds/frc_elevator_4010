# Guía: elevador FRC con 2 NEO + deploy desde tu Mac

Esta guía acompaña dos proyectos listos para abrir en **WPILib VS Code 2026**:

| Carpeta | Qué es |
|---|---|
| `version-mentor/` | El proyecto de tu mentor + el elevador escrito **con su mismo estilo** (`Elevator`, `Elevator_constants`, `ElevatorIO`, `ElevatorIOHardware`, `ElevatorComand`). |
| `version-moderna/` | Tu versión POO: configuración inmutable, IO intercambiable (real/simulación), perfil de movimiento, comandos como fábricas, pruebas unitarias. |

Las dos compilan contra **WPILib 2026.2.1 + REVLib 2026.0.5** (las mismas versiones que ya tienes en tu Mac) y la moderna pasa 10/10 pruebas unitarias. **No las he probado en el robot**: los valores marcados con `TODO` (CAN IDs, PID, límites) son de ejemplo y tienes que poner los tuyos.

---

## 0. Lo que encontré (importante)

**No es Android Studio.** Android Studio es para apps de celular. Lo que tu mentor quiso decir es **WPILib VS Code**: una copia especial de VS Code que instala WPILib, con su propio Java 17 y la extensión de FRC. Ese es el "VS Code viejo" que te hicieron descargar. **No está viejo**: tu Mac tiene instalado `~/wpilib/2026`, que es la versión de esta temporada. Siempre se usa esa copia (no tu VS Code normal) para proyectos FRC.

**El código del mentor ya está actualizado:**
- `build.gradle` usa GradleRIO **2026.2.1**, Java 17, lenguaje Java, equipo **4010** (`.wpilib/wpilib_preferences.json`).
- Ya es *command-based* (`RobotContainer`, `SubsystemBase`, `Command`) y ya usa el patrón **IO** (`TankIO` / `TankIOHardware`), que es justo lo que se usa en equipos avanzados. O sea: la estructura no es vieja, solo está **vacía** (las clases del tanque no tienen nada adentro todavía).
- **Faltaba REVLib** en `vendordeps/` (solo tenía `WPILibNewCommands.json`). Ya la incluí en los dos proyectos. Ver paso 3.1.
- Detalle: `TankIOHardware` está declarado como `interface`; debería ser `class TankIOHardware implements TankIO`. Lo corregí solo en la versión moderna, para no tocar el tanque del mentor sin preguntarle.
- El zip estaba en la rama `feature/elevator`, con la carpeta `elevator/` sin commit. Copia los archivos a esa rama.

**Hardware de las fotos:** roboRIO 1 con una **navX2-MXP** encima (giroscopio, todavía no se usa en el código), **PDP de CTRE** (breakers de 40 A y 30 A), SPARK MAX conectados por CAN (cable amarillo/verde) y uno conectado por USB-C a la compu (eso es REV Hardware Client). Los motores negros de la base parecen **CIM** con escobillas (del tanque), no NEO. **Los videos no llegaron**, solo las fotos; si quieres que vea lo que hizo tu mentor con la radio, manda el video más corto o una captura.

---

## 1. Tu Mac y el Driver Station

Tu Mac es una **MacBook Air con chip Apple Silicon (M)**. Esto es lo que funciona y lo que no:

| Tarea | ¿Funciona en Mac directo? |
|---|---|
| Escribir código, compilar (Build) | ✅ WPILib VS Code |
| Mandar el código al robot (Deploy) | ✅ WPILib VS Code |
| Simular el robot sin robot | ✅ "WPILib: Simulate Robot Code" |
| Ver datos (AdvantageScope, Elastic) | ✅ vienen en `~/wpilib/2026` |
| **Habilitar el robot (Enable) = Driver Station** | ❌ **solo Windows** |

Sin Driver Station puedes subir el código, pero **el robot no se mueve**: los motores solo se activan cuando el DS lo habilita. Por eso necesitas Windows.

### Opción A (recomendada): máquina virtual con Windows 11 ARM

En el video, tu mentor usa una **laptop Dell con Windows** (Driver Station nativo + REV Hardware Client 2, conectada al robot por cable Ethernet con un hub). En tu Mac hacemos lo mismo dentro de una máquina virtual (VM), como lo hizo tu ex mentor.

En Apple Silicon solo corre Windows 11 **para ARM**; el Driver Station (programa x64) funciona ahí gracias a la emulación integrada de Windows.

| Programa | Precio | Notas |
|---|---|---|
| **UTM** | Gratis | La que te explico paso a paso abajo. |
| **Parallels Desktop** | De pago (prueba gratis 14 días, descuento estudiante) | La más fácil: 3 clics. |
| **VMware Fusion Pro** | Gratis para uso personal | Parecida a UTM. |

Necesitas unos **40 GB libres** en disco y de preferencia 8 GB de RAM o más en la Mac.

#### Paso a paso con UTM (gratis)

**A. Descargas (en la Mac)**
1. Descarga **UTM** desde su página oficial (busca "UTM Mac"; también está en la App Store, pero ahí cuesta). Instálala arrastrándola a Aplicaciones.
2. Descarga el **ISO de Windows 11 ARM64** desde la página de Microsoft (busca "Download Windows 11 Arm64 ISO"). Pesa ~5 GB.

**B. Crear la VM**
3. Abre UTM → **+** (Create a New Virtual Machine) → **Virtualize** → **Windows**.
4. Marca **"Install Windows 10 or higher"** y **"Install drivers and SPICE tools"**. En *Boot ISO Image* → *Browse* → elige el ISO. Continue.
5. Memoria: **4096 MB** (8192 si tu Mac tiene 16 GB). CPU: **4**. Continue.
6. Disco: **64 GB**. Continue. Carpeta compartida: sáltala. Nombre: `Windows-DS`. **Save**.

**C. Red en modo puente (lo más importante)**
7. Con la VM apagada: clic derecho → **Edit** → **Network** → *Network Mode* = **Bridged (Advanced)**, *Bridged Interface* = **en0** (tu Wi-Fi). Si vas a usar cable Ethernet, elige la interfaz del adaptador. Guarda.
8. En **Input** (o *USB*) deja activado **USB Sharing** para pasarle el control.

**D. Instalar Windows**
9. Dale ▶. Si dice *"Press any key to boot from CD"*, **presiona una tecla rápido**.
10. Idioma → *Instalar ahora* → **"No tengo clave de producto"** → **Windows 11 Pro** → Personalizada → Siguiente. Tarda ~15 min.
11. Si en la configuración inicial se atora pidiendo internet: presiona **Shift + F10**, escribe `OOBE\BYPASSNRO`, Enter. Se reinicia y aparece *"No tengo internet"* → crea un usuario local.
12. Ya en el escritorio: abre el Explorador → la unidad de CD de UTM → ejecuta **spice-guest-tools / utm-guest-tools**. Reinicia. Ahora ya tiene red, pantalla buena y portapapeles.

**E. Driver Station**
13. En Windows abre el navegador, busca **"FRC Game Tools 2026"** (página de NI) y descárgalo. Instálalo; si te deja elegir, basta con **Driver Station**. Si te pide activar, puedes saltarlo/usar modo evaluación. Reinicia.
14. **Firewall:** Configuración → Privacidad y seguridad → Seguridad de Windows → Firewall → apágalo en red **privada y pública** (solo mientras usas el robot).
15. Abre **FRC Driver Station** → pestaña del engrane → **Team Number: 9997** (el número que tiene configurada la roboRIO).

**F. Conectar al robot**
16. Prende el robot. En la **Mac** conéctate al Wi-Fi de la radio del robot (o al cable). Como la VM está en puente, Windows queda en la misma red.
17. En el DS deben ponerse verdes **Communications** y **Robot Code** (si el código ya está subido).
18. **Control:** conecta el control USB a la Mac → en la barra de UTM, ícono de USB → elige el control. Debe aparecer en la pestaña USB del DS.

Si **Communications** sigue en rojo: revisa que la VM esté en *Bridged* (no *Shared*), que el firewall de Windows esté apagado, y desde Windows abre `cmd` y prueba `ping 10.40.10.2`.

#### Con Parallels (más fácil, de pago)
1. Instala Parallels → *Obtener Windows 11 de Microsoft* → espera.
2. Configuración de la VM → Hardware → Red → **Red puenteada → Wi-Fi**.
3. Sigue desde el paso 13 de arriba.

### Opción B: sin máquina virtual
- **qDriverStation** (`brew install qdriverstation`): DS no oficial para Mac. Está prácticamente sin mantenimiento y puede no funcionar con 2026. Sirve para pruebas en el taller, **nunca** para competencia.
- El nuevo **Driver Station 2027** sí correrá en Mac, pero solo con el control **Systemcore** nuevo; con roboRIO no funciona.
- Para competencia lo más confiable es una **laptop Windows del equipo**.

---

## 2. ¿Qué hacía tu mentor con "la radio" o el internet?

La **radio** (la cajita blanca/negra del robot, OpenMesh o la nueva VH-109) es un **access point de Wi-Fi**: crea una red propia del robot (algo como `4010_...`). No es internet, es una red local para que la compu hable con la roboRIO sin cable. Lo que viste es tu mentor **configurando la radio** (con la *FRC Radio Configuration Utility* o la página web de la radio) para que tenga el número de equipo 4010.

**Importante:** la roboRIO de este robot está configurada como equipo **9997** (aunque la radio diga 4010). El código (`.wpilib/wpilib_preferences.json`) y el Driver Station deben decir **9997**. Con 9997 la roboRIO es `10.99.97.2` (o `roborio-9997-frc.local`).

Con número 4010 las direcciones de la radio son:
- Radio: `10.40.10.1`
- roboRIO: `10.40.10.2` (o `roborio-4010-frc.local`)
- Tu compu: la radio le da una IP `10.40.10.x`

Tres formas de conectarte:
1. **Wi-Fi a la radio** (la más fácil en Mac): conéctate a la red del robot desde la barra de Wi-Fi.
2. **Cable Ethernet** a la radio o a la roboRIO (necesitas adaptador USB-C → Ethernet).
3. **USB** de la roboRIO (`172.22.11.2`): en Windows funciona; en Mac la roboRIO 1 normalmente **no** aparece por USB. Úsalo solo desde la VM pasándole el USB.

---

## 3. Paso a paso: poner el código en el robot

### 3.1 REVLib (ya viene incluida)
Cada proyecto ya trae `vendordeps/REVLib.json` (REVLib **2026.0.5**, la misma que ya tienes descargada). Eso era lo que causaba los errores `The import com.revrobotics cannot be resolved`.

1. Abre la carpeta del proyecto en **WPILib VS Code 2026** (File → Open Folder → `version-mentor` o `version-moderna`, no la carpeta de arriba).
2. `Cmd+Shift+P` → **WPILib: Build Robot Code** (la primera vez necesita internet para bajar REVLib si no está en caché).
3. Si los subrayados rojos siguen aunque el build diga `BUILD SUCCESSFUL`: `Cmd+Shift+P` → **Java: Clean Java Language Server Workspace** → *Reload and delete*.
4. Si el build falla mencionando REVLib: borra `vendordeps/REVLib.json` y reinstálala con el ícono de la "W" → **Manage Vendor Libraries** → *Install new libraries (online)* → **REVLib**.
5. Para la navX2 más adelante, agrega igual la librería **Studica**.

### 3.2 Cada vez que cambies código
1. `Cmd+Shift+P` → **WPILib: Build Robot Code**. Debe decir `BUILD SUCCESSFUL`.
2. Prende el robot (batería cargada, interruptor). Espera ~30 s a que la roboRIO arranque.
3. Conecta tu Mac a la red del robot (Wi-Fi de la radio o cable).
4. **Cierra REV Hardware Client** o desconecta el USB-C del SPARK: si se queda conectado puede pelearse con el código por el control del motor.
5. `Cmd+Shift+P` → **WPILib: Deploy Robot Code**. Debe terminar con `BUILD SUCCESSFUL` y "Deploy complete".
6. En el Driver Station (VM): deben estar verdes **Communications** y **Robot Code**. Si Robot Code está rojo, mira la consola del DS: ahí sale el error.
7. Elige **TeleOperated** → **Enable**.

**Seguridad, siempre:**
- **Enter = Disable**. **Barra espaciadora = paro de emergencia** (E-stop, luego hay que reiniciar el robot). Ten la mano sobre el Enter.
- Antes del primer Enable: elevador **hasta abajo** (el código toma esa posición como 0), nadie con las manos cerca, y empieza con PID suave (ya viene limitado a 40%/60%).

---

## 4. Versión del mentor (`version-mentor/`)

Archivos nuevos en `src/main/java/frc/robot/subsystems/elevator/`:

| Archivo | Rol |
|---|---|
| `Elevator_constants.java` | Todos los números: CAN IDs, PID, límites, corriente, alturas. |
| `ElevatorIO.java` | Interfaz: qué puede hacer el hardware (como `TankIO`). |
| `ElevatorIOHardware.java` | Los 2 SPARK MAX: líder con PID y follower. |
| `Elevator.java` | El subsistema: objetivo, manual, protección de atasco, datos al dashboard. |
| `ElevatorComand.java` | Ir a una altura y terminar al llegar (estilo `DriveComand`). |
| `ElevatorManualComand.java` | Mover con el stick mientras mantienes LB; al soltar se queda quieto. |

Y `RobotContainer.java` con los botones: **A** abajo, **B** medio, **Y** arriba, **LB + stick izquierdo** manual, **Start** = re-zerear.

Cómo está protegido:
- **Follower seguro:** el follower solo se configura con `follow(líder, invertido)`, freno y su propio límite de corriente. El código **nunca** le manda nada directo. Si los dos motores pelean (zumban y no suben), cambia `FOLLOWER_OPPOSITE_OF_LEADER`.
- **PID en el SPARK MAX** (corre a 1 kHz dentro del controlador). Unidades = **rotaciones del motor**, igual que en REV Hardware Client, así que las constantes que encontraron ahí se copian tal cual.
- **Límites suaves** (soft limits) arriba y abajo en el propio SPARK: ni el PID ni el modo manual pueden pasarse.
- **Corriente:** límite de 40 A por motor + detección de atasco (si pasa de 35 A sin moverse 0.5 s, apaga y avisa en el DS).
- `kResetSafeParameters` + `kPersistParameters`: **el código manda**. Lo que se haya guardado en REV Hardware Client se reemplaza al arrancar. Por eso hay que pasar al código los valores que les funcionaron.

**Para meterlo al repo de tu mentor:** en tu carpeta del proyecto, en la rama `feature/elevator`, copia esos 6 archivos, `RobotContainer.java` y `vendordeps/REVLib.json`, haz Build y luego commit.

---

## 5. Tu versión POO (`version-moderna/`)

```
subsystems/elevator/
  ElevatorConfig.java      record inmutable + validación (configuración)
  ElevatorIO.java          interfaz + ElevatorIOInputs (capa de hardware)
  ElevatorIOSparkMax.java  implementación real (REVLib 2026)
  ElevatorIOSim.java       implementación simulada (física de WPILib)
  ElevatorHeight.enum      alturas con nombre (ABAJO 0 m, MEDIO 0.55 m, ARRIBA 1.10 m)
  Elevator.java            perfil trapezoidal + feedforward + seguridad + dibujo Mechanism2d
                           comandos: goTo(), manual(), zero()
subsystems/tanque/
  TankConfig.java          record: CAN IDs, escobillas (CIM), inversión, límite de corriente,
                           volts máximos, escala de giro, zona muerta
  TankIO.java              interfaz + TankIOInputs
  TankIOSparkMax.java      4 SPARK MAX (2 líderes + 2 seguidores), modo kBrushed para CIM
  TankIOSim.java           simulación del chasis kitbot (2 CIM por lado, 10.71:1, ruedas de 6")
  Tank.java                arcadeDrive() y driveForSeconds()
Controller.java            todos los botones del control
RobotContainer.java        arma todo, revisa que no se repitan CAN IDs, selector de autónomo
test/  ElevatorConfigTest (5) + TankConfigTest (3) + RobotContainerTest (2) = 10 pruebas
```

**Controles (puerto 0, control Logitech con el switch de atrás en X):**

| Control | Acción |
|---|---|
| Stick izquierdo (arriba/abajo) | Avanzar / retroceder |
| Stick derecho (izquierda/derecha) | Girar |
| A | Elevador a ABAJO |
| B | Elevador a MEDIO |
| Y | Elevador a ARRIBA |
| Gatillo derecho / izquierdo | Subir / bajar el elevador a mano (mientras lo aprietas) |
| Start | Poner en cero el encoder del elevador (con el carro hasta abajo) |

**Autónomo:** en SmartDashboard/Elastic aparece **"Autonomo"** con 4 opciones: *Nada*, *Avanzar 2 s*, *Elevador medio y abajo*, *Avanzar y subir elevador*. Elígelo antes de habilitar en modo Autonomous.

**CAN IDs:** todos están escritos a mano en `Constants.java` (como en el código de Iñaki): `TankConstants` (1 izq adelante, 2 izq atrás, 3 der adelante, 4 der atrás, cada uno con su `..._INVERTED`) y `ElevatorConstants` (5 izquierdo, 6 derecho). El tanque ya no usa modo follower: el roboRIO manda el voltaje a los 4 motores y cada uno tiene su propia inversión. Al arrancar, `RobotContainer` revisa que ningún ID se repita.

**Probar motor por motor (modo Test del Driver Station):** habilita en **Test** y deja apretado LB + flecha arriba (motor 1), LB + flecha abajo (2), RB + flecha arriba (3), RB + flecha abajo (4). Cada uno gira solo a 3 V. En SmartDashboard, *Tanque/<motor> (ID n)* muestra volts, amperes y si el SPARK MAX tiene falla. Si un motor gira al revés que su compañero, cambia su `..._INVERTED` en `Constants.java`.

**Elevador en modo Test:** flecha derecha / izquierda = los 2 NEO a +3 V / -3 V. LB + flecha = solo el NEO 5; RB + flecha = solo el NEO 6. Todo sin límites ni protección de atasco. El elevador ya no usa modo follower: el roboRIO manda el mismo voltaje a los dos NEO, cada uno con su `..._INVERTED` en `Constants.java`. En SmartDashboard, *Elevador/NEO 5 contesta por CAN* y *NEO 6 contesta por CAN* dicen si cada SPARK respondió al arrancar.

Qué la hace "mejor POO":
- **Encapsulamiento:** `Elevator` no tiene métodos públicos para mover motores; solo regresa **comandos**. Nadie puede saltarse la seguridad.
- **Polimorfismo / inyección de dependencias:** `Elevator` recibe un `ElevatorIO`. `RobotContainer` le da `ElevatorIOSparkMax` en el robot o `ElevatorIOSim` en la Mac. Si mañana cambian a otro motor, solo se escribe otra clase IO.
- **Inmutabilidad + validación:** `ElevatorConfig` es un `record`. Si pones el mismo CAN ID dos veces o límites al revés, truena **al arrancar** con un mensaje claro, no con el elevador moviéndose.
- **Unidades reales (metros):** la conversión rotaciones→metros se calcula a partir de la relación de engranes y el diámetro del tambor.
- **Movimiento suave:** `TrapezoidProfile` acelera y frena; el feedforward `kS + kG + kV·v + kA·a` hace casi todo el trabajo y el PID solo corrige.
- **Regla de los 20 ms:** `periodic()` solo lee, calcula y manda un setpoint. Nada de `configure()`, esperas ni ciclos `while` ahí; la configuración pesada se hace una vez en el constructor.
- **Al deshabilitar** el objetivo sigue al carro, así que al habilitar no da un brinco.

**Probar en tu Mac sin robot:** `Cmd+Shift+P` → **WPILib: Simulate Robot Code** → *Sim GUI*. Arrastra un control (o "Keyboard 0") al puerto 0, pon **Teleoperated** y prueba A/B/Y, los gatillos y los sticks. En *NetworkTables → SmartDashboard → Elevador/Mecanismo* ves el elevador dibujado moviéndose, y en *Tanque* los volts de cada lado. **Pruebas:** `Cmd+Shift+P` → **WPILib: Test Robot Code**.

**Ojo con el PID al pasar de la versión del mentor a esta:** el error ahora está en metros, no en rotaciones. Para que se comporte igual:
`kP_metros = kP_rotaciones / metersPerMotorRotation()` (lo mismo para kI y kD). Ejemplo: relación 9:1 y sprocket de 44.5 mm → 0.0155 m por rotación → kP 0.1 en rotaciones ≈ 6.4 en metros.

---

## 6. Restricciones: qué puedes cambiar y qué no

**No lo cambies (o se rompe el deploy o se aleja del equipo):**
- `build.gradle`, `settings.gradle`, `gradle/`: los genera WPILib; solo se actualizan con la herramienta de WPILib.
- `Main.java` y `Robot.java`: el ciclo `TimedRobot` de 20 ms y el `CommandScheduler`.
- Java 17, paquete `frc.robot`, número de equipo 9997 (el de la roboRIO).
- Año de librerías: WPILib 2026 ↔ REVLib 2026 ↔ firmware de SPARK MAX 2026 (actualízalo con REV Hardware Client). No se mezclan años.
- Las convenciones del mentor (nombres como `Elevator_constants`, `...Comand`) si él las pide para revisar.

**Sí lo puedes cambiar:** todo dentro de `subsystems/`, cómo organizas constantes/config, `RobotContainer` (botones), agregar pruebas y simulación.

**Recomendación:** entrega primero la versión del mentor (es lo que él va a revisar). Luego proponle la moderna como mejora, enseñándole la simulación funcionando en tu Mac.

---

## 7. Cómo migrar y prepararse para el futuro

**De la versión del mentor a la moderna** (en orden, compilando en cada paso):
1. Cambia `Elevator_constants` por `ElevatorConfig` (record) y pasa la config por constructor.
2. Cambia `ElevatorIO` a la forma `updateInputs(inputs)`.
3. Agrega `ElevatorIOSim` y la selección real/sim en `RobotContainer`.
4. Cambia los comandos-clase por fábricas (`elevator.goTo(...)`).
5. Pasa a metros y reescala el PID (sección 5).

**Proyectos de años anteriores:** `Cmd+Shift+P` → **WPILib: Import a WPILib 2020+ Gradle project**, y luego actualiza vendordeps.

**2027 (si cambian a Systemcore):** REVLib 2027 cambia algunas cosas (por ejemplo, las lecturas como la corriente devuelven un `Signal` y hay que poner `.get()`, y los constructores usan un tipo nuevo para el CAN). Con la versión moderna **solo cambia `ElevatorIOSparkMax`**; la lógica, comandos y pruebas se quedan igual. Ese es el punto de separar el IO.

---

## 8. Calibrar el PID (en el robot)
1. Todo en 0 menos `kG`. Sube `kG` poco a poco hasta que el elevador se quede quieto a media altura sin caerse ni subir.
2. Sube `kP` hasta que llegue rápido sin rebotar mucho. Si oscila, bájalo o agrega un poco de `kD`.
3. `kI` casi nunca hace falta en un elevador con buen `kG`.
4. Mira en el dashboard "Elevador/Error": ese es tu margen de error. La tolerancia por defecto es 0.5 rotaciones (versión mentor) o 2 cm (moderna).

---

## 9. Dónde encontrar los CAN IDs y los datos del SPARK MAX (REV Hardware Client 2)

En el video se ve exactamente esto: **REV Hardware Client 2 → Hardware → Connected Devices**, con un SPARK MAX por USB (CAN ID 5) y, debajo de **CAN Bus**, los SPARK MAX con **CAN ID 1, 2, 3 y 4**. También dice **"Update available"** en todos.

1. Conecta la laptop con REV Hardware Client a **un** SPARK MAX con cable USB-C (como en la foto). Ese SPARK ve a todos los demás por el CAN.
2. En **Connected Devices** aparece la lista; cada uno dice **CAN ID: n**. Anótalos.
3. **¿Cuáles son los del elevador?** Clic en uno → pestaña **Run** → con el robot habilitado en el Driver Station (modo **Test**, como en el video), pon un setpoint pequeño (0.05) y **Run Motor**: mira qué motor gira. Repite con cada uno. Pon el robot en bloques y aléjate del elevador.
4. En la pestaña **Configuration / Summary** de cada uno del elevador, toma foto de:
   - CAN ID y si está en **Follower mode** (y de qué ID, y si está invertido) → así sé cuál es líder.
   - **Inverted**, **Idle Mode** (Brake/Coast), **Smart Current Limit**.
   - **Closed Loop / PID slot 0**: **P, I, D**, FF y Output Range.
   - **Soft Limits** (si tienen) y **Conversion Factor** del encoder.
   - Pestaña de encoder: posición abajo y posición arriba del todo (para los límites).
5. **Firmware:** "Update available" significa que los SPARK MAX tienen firmware viejo. Con REVLib 2026 conviene actualizar a firmware **2026**: botón **Update** en cada uno (pídele permiso a tu mentor; no desconectes durante la actualización).
6. Además necesito del elevador: **relación de engranes** del gearbox (ej. 9:1) y **diámetro del sprocket/tambor**.

Importante: REV Hardware Client y el código **no deben mandar al mismo tiempo**. Cuando corras tu código, cierra REV Hardware Client o desconecta el USB.
