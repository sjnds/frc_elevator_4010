package frc.robot.ejemplos;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.lib.SimHarness;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.Command;

class EjemplosTest {
  @BeforeEach
  void setUp() {
    SimHarness.setUp();
  }

  @AfterEach
  void tearDown() {
    SimHarness.tearDown();
  }

  @Test
  void garraAgarraCoralYLaGuarda() {
    var sim = GarraReefscape.simulada();
    GarraReefscape garra = sim.garra();
    Command agarrar = garra.agarrarCoral();
    SimHarness.schedule(agarrar);

    double bajar = SimHarness.runUntil(
        () -> Math.abs(garra.muneca.getPosition() - GarraReefscape.Angulo.PISO.radianes) < 0.04, 3.0);
    assertFalse(Double.isNaN(bajar), "la muñeca no bajó al piso");
    SimHarness.runFor(0.3);
    assertFalse(garra.coral.hasPiece());

    sim.coral().setBlocked(true);
    double fin = SimHarness.runUntil(() -> !agarrar.isScheduled(), 4.0);
    assertFalse(Double.isNaN(fin), "la secuencia no terminó");
    assertTrue(garra.coral.hasPiece());
    assertEquals(GarraReefscape.Angulo.GUARDADA.radianes, garra.muneca.getPosition(), 0.04);
  }

  @Test
  void garraAnotaEnL4() {
    var sim = GarraReefscape.simulada();
    GarraReefscape garra = sim.garra();
    sim.coral().setBlocked(true);
    SimHarness.schedule(garra.coral.agarrarHastaTener());
    SimHarness.runFor(0.5);
    assertTrue(garra.coral.hasPiece());
    sim.coral().setBlocked(false);

    Command anotar = garra.anotarCoral(GarraReefscape.Angulo.L4);
    SimHarness.schedule(anotar);
    double fin = SimHarness.runUntil(() -> !anotar.isScheduled(), 4.0);
    assertFalse(Double.isNaN(fin));
    assertFalse(garra.coral.hasPiece());
    assertEquals(GarraReefscape.Angulo.L4.radianes, garra.muneca.getPosition(), 0.05);
  }

  @Test
  void lanzadorEsperaVelocidadAntesDeAlimentar() {
    Lanzador l = Lanzador.simulado();
    Command disparar = l.disparar(3000);
    SimHarness.schedule(disparar);
    boolean alimentoAntesDeTiempo = false;
    boolean alimento = false;
    for (int i = 0; i < 200 && disparar.isScheduled(); i++) {
      SimHarness.runFor(0.02);
      if (l.alimentador.inputs().appliedVolts > 1.0) {
        alimento = true;
        if (Math.abs(l.volante.getVelocity() - frc.lib.mechanism.VelocityMechanism.rpm(3000))
            > frc.lib.mechanism.VelocityMechanism.rpm(300)) {
          alimentoAntesDeTiempo = true;
        }
      }
    }
    assertTrue(alimento, "nunca alimentó la pieza");
    assertFalse(alimentoAntesDeTiempo, "alimentó antes de llegar a velocidad");
    assertFalse(disparar.isScheduled(), "disparar debe terminar");
  }
}
