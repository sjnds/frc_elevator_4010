package frc.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

/** Pruebas unitarias: corren en la Mac con "WPILib: Test Robot Code" o ./gradlew test. */
class ElevatorConfigTest {

  @Test
  void configRealEsValida() {
    assertDoesNotThrow(() -> ElevatorConfig.REAL);
  }

  @Test
  void clampRespetaLimites() {
    ElevatorConfig c = ElevatorConfig.REAL;
    assertEquals(c.maxHeightMeters(), c.clampHeight(99.0), 1e-9);
    assertEquals(c.minHeightMeters(), c.clampHeight(-5.0), 1e-9);
  }

  @Test
  void conversionDeRotacionesAMetros() {
    ElevatorConfig c = ElevatorConfig.REAL;
    double esperado = Math.PI * c.drumDiameterMeters() * c.stageMultiplier() / c.gearRatio();
    assertEquals(esperado, c.metersPerMotorRotation(), 1e-12);
  }

  @Test
  void mismoCanIdTruena() {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ElevatorConfig(
                3, 3, false, true, 9, 0.04, 1, 40, 0, 1, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0.02, 4, 35,
                0.5));
  }

  @Test
  void limitesInvertidosTruenan() {
    assertThrows(
        IllegalArgumentException.class,
        () ->
            new ElevatorConfig(
                1, 2, false, true, 9, 0.04, 1, 40, 1.0, 0.5, 1, 0, 0, 0, 0, 0, 0, 1, 1, 0.02, 4, 35,
                0.5));
  }
}
