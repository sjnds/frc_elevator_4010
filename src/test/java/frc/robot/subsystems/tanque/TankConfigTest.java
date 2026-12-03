package frc.robot.subsystems.tanque;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class TankConfigTest {

  @Test
  void configRealEsValida() {
    assertDoesNotThrow(() -> TankConfig.REAL);
  }

  @Test
  void idRepetidoTruena() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new TankConfig(3, 3, 5, 6, true, false, true, true, 40, 8, 0.7, 0.08));
  }

  @Test
  void voltajeFueraDeRangoTruena() {
    assertThrows(
        IllegalArgumentException.class,
        () -> new TankConfig(3, 4, 5, 6, true, false, true, true, 40, 15, 0.7, 0.08));
  }
}
