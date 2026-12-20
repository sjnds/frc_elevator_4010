package frc.lib.motor;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.util.List;
import org.junit.jupiter.api.Test;

class MotorConfigTest {
  @Test
  void conversionesLinealYAngular() {
    assertEquals(Math.PI * 0.05 / 10.0, MotorConfig.linear(0.05, 10.0, 1), 1e-12);
    assertEquals(2 * Math.PI * 0.05 / 10.0, MotorConfig.linear(0.05, 10.0, 2), 1e-12);
    assertEquals(2 * Math.PI / 45.0, MotorConfig.angular(45.0), 1e-12);
  }

  @Test
  void seguidoresCuentanComoMotores() {
    MotorConfig c = MotorConfig.single("X", 5, false, 30, 1.0).withFollower(6, true);
    assertEquals(2, c.motorCount());
    assertEquals(List.of(5, 6), c.canIds());
  }

  @Test
  void idRepetidoTruena() {
    MotorConfig c = MotorConfig.single("X", 5, false, 30, 1.0);
    assertThrows(IllegalArgumentException.class, () -> c.withFollower(5, false));
  }

  @Test
  void valoresFueraDeRangoTruenan() {
    assertThrows(IllegalArgumentException.class, () -> MotorConfig.single("X", 0, false, 30, 1.0));
    assertThrows(IllegalArgumentException.class, () -> MotorConfig.single("X", 63, false, 30, 1.0));
    assertThrows(IllegalArgumentException.class, () -> MotorConfig.single("X", 5, false, 0, 1.0));
    assertThrows(IllegalArgumentException.class, () -> MotorConfig.single("X", 5, false, 30, 0.0));
    assertThrows(IllegalArgumentException.class, () -> MotorConfig.single("", 5, false, 30, 1.0));
  }
}
