package frc.robot.subsystems.tanque;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.Constants.TankConstants;
import org.junit.jupiter.api.Test;

class TankConfigTest {

  private static TankConfig con(int a, int b, int c, int d, double volts) {
    return new TankConfig(
        new TankMotor("a", a, false),
        new TankMotor("b", b, false),
        new TankMotor("c", c, false),
        new TankMotor("d", d, false),
        true, 40, volts, 0.7, 0.05);
  }

  @Test
  void configRealEsValida() {
    assertDoesNotThrow(() -> TankConfig.REAL);
  }

  @Test
  void configRealUsaLosIdsDeConstants() {
    TankConfig c = TankConfig.REAL;
    assertEquals(1, c.izqAdelante().canId());
    assertEquals(2, c.izqAtras().canId());
    assertEquals(3, c.derAdelante().canId());
    assertEquals(4, c.derAtras().canId());
    assertEquals(TankConstants.LEFT_BACK_INVERTED, c.izqAtras().invertido());
    assertEquals(TankConstants.RIGHT_BACK_INVERTED, c.derAtras().invertido());
  }

  @Test
  void idRepetidoTruena() {
    assertThrows(IllegalArgumentException.class, () -> con(1, 1, 3, 4, 8));
  }

  @Test
  void voltajeFueraDeRangoTruena() {
    assertThrows(IllegalArgumentException.class, () -> con(1, 2, 3, 4, 15));
  }
}
