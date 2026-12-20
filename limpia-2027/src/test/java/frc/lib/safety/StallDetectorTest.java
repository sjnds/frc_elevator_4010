package frc.lib.safety;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class StallDetectorTest {
  @Test
  void disparaJustoDespuesDelTiempo() {
    StallDetector d = new StallDetector(20.0, 0.1, 0.1, 0.02);
    for (int i = 0; i < 4; i++) {
      assertFalse(d.update(30.0, 0.0), "ciclo " + i);
    }
    assertTrue(d.update(30.0, 0.0));
  }

  @Test
  void moverseReiniciaLaCuenta() {
    StallDetector d = new StallDetector(20.0, 0.1, 0.1, 0.02);
    for (int i = 0; i < 4; i++) {
      d.update(30.0, 0.0);
    }
    assertFalse(d.update(30.0, 1.0));
    assertFalse(d.update(30.0, 0.0));
  }

  @Test
  void corrienteBajaNoEsAtasco() {
    StallDetector d = new StallDetector(20.0, 0.1, 0.02, 0.02);
    assertFalse(d.update(10.0, 0.0));
  }
}
