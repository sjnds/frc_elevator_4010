package frc.lib.mechanism;

/** Cómo afecta la gravedad a un mecanismo de posición. */
public enum Gravity {
  /** Sin gravedad: torreta, mecanismo horizontal. */
  NONE,
  /** Fuerza constante: elevador. El término kG se suma siempre. */
  CONSTANT,
  /** Depende del ángulo: brazo o muñeca. El término es kG * cos(ángulo). */
  COSINE
}
