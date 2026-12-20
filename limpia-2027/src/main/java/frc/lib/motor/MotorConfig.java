package frc.lib.motor;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * Datos fijos de un motor (o de un grupo líder + seguidores) que no dependen de la marca.
 *
 * <p>{@code positionPerMotorRotation} convierte rotaciones del motor a las unidades del mecanismo:
 * metros para un elevador, radianes para un brazo o un rodillo. Usa los métodos {@link #linear},
 * {@link #angular} para calcularlo.
 */
public record MotorConfig(
    String name,
    int canId,
    boolean inverted,
    int currentLimitAmps,
    boolean brake,
    double positionPerMotorRotation,
    List<Follower> followers) {

  /** Un motor extra que recibe el mismo voltaje que el líder. */
  public record Follower(int canId, boolean inverted) {}

  public MotorConfig {
    followers = List.copyOf(followers);
    if (name == null || name.isBlank()) {
      throw new IllegalArgumentException("El motor necesita un nombre");
    }
    Set<Integer> ids = new HashSet<>();
    ids.add(canId);
    for (Follower f : followers) {
      if (!ids.add(f.canId())) {
        throw new IllegalArgumentException(name + ": CAN ID repetido " + f.canId());
      }
    }
    for (int id : ids) {
      if (id < 1 || id > 62) {
        throw new IllegalArgumentException(name + ": los CAN ID van de 1 a 62, no " + id);
      }
    }
    if (currentLimitAmps <= 0 || currentLimitAmps > 80) {
      throw new IllegalArgumentException(name + ": límite de corriente fuera de rango (1-80 A)");
    }
    if (!(positionPerMotorRotation > 0)) {
      throw new IllegalArgumentException(name + ": positionPerMotorRotation debe ser > 0");
    }
  }

  /** Un solo motor, sin seguidores. */
  public static MotorConfig single(
      String name, int canId, boolean inverted, int currentLimitAmps, double positionPerMotorRotation) {
    return new MotorConfig(
        name, canId, inverted, currentLimitAmps, true, positionPerMotorRotation, List.of());
  }

  /** Copia de este config con un seguidor más. */
  public MotorConfig withFollower(int followerCanId, boolean followerInverted) {
    List<Follower> list = new ArrayList<>(followers);
    list.add(new Follower(followerCanId, followerInverted));
    return new MotorConfig(name, canId, inverted, currentLimitAmps, brake, positionPerMotorRotation, list);
  }

  /** Copia de este config en modo libre (coast) en vez de freno. */
  public MotorConfig coast() {
    return new MotorConfig(name, canId, inverted, currentLimitAmps, false, positionPerMotorRotation, followers);
  }

  public int motorCount() {
    return 1 + followers.size();
  }

  /** Todos los CAN ID que usa este config, empezando por el líder. */
  public List<Integer> canIds() {
    List<Integer> ids = new ArrayList<>();
    ids.add(canId);
    followers.forEach(f -> ids.add(f.canId()));
    return ids;
  }

  /** Metros por rotación del motor para un tambor o piñón con cadena. */
  public static double linear(double drumDiameterMeters, double gearRatio, int stages) {
    return Math.PI * drumDiameterMeters * stages / gearRatio;
  }

  /** Radianes del mecanismo por rotación del motor. */
  public static double angular(double gearRatio) {
    return 2.0 * Math.PI / gearRatio;
  }
}
