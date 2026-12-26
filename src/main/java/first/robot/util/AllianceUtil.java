package first.robot.util;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;

public class AllianceUtil {
  private AllianceUtil() {}

  /**
   * Returns whether the robot is on the blue alliance. Defaults to red if the alliance is unknown.
   */
  public static boolean isBlue() {
    return MatchState.getAlliance().equals(Optional.of(Alliance.BLUE));
  }
}
