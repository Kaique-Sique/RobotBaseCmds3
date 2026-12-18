/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563.lib.framework;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import br.com.megazord7563.lib.framework.RobotDSModes.DSMode;
import org.junit.jupiter.api.Test;

class RobotDSModesTest {

  @Test
  void notEnabledIsAlwaysDisabled() {
    assertEquals(DSMode.DISABLED, RobotDSModes.resolve(false, false, false, false));
    assertEquals(DSMode.DISABLED, RobotDSModes.resolve(false, true, true, true));
  }

  @Test
  void enabledModesAreMapped() {
    assertEquals(DSMode.AUTONOMOUS, RobotDSModes.resolve(true, true, false, false));
    assertEquals(DSMode.TELEOP, RobotDSModes.resolve(true, false, true, false));
    assertEquals(DSMode.UTILITY, RobotDSModes.resolve(true, false, false, true));
  }

  @Test
  void enabledWithoutKnownModeIsDisabled() {
    assertEquals(DSMode.DISABLED, RobotDSModes.resolve(true, false, false, false));
  }

  @Test
  void onlyDisabledModeIsNotEnabled() {
    assertFalse(DSMode.DISABLED.isEnabled());
    assertTrue(DSMode.TELEOP.isEnabled());
    assertTrue(DSMode.AUTONOMOUS.isEnabled());
    assertTrue(DSMode.UTILITY.isEnabled());
  }
}
