/* Copyright (c) 2027 - FRC 7563 Team Megazord https://megazord7563.com.br/
 *
 * Open Source Software; you can modify and/or share it under the terms of
 * the WPILib BSD license file in the root directory of this project.
 */

package br.com.megazord7563;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import br.com.megazord7563.lib.framework.MechanismModel;
import br.com.megazord7563.lib.framework.RobotDSModes.DSMode;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/** Tests the mechanism lifecycle driven by {@link Systems}, without hardware or HAL. */
class SystemsLifecycleTest {

  /** Mechanism that records every lifecycle callback it receives. */
  private static final class Recorder implements MechanismModel {
    final List<String> calls = new ArrayList<>();

    @Override
    public void periodic() {
      calls.add("periodic");
    }

    @Override
    public void simulationPeriodic() {
      calls.add("simulationPeriodic");
    }

    @Override
    public void onEnable() {
      calls.add("onEnable");
    }

    @Override
    public void onDisable() {
      calls.add("onDisable");
    }

    @Override
    public void onModeChange(DSMode previousMode, DSMode currentMode) {
      calls.add("onModeChange:" + previousMode + ">" + currentMode);
    }
  }

  @Test
  void staysDisabledWithoutTransition() {
    Recorder mechanism = new Recorder();
    Systems systems = new Systems(false, mechanism);

    systems.run(DSMode.DISABLED);

    assertEquals(List.of("periodic"), mechanism.calls);
  }

  @Test
  void enablingCallsOnEnableBeforePeriodic() {
    Recorder mechanism = new Recorder();
    Systems systems = new Systems(false, mechanism);

    systems.run(DSMode.DISABLED);
    systems.run(DSMode.TELEOP);

    assertEquals(List.of("periodic", "onEnable", "periodic"), mechanism.calls);
    assertEquals(DSMode.TELEOP, systems.getCurrentMode());
  }

  @Test
  void disablingCallsOnDisable() {
    Recorder mechanism = new Recorder();
    Systems systems = new Systems(false, mechanism);

    systems.run(DSMode.TELEOP);
    mechanism.calls.clear();
    systems.run(DSMode.DISABLED);

    assertEquals(List.of("onDisable", "periodic"), mechanism.calls);
  }

  @Test
  void changingModeWhileEnabledCallsOnModeChange() {
    Recorder mechanism = new Recorder();
    Systems systems = new Systems(false, mechanism);

    systems.run(DSMode.AUTONOMOUS);
    mechanism.calls.clear();
    systems.run(DSMode.TELEOP);

    assertEquals(List.of("onModeChange:AUTONOMOUS>TELEOP", "periodic"), mechanism.calls);
  }

  @Test
  void sameModeDoesNotRepeatTransitions() {
    Recorder mechanism = new Recorder();
    Systems systems = new Systems(false, mechanism);

    systems.run(DSMode.TELEOP);
    mechanism.calls.clear();
    systems.run(DSMode.TELEOP);

    assertEquals(List.of("periodic"), mechanism.calls);
  }

  @Test
  void simulationPeriodicRunsOnlyInSimulation() {
    Recorder real = new Recorder();
    Recorder simulated = new Recorder();

    new Systems(false, real).run(DSMode.DISABLED);
    new Systems(true, simulated).run(DSMode.DISABLED);

    assertEquals(List.of("periodic"), real.calls);
    assertEquals(List.of("periodic", "simulationPeriodic"), simulated.calls);
  }

  @Test
  void registeredMechanismsRunAndAreReturned() {
    Systems systems = new Systems(false);
    Recorder mechanism = new Recorder();

    assertSame(mechanism, systems.register(mechanism));
    systems.run(DSMode.DISABLED);

    assertEquals(List.of("periodic"), mechanism.calls);
  }
}
