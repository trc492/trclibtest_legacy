/*
 * Copyright (c) 2027 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package trclibtest.robotcore;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import trclib.controller.TrcPidController;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcExclusiveSubsystem;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.sensor.TrcDigitalInput;
import trclib.sensor.TrcTrigger;
import trclib.subsystem.TrcDifferentialServoWrist;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcServoClaw;
import trclibtest.motor.SimMotor;

/**
 * This class implements JUnit tests for the ownership that an operation acquires on behalf of its owner: it is
 * released at the end of the operation, a new operation of the same owner takes it over, and the completion event of
 * every operation is signaled or canceled, also if the same event is used again.
 */
public class TrcOwnershipTest
{
    private static final String OWNER = "ownerA";
    private static final String OTHER = "ownerB";
    private static final double SETTLING_TIME = TrcPidController.DEF_SETTLING_TIME + 0.05;

    /**
     * This class implements a servo that remembers its position.
     */
    private static class SimServo extends TrcServo
    {
        private double position = 0.5;

        SimServo(String instanceName)
        {
            super(instanceName);
        }   //SimServo

        @Override
        public void setInverted(boolean inverted)
        {
        }   //setInverted

        @Override
        public boolean isInverted()
        {
            return false;
        }   //isInverted

        @Override
        public void setLogicalPosition(double position)
        {
            this.position = position;
        }   //setLogicalPosition

        @Override
        public double getLogicalPosition()
        {
            return position;
        }   //getLogicalPosition

    }   //class SimServo

    /**
     * This class implements a trigger that never sees an object.
     */
    private static class SimTrigger implements TrcTrigger
    {
        private boolean enabled = false;

        @Override
        public void enableTrigger(Double triggerDelay, TriggerMode triggerMode, TrcEvent event)
        {
            enabled = true;
        }   //enableTrigger

        @Override
        public void enableTrigger(Double triggerDelay, TriggerMode triggerMode, TrcEvent.Callback callback)
        {
            enabled = true;
        }   //enableTrigger

        @Override
        public void disableTrigger()
        {
            enabled = false;
        }   //disableTrigger

        @Override
        public boolean isEnabled()
        {
            return enabled;
        }   //isEnabled

        @Override
        public double getSensorValue()
        {
            return 0.0;
        }   //getSensorValue

        @Override
        public boolean getSensorState()
        {
            return false;
        }   //getSensorState

    }   //class SimTrigger

    private SimMotor motor;
    private SimServo servo;
    private boolean limitSwitchActive;
    private TrcEvent event1, event2;

    /**
     * This method creates the motor, the servo and the events.
     */
    @BeforeEach
    public void setUp()
    {
        // Ownership errors are printed to the global tracer, which the robot program creates.
        new TrcDbgTrace("FtcOpMode", (level, msg) -> {});
        TrcEvent.registerEventCallback();
        limitSwitchActive = false;
        motor = new SimMotor(
            "motor", new TrcMotor.ExternalSensors().setLowerLimitSwitch(
                new TrcDigitalInput("limitSwitch")
                {
                    @Override
                    public boolean getInputState()
                    {
                        return limitSwitchActive;
                    }   //getInputState
                },
                false));
        motor.enableLowerLimitSwitch(false);
        motor.setPositionPidParameters(
            new TrcMotor.PidParams().setPidCoefficients(0.03, 0.0, 0.0).setPidControlParams(1.0, 0.1, true), null);
        servo = new SimServo("servo");
        event1 = new TrcEvent("event1");
        event2 = new TrcEvent("event2");
    }   //setUp

    /**
     * This method ends the event callbacks of this thread, so the next test can register it again.
     */
    @AfterEach
    public void tearDown()
    {
        TrcEvent.unregisterEventCallback();
    }   //tearDown

    /**
     * This method runs the robot loop and the control tasks for the given time.
     *
     * @param seconds specifies the time in seconds.
     */
    private void run(double seconds)
    {
        long endTime = System.nanoTime() + (long) (seconds*1.0e9);

        do
        {
            TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.OUTPUT_TASK, TrcRobot.RunMode.TELEOP_MODE, false);
            TrcEvent.performEventCallback();
            try
            {
                Thread.sleep(5);
            }
            catch (InterruptedException e)
            {
                Thread.currentThread().interrupt();
            }
        } while (System.nanoTime() < endTime);
    }   //run

    /**
     * This method checks that an operation is running and owns the subsystem.
     *
     * @param subsystem specifies the subsystem.
     * @param event specifies the completion event of the operation.
     */
    private void assertRunning(TrcExclusiveSubsystem subsystem, TrcEvent event)
    {
        assertEquals(OWNER, subsystem.getCurrentOwner());
        assertFalse(event.isSignaled() || event.isCanceled(), event.toString());
    }   //assertRunning

    /**
     * This method checks that an operation is completed and released the subsystem.
     *
     * @param subsystem specifies the subsystem.
     * @param event specifies the completion event of the operation.
     */
    private void assertCompleted(TrcExclusiveSubsystem subsystem, TrcEvent event)
    {
        assertTrue(event.isSignaled(), event.toString());
        assertNull(subsystem.getCurrentOwner());
    }   //assertCompleted

    @Test
    public void testReleasedAtEnd()
    {
        motor.setPosition(OWNER, 0.0, 50.0, true, null, event1, 0.0);
        run(0.02);
        assertRunning(motor, event1);
        motor.position = 50.0;
        run(SETTLING_TIME);
        assertCompleted(motor, event1);
    }   //testReleasedAtEnd

    @Test
    public void testSecondMoveTakesOver()
    {
        motor.setPosition(OWNER, 0.0, 50.0, true, null, event1, 0.0);
        motor.setPosition(OWNER, 0.0, 90.0, true, null, event2, 0.0);
        run(0.02);
        assertTrue(event1.isCanceled());
        assertRunning(motor, event2);
        motor.setPosition(OTHER, 0.0, 10.0, true, null, null, 0.0);
        assertEquals(90.0, motor.getPidTarget());
        motor.position = 90.0;
        run(SETTLING_TIME);
        assertCompleted(motor, event2);
    }   //testSecondMoveTakesOver

    @Test
    public void testSameEvent()
    {
        // Acquired by the motor, by the owner, and no owner.
        for (int i = 0; i < 3; i++)
        {
            String owner = i < 2? OWNER: null;

            motor.position = 0.0;
            if (i == 1) motor.acquireExclusiveAccess(OWNER);
            motor.setPosition(owner, 0.0, 50.0, true, null, event1, 0.0);
            motor.setPosition(owner, 0.0, 90.0, true, null, event1, 0.0);
            run(0.02);
            assertFalse(event1.isSignaled() || event1.isCanceled(), i + ": " + event1);
            motor.position = 90.0;
            run(SETTLING_TIME);
            assertTrue(event1.isSignaled(), i + ": " + event1);
            assertEquals(i == 1? OWNER: null, motor.getCurrentOwner());
            motor.releaseExclusiveAccess(OWNER);
        }
    }   //testSameEvent

    @Test
    public void testCancel()
    {
        motor.setPosition(OWNER, 0.0, 50.0, true, null, event1, 0.0);
        motor.cancel();
        run(0.02);
        assertTrue(event1.isCanceled());
        assertNull(motor.getCurrentOwner());
    }   //testCancel

    @Test
    public void testOwnerAcquiresDuringMove()
    {
        motor.setPosition(OWNER, 0.0, 50.0, true, null, event1, 0.0);
        assertTrue(motor.acquireExclusiveAccess(OWNER));
        motor.position = 50.0;
        run(SETTLING_TIME);
        assertTrue(event1.isSignaled());
        // The owner acquired it, so the motor must not release it.
        assertEquals(OWNER, motor.getCurrentOwner());
        motor.releaseExclusiveAccess(OWNER);
    }   //testOwnerAcquiresDuringMove

    @Test
    public void testImpossibleMove()
    {
        motor.setPosition(OWNER, 0.0, 50.0, true, null, event1, 0.0);
        // It can't move down, the lower limit switch is active.
        limitSwitchActive = true;
        motor.setPosition(OWNER, 0.0, -20.0, true, null, event2, 0.0);
        run(0.02);
        assertTrue(event2.isCanceled());
        assertNull(motor.getCurrentOwner());
        motor.setPosition(null, 0.0, -20.0, true, null, event1, 0.0);
        assertTrue(event1.isCanceled());
    }   //testImpossibleMove

    @Test
    public void testConstantPower()
    {
        // Nothing would release the ownership if the second call took it over.
        motor.setPower(OWNER, 0.0, 0.5, 0.0, null);
        motor.setPower(OWNER, 0.0, 0.0, 0.0, null);
        run(0.02);
        assertNull(motor.getCurrentOwner());
        motor.setPower(OWNER, 0.0, 0.5, 0.1, event1);
        motor.setPower(OWNER, 0.0, 0.3, 0.1, event2);
        run(0.03);
        assertTrue(event1.isCanceled());
        assertRunning(motor, event2);
        run(0.15);
        assertCompleted(motor, event2);
    }   //testConstantPower

    @Test
    public void testServo()
    {
        servo.setPosition(OWNER, 0.0, 0.1, event1, 0.1);
        servo.setPosition(OWNER, 0.0, 0.9, event2, 0.1);
        run(0.03);
        assertTrue(event1.isCanceled());
        assertRunning(servo, event2);
        run(0.15);
        assertCompleted(servo, event2);
        // Already there.
        servo.setPosition(OWNER, 0.0, 0.9, event1, 0.1);
        run(0.02);
        assertCompleted(servo, event1);
        // Without a timeout.
        servo.setPosition(OWNER, 0.0, 0.2, event1, 0.0);
        run(0.02);
        assertCompleted(servo, event1);
    }   //testServo

    @Test
    public void testServoSameEvent()
    {
        servo.setPosition(null, 0.0, 0.1, event1, 0.2);
        run(0.1);
        servo.setPosition(null, 0.0, 0.9, event1, 0.2);
        run(0.15);
        assertFalse(event1.isSignaled() || event1.isCanceled());
        run(0.1);
        assertTrue(event1.isSignaled());
    }   //testServoSameEvent

    @Test
    public void testServoStepRate()
    {
        servo.setPosition(OWNER, 0.0, 0.1, 5.0, event1);
        servo.setPosition(OWNER, 0.0, 0.9, 5.0, event2);
        run(0.03);
        assertTrue(event1.isCanceled());
        assertRunning(servo, event2);
        run(0.3);
        assertCompleted(servo, event2);
        assertEquals(0.9, servo.getLogicalPosition(), 1.0e-6);
    }   //testServoStepRate

    @Test
    public void testIntake()
    {
        TrcRollerIntake intake = new TrcRollerIntake(
            "intake", motor, new TrcRollerIntake.IntakeParams().setPowerLevels(0.6, -0.4, 0.0), null, null);

        intake.setPower(OWNER, 0.0, 0.5, 0.1, event1);
        intake.setPower(OWNER, 0.0, 0.3, 0.1, event2);
        run(0.03);
        assertTrue(event1.isCanceled());
        assertRunning(intake, event2);
        run(0.15);
        assertCompleted(intake, event2);
        assertNull(motor.getCurrentOwner());
        intake.setPower(OWNER, 0.0, 0.5, 0.0, null);
        intake.setPower(OWNER, 0.0, 0.0, 0.0, null);
        run(0.02);
        assertNull(intake.getCurrentOwner());
        intake.eject();
        assertEquals(-0.4, intake.getPower(), 1.0e-6);
        intake.cancel();
    }   //testIntake

    @Test
    public void testAutoIntake()
    {
        TrcRollerIntake intake = new TrcRollerIntake(
            "intake", motor, new TrcRollerIntake.IntakeParams().setPowerLevels(0.6, -0.6, 0.0), null,
            new TrcRollerIntake.TriggerParams(
                new SimTrigger(), TrcRollerIntake.TriggerAction.FinishOnTrigger, TrcTrigger.TriggerMode.OnBoth, null,
                null));

        // Two events and the same one, acquired by the intake and no owner.
        for (int i = 0; i < 4; i++)
        {
            String owner = i < 2? OWNER: null;
            TrcEvent secondEvent = i%2 == 0? event2: event1;

            intake.autoIntake(owner, 0.0, event1, 0.3);
            run(0.1);
            intake.autoIntake(owner, 0.0, secondEvent, 0.3);
            run(0.1);
            if (i%2 == 0) assertTrue(event1.isCanceled());
            assertFalse(secondEvent.isSignaled() || secondEvent.isCanceled(), i + ": " + secondEvent);
            assertEquals(0.6, intake.getPower(), 1.0e-6);
            assertEquals(owner, intake.getCurrentOwner());
            run(0.3);
            assertTrue(secondEvent.isCanceled());
            assertEquals(0.0, intake.getPower(), 1.0e-6);
            assertNull(intake.getCurrentOwner());
            assertNull(motor.getCurrentOwner());
        }
    }   //testAutoIntake

    @Test
    public void testClaw()
    {
        TrcServoClaw claw = new TrcServoClaw(
            "claw", servo, new TrcServoClaw.ClawParams().setOpenCloseParams(0.1, 0.1, 0.9, 0.1), null);

        claw.open(OWNER, event1);
        claw.close(OWNER, event2);
        run(0.03);
        assertTrue(event1.isCanceled());
        assertRunning(claw, event2);
        run(0.15);
        assertCompleted(claw, event2);
        assertNull(servo.getCurrentOwner());
    }   //testClaw

    @Test
    public void testDifferentialServoWrist()
    {
        TrcDifferentialServoWrist wrist = new TrcDifferentialServoWrist(
            "wrist", servo, new SimServo("servo2"), new TrcDifferentialServoWrist.WristParams());

        // Acquired by the wrist, and no owner.
        for (String owner: new String[] {OWNER, null})
        {
            wrist.setPosition(owner, 0.0, 10.0, 0.0, event1, 0.2);
            run(0.1);
            wrist.setPosition(owner, 0.0, -10.0, 0.0, event2, 0.2);
            run(0.15);
            assertTrue(event1.isCanceled());
            assertFalse(event2.isSignaled() || event2.isCanceled());
            assertEquals(owner, wrist.getCurrentOwner());
            run(0.1);
            assertCompleted(wrist, event2);
        }
    }   //testDifferentialServoWrist

}   //class TrcOwnershipTest
