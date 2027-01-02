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

package trclibtest.subsystem;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import trclib.controller.TrcPidController;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.subsystem.TrcShooter;
import trclibtest.motor.SimMotor;

/**
 * This class implements JUnit tests for the timeouts of TrcShooter: the timeout of an operation that is done or
 * replaced must not stop the flywheel.
 */
public class TrcShooterTest
{
    private static final double MAX_RPM = 6000.0;
    private static final double SETTLING_TIME = TrcPidController.DEF_SETTLING_TIME + 0.05;

    private SimMotor flywheel, tilter;
    private TrcShooter shooter;
    private TrcEvent event1, event2;

    /**
     * This method creates a shooter with a flywheel in power mode and a tilter.
     */
    @BeforeEach
    public void setUp()
    {
        // Ownership errors are printed to the global tracer, which the robot program creates.
        new TrcDbgTrace("FtcOpMode", (level, msg) -> {});
        TrcEvent.registerEventCallback();
        flywheel = new SimMotor("flywheel");
        tilter = new SimMotor("tilter");
        tilter.setPositionPidParameters(
            new TrcMotor.PidParams().setPidCoefficients(0.03, 0.0, 0.0).setPidControlParams(1.0, true), null);
        shooter = new TrcShooter(
            "shooter", flywheel, null, tilter, new TrcShooter.PanTiltParams(1.0, 0.0, 90.0), null, null);
        shooter.enablePowerShootMode(MAX_RPM, null);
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

    @Test
    public void testAimKeepsFlywheelRunning()
    {
        shooter.aimShooter(null, 3000.0, null, null, 30.0, event1, 1.0, null, null, null);
        run(0.05);
        tilter.position = 30.0;
        run(SETTLING_TIME + 0.1);
        assertTrue(event1.isSignaled());
        assertEquals(0.5, flywheel.getPower(), 1.0e-6);
    }   //testAimKeepsFlywheelRunning

    @Test
    public void testTimeoutStopsFlywheel()
    {
        shooter.aimShooter(null, 3000.0, null, null, 30.0, event1, 0.1, null, null, null);
        run(0.2);
        assertTrue(event1.isCanceled());
        assertEquals(0.0, flywheel.getPower(), 1.0e-6);
    }   //testTimeoutStopsFlywheel

    @Test
    public void testSecondAimReplacesFirst()
    {
        shooter.aimShooter(null, 3000.0, null, null, 30.0, event1, 0.2, null, null, null);
        run(0.1);
        shooter.aimShooter(null, 1500.0, null, null, 60.0, event2, 0.0, null, null, null);
        run(0.2);
        assertTrue(event1.isCanceled());
        assertFalse(event2.isSignaled() || event2.isCanceled());
        assertEquals(0.25, flywheel.getPower(), 1.0e-6);
        tilter.position = 60.0;
        run(SETTLING_TIME);
        assertTrue(event2.isSignaled());
    }   //testSecondAimReplacesFirst

}   //class TrcShooterTest
