/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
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

package trclibtest.controller;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.util.Random;

import trclib.controller.TrcPidController;

/**
 * This class implements JUnit tests for the no-oscillation mode of TrcPidController: it is on target within the
 * tolerance or as soon as it has passed the target, and which side it approaches the target from is determined again
 * when the target moves, but not when the target only changes by a rounding error.
 */
public class TrcPidControllerTest
{
    private static final double TOLERANCE = 0.4;

    private double input;
    private TrcPidController pidCtrl;

    /**
     * This method creates the PID controller before each test.
     */
    @BeforeEach
    public void setUp()
    {
        input = 0.0;
        pidCtrl = new TrcPidController(
            "testPidCtrl", new TrcPidController.PidCoefficients(1.0, 0.0, 0.0), () -> input);
        pidCtrl.setAbsoluteSetPoint(true);
        pidCtrl.setNoOscillation(true);
    }   //setUp

    /**
     * This method moves the input, calculates the PID control for the target and checks if it is on target.
     *
     * @param newInput specifies the new input.
     * @param target specifies the target.
     * @return true if it is on target, false otherwise.
     */
    private boolean isOnTarget(double newInput, double target)
    {
        input = newInput;
        pidCtrl.calculate(input, target);
        return pidCtrl.isOnTarget(TOLERANCE);
    }   //isOnTarget

    /**
     * This method verifies that it is on target within the tolerance, without having to settle.
     */
    @Test
    public void withinToleranceIsOnTarget()
    {
        assertFalse(isOnTarget(5.0, 10.0));
        assertTrue(isOnTarget(9.7, 10.0));
    }   //withinToleranceIsOnTarget

    /**
     * This method verifies that jumping over the whole tolerance is on target, from both directions.
     */
    @Test
    public void passingTargetIsOnTarget()
    {
        assertFalse(isOnTarget(5.0, 10.0));
        assertFalse(isOnTarget(8.0, 10.0));
        assertTrue(isOnTarget(12.0, 10.0));

        pidCtrl.reset();
        assertFalse(isOnTarget(15.0, 10.0));
        assertTrue(isOnTarget(8.0, 10.0));
    }   //passingTargetIsOnTarget

    /**
     * This method verifies that a target that moves to the other side of the input isn't taken for passing it.
     */
    @Test
    public void movedTargetIsNotOnTarget()
    {
        assertFalse(isOnTarget(5.0, 10.0));
        assertFalse(isOnTarget(5.0, 0.0));
        assertFalse(isOnTarget(4.0, 0.0));
        assertTrue(isOnTarget(-2.0, 0.0));
    }   //movedTargetIsNotOnTarget

    /**
     * This method verifies that passing the target is always detected if the target is calculated again in every loop
     * from the input, like the heading target of the Pure Pursuit drive. It then changes by a rounding error.
     */
    @Test
    public void roundingErrorIsNotMovedTarget()
    {
        Random random = new Random(1);
        int numChanged = 0, numPassed = 0;

        for (int i = 0; i < 2000; i++)
        {
            double target = 340.0*random.nextDouble() - 170.0;
            double reference = 360.0*random.nextDouble() - 180.0;
            // The last input before the target and the first one after it, both outside of the tolerance.
            double before = target - TOLERANCE - 0.1 - random.nextDouble();
            double after = target + TOLERANCE + 0.1 + random.nextDouble();
            double targetBefore = target - before + reference + before;
            double targetAfter = target - after + reference + after;

            pidCtrl.reset();
            assertFalse(isOnTarget(reference + before, targetBefore));
            if (targetAfter != targetBefore) numChanged++;
            if (isOnTarget(reference + after, targetAfter)) numPassed++;
        }
        // Make sure that this tests something.
        assertTrue(numChanged > 0);
        assertEquals(2000, numPassed);
    }   //roundingErrorIsNotMovedTarget

}   //class TrcPidControllerTest
