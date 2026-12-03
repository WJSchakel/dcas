package org.opentrafficsim.dcas.tactical;

import org.djunits.value.vdouble.scalar.Acceleration;
import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Length;
import org.opentrafficsim.base.DistancedObject;
import org.opentrafficsim.base.parameters.ParameterException;
import org.opentrafficsim.base.parameters.ParameterTypes;
import org.opentrafficsim.core.gtu.GtuException;
import org.opentrafficsim.core.gtu.TurnIndicatorStatus;
import org.opentrafficsim.core.gtu.plan.operational.OperationalPlan;
import org.opentrafficsim.core.network.NetworkException;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.operational.LaneOperationalPlanBuilder;
import org.opentrafficsim.road.gtu.operational.SimpleOperationalPlan;

/**
 * Tactical planner that can be ordered to perform an emergency stop: braking at a given deceleration to a stand-still, with
 * hazard lights on, and remaining at stand-still. Scenarios use this to let a vehicle in traffic suddenly brake and stop. Until
 * the emergency stop is started, the tactical planner behaves as normal.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public interface EmergencyStop
{

    /** Duration of each operational plan during an emergency stop. */
    Duration PLAN_DURATION = Duration.ofSI(0.5);

    /**
     * Starts an emergency stop. From the next operational plan onwards, the vehicle brakes to a stand-still.
     * @param deceleration deceleration (positive value)
     */
    void startEmergencyStop(Acceleration deceleration);

    /**
     * Returns whether the vehicle is performing an emergency stop (or has stopped because of it).
     * @return whether the vehicle is performing an emergency stop
     */
    boolean isEmergencyStopping();

    /**
     * Returns an operational plan of an emergency stop: braking at the given deceleration in the current lane, or standing still
     * once stopped, with hazard lights on.
     * @param gtu GTU
     * @param deceleration deceleration (positive value)
     * @return operational plan of an emergency stop
     * @throws GtuException when the plan cannot be created
     * @throws NetworkException when the plan cannot be created
     * @throws ParameterException when the lane change duration parameter is missing
     */
    static OperationalPlan emergencyStopPlan(final LaneBasedGtu gtu, final Acceleration deceleration)
            throws GtuException, NetworkException, ParameterException
    {
        gtu.setTurnIndicatorStatus(TurnIndicatorStatus.HAZARD);
        Acceleration acceleration = gtu.getSpeed().si > 0.0 ? deceleration.neg() : Acceleration.ZERO;
        return LaneOperationalPlanBuilder.buildPlanFromSimplePlan(gtu, new SimpleOperationalPlan(acceleration, PLAN_DURATION),
                gtu.getParameters().getParameter(ParameterTypes.LCDUR), new DistancedObject<>(Length.ZERO, Length.ZERO));
    }

}
