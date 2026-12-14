package org.opentrafficsim.dcas.tactical;

import org.djunits.value.vdouble.scalar.Acceleration;
import org.djunits.value.vdouble.scalar.Length;
import org.opentrafficsim.base.parameters.ParameterException;
import org.opentrafficsim.base.parameters.ParameterTypeSpeed;
import org.opentrafficsim.base.parameters.ParameterTypes;
import org.opentrafficsim.base.parameters.constraint.NumericConstraint;
import org.opentrafficsim.core.gtu.plan.operational.OperationalPlanException;
import org.opentrafficsim.dcas.scenario.tools.Assumptions;
import org.opentrafficsim.road.gtu.perception.RelativeLane;
import org.opentrafficsim.road.gtu.perception.categories.neighbors.NeighborsPerception;
import org.opentrafficsim.road.gtu.tactical.TacticalContextEgo;

/**
 * DCAS function that will prevent right overtakes in free flow.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class DcasFunctionNoRightOvertake implements DcasFunction
{

    /** Speed below which the vehicle considers to be in congestion. */
    public static final ParameterTypeSpeed V_CONG =
            new ParameterTypeSpeed("vCong", "Speed below which the vehicle considers to be in congestion",
                    Assumptions.get().dcas().lc().vCong(), NumericConstraint.POSITIVE);

    /** Speed above which the vehicle no longer considers to be in congestion. */
    public static final ParameterTypeSpeed V_NO_CONG =
            new ParameterTypeSpeed("vNoCong", "Speed above which the vehicle no longer considers to be in congestion",
                    Assumptions.get().dcas().lc().vNoCong(), NumericConstraint.POSITIVE);

    /** Whether we are in congestion. */
    private boolean inCongestion;

    @Override
    public DcasFunctionResult apply(final TacticalContextEgo context, final DcasSystemInterface dcas)
            throws OperationalPlanException, ParameterException
    {
        double speed = context.getSpeed().si;
        this.inCongestion = this.inCongestion ? speed <= dcas.getSetting(V_NO_CONG).si : speed < dcas.getSetting(V_CONG).si;

        if (!this.inCongestion)
        {
            return DcasFunctionResult.NONE;
        }

        var leaders = context.getPerception().getPerceptionCategory(NeighborsPerception.class).getLeaders(RelativeLane.LEFT);
        if (leaders.isEmpty())
        {
            return DcasFunctionResult.NONE;
        }

        var leader = leaders.underlyingWithDistance().next();
        Length x = Length.ofSI(
                leader.distance().si - dcas.getSetting(ParameterTypes.T).si * speed - dcas.getSetting(ParameterTypes.S0).si);
        Acceleration a = dcas.getComfortableAcceleration(context, x, leader.object().getSpeed(), 1.0);
        dcas.setSystemAcceleration(a);

        return DcasFunctionResult.NONE;
    }

}
