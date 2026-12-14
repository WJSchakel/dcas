package org.opentrafficsim.dcas.tactical;

import org.djunits.value.vdouble.scalar.Acceleration;
import org.opentrafficsim.base.OtsRuntimeException;
import org.opentrafficsim.base.parameters.ParameterTypeAcceleration;
import org.opentrafficsim.base.parameters.ParameterTypeDuration;
import org.opentrafficsim.base.parameters.constraint.NumericConstraint;
import org.opentrafficsim.core.gtu.plan.operational.OperationalPlanException;
import org.opentrafficsim.dcas.scenario.tools.Assumptions;
import org.opentrafficsim.road.gtu.perception.RelativeLane;
import org.opentrafficsim.road.gtu.perception.categories.neighbors.NeighborsPerception;
import org.opentrafficsim.road.gtu.tactical.TacticalContextEgo;

/**
 * Function that sets the car-following acceleration in DCAS.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class DcasFunctionCarFollowing implements DcasFunction
{

    /** Maximum deceleration DCAS may perform. */
    public static final ParameterTypeAcceleration MAX_B_FOLLOW = new ParameterTypeAcceleration("maxBFollow",
            "Maximum deceleration DCAS may perform", Assumptions.get().dcas().cf().maxBFollow(), NumericConstraint.POSITIVE);

    /** Maximum deceleration DCAS may perform on new leader. */
    public static final ParameterTypeAcceleration MAX_B_RELAX =
            new ParameterTypeAcceleration("maxBRelax", "Maximum deceleration DCAS may perform on new leader",
                    Assumptions.get().dcas().cf().maxBRelax(), NumericConstraint.POSITIVE);

    /** Critical TTC below which stronger maximum deceleration is allowed. */
    public static final ParameterTypeDuration TTC_CRIT =
            new ParameterTypeDuration("ttcCrit", "Critical TTC below which stronger maximum deceleration is allowed",
                    Assumptions.get().dcas().cf().ttcCrit(), NumericConstraint.POSITIVE);

    /** Stronger deceleration allowed for small TTC values. */
    public static final ParameterTypeAcceleration MAX_B_CRIT =
            new ParameterTypeAcceleration("maxBCrit", "Stronger deceleration allowed for small TTC values",
                    Assumptions.get().dcas().cf().maxBCrit(), NumericConstraint.POSITIVE);

    /** Leader ID for which relaxed mode is enabled. */
    private String leaderId;

    /** Whether car-following is in relaxed mode due to a new leader. */
    private boolean inRelaxation = false;

    @Override
    public DcasFunctionResult apply(final TacticalContextEgo context, final DcasSystemInterface dcas)
    {

        try
        {
            Acceleration acceleration = dcas.getCarFollowingAcceleration(context, RelativeLane.CURRENT);

            // relaxation
            Acceleration maxBRelax = dcas.getSetting(MAX_B_RELAX).neg();
            var leaders =
                    context.getPerception().getPerceptionCategory(NeighborsPerception.class).getLeaders(RelativeLane.CURRENT);
            if (leaders.isEmpty())
            {
                this.inRelaxation = false;
                this.leaderId = null;
            }
            else if (!leaders.first().getId().equals(this.leaderId) || this.inRelaxation)
            {
                this.inRelaxation = acceleration.si < maxBRelax.si;
                this.leaderId = leaders.first().getId();
            }

            // maxB dependent on TTC and relaxation
            Acceleration maxB;
            var maxNormalParam = this.inRelaxation ? MAX_B_RELAX : MAX_B_FOLLOW;
            if (leaders.isEmpty() || leaders.first().getSpeed().si > context.getSpeed().si)
            {
                maxB = dcas.getSetting(maxNormalParam).neg();
            }
            else
            {
                double dv = context.getSpeed().si - leaders.first().getSpeed().si;
                double ttc = leaders.first().getDistance().si / dv;
                maxB = dcas.getSetting(ttc <= dcas.getSetting(TTC_CRIT).si ? MAX_B_CRIT : maxNormalParam).neg();
            }

            if (acceleration.lt(maxB))
            {
                dcas.setSystemAcceleration(maxB);
                return DcasFunctionResult.TRANSITION_OF_CONTROL;
            }

            dcas.setSystemAcceleration(acceleration);
            return DcasFunctionResult.NONE;
        }
        catch (OperationalPlanException ex)
        {
            throw new OtsRuntimeException("Unable to determine relaxed new leader car-following of DCAS system.", ex);
        }

    }

}
