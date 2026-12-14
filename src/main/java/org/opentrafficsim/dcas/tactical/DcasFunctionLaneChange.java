package org.opentrafficsim.dcas.tactical;

import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.scalar.Speed;
import org.djutils.exceptions.Throw;
import org.opentrafficsim.base.DistancedObject;
import org.opentrafficsim.base.parameters.ParameterException;
import org.opentrafficsim.base.parameters.ParameterTypeLength;
import org.opentrafficsim.base.parameters.ParameterTypeSpeed;
import org.opentrafficsim.base.parameters.constraint.NumericConstraint;
import org.opentrafficsim.core.gtu.plan.operational.OperationalPlanException;
import org.opentrafficsim.core.network.LateralDirectionality;
import org.opentrafficsim.dcas.scenario.tools.Assumptions;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.perception.RelativeLane;
import org.opentrafficsim.road.gtu.perception.categories.DirectInfrastructurePerception;
import org.opentrafficsim.road.gtu.perception.categories.InfrastructurePerception;
import org.opentrafficsim.road.gtu.perception.categories.neighbors.NeighborsPerception;
import org.opentrafficsim.road.gtu.tactical.TacticalContextEgo;
import org.opentrafficsim.road.network.LaneChangeInfo;

/**
 * DCAS function that will perform lane changes for infrastructure, to gain speed, or to keep right. If the lane change is not
 * executed by the system, this function escalates to a Transition Of Control request, or ultimately a Minimum Risk Maneuver.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class DcasFunctionLaneChange implements DcasFunction
{

    /** Length over which DCAS is network and signs aware. */
    public static final ParameterTypeLength X_NETWORK = new ParameterTypeLength("xNetwork",
            "Length over which DCAS is network aware", Assumptions.get().dcas().lc().xNetwork(), NumericConstraint.POSITIVE);

    /** Remaining length per lane change below which DCAS attempts a lane change. */
    public static final ParameterTypeLength X_LC =
            new ParameterTypeLength("xLC", "Remaining length per lane change below which DCAS attempts a lane change",
                    Assumptions.get().dcas().lc().infraLc(), NumericConstraint.POSITIVE);

    /** Remaining length per lane change below which DCAS requests Transition Of Control. */
    public static final ParameterTypeLength X_TOC =
            new ParameterTypeLength("xToc", "Remaining length per lane change below which DCAS requests Transition Of Control",
                    Assumptions.get().dcas().lc().infraToc(), NumericConstraint.POSITIVE);

    /** Remaining length per lane change below which DCAS performs Minimum Risk Maneuver. */
    public static final ParameterTypeLength X_MRM =
            new ParameterTypeLength("xMrm", "Remaining length per lane change below which DCAS performs Minimum Risk Maneuver",
                    Assumptions.get().dcas().lc().infraMrm(), NumericConstraint.POSITIVE);

    /** Speed gain for which to consider a left lane change. */
    public static final ParameterTypeSpeed DV_LEFT =
            new ParameterTypeSpeed("dvLeft", "Speed gain for which to consider a left lane change",
                    Assumptions.get().dcas().lc().dvLeft(), NumericConstraint.POSITIVE);

    @Override
    public DcasFunctionResult apply(final TacticalContextEgo context, final DcasSystemInterface dcas)
            throws OperationalPlanException, ParameterException
    {
        LaneChangeInfo lcInfo = getLaneChangeInfo(context, dcas, RelativeLane.CURRENT);
        if (lcInfo == null)
        {
            return gainSpeed(context, dcas);
        }
        Length distPerLc = lcInfo.remainingDistance().divide(lcInfo.numberOfLaneChanges());
        if (distPerLc.lt(dcas.getSetting(X_MRM)))
        {
            return DcasFunctionResult.MRM;
        }
        if (distPerLc.lt(dcas.getSetting(X_TOC)))
        {
            return DcasFunctionResult.TRANSITION_OF_CONTROL;
        }
        if (distPerLc.lt(dcas.getSetting(X_LC)))
        {
            LateralDirectionality dir = lcInfo.lateralDirectionality();
            switch (dir)
            {
                case LEFT:
                {
                    return DcasFunctionResult.CHANGE_LEFT;
                }
                case RIGHT:
                {
                    return DcasFunctionResult.CHANGE_RIGHT;
                }
                case NONE:
                default:
                    return gainSpeed(context, dcas);
            }
        }
        return gainSpeed(context, dcas);
    }

    /**
     * Returns most critical lane change information, or {@code null} when none within range.
     * @param context tactical context
     * @param dcas DCAS
     * @param lane lane for which to obtain the most critical lane change information
     * @return most critical lane change information, or {@code null} when none within range
     * @throws OperationalPlanException when a perception category is not available
     * @throws ParameterException when a parameter is not available
     */
    private static LaneChangeInfo getLaneChangeInfo(final TacticalContextEgo context, final DcasSystemInterface dcas,
            final RelativeLane lane) throws OperationalPlanException, ParameterException
    {
        /*
         * Note: for now we rely on InfrastructurePerception, which is the perception category for the human model. Current
         * implementations return perfect information, but this may not hold true in the future. We add a defensive check.
         */
        InfrastructurePerception infra = context.getPerception().getPerceptionCategory(InfrastructurePerception.class);
        Throw.when(!(infra instanceof DirectInfrastructurePerception), IllegalStateException.class,
                "DcasFunctionInfrastructure only supports DirectInfrastructurePerception, but encountered %s",
                infra.getClass().getSimpleName());
        Length minDistPerLC = Length.POSITIVE_INFINITY;
        LaneChangeInfo mostCritical = null;
        Length maxRange = dcas.getSetting(X_NETWORK);
        for (LaneChangeInfo lcInfo : infra.getLegalLaneChangeInfo(lane))
        {
            if (lcInfo.remainingDistance().gt(maxRange))
            {
                return mostCritical;
            }
            Length distPerLc = lcInfo.remainingDistance().divide(lcInfo.numberOfLaneChanges());
            if (distPerLc.lt(minDistPerLC))
            {
                minDistPerLC = distPerLc;
                mostCritical = lcInfo;
            }
        }
        return mostCritical;
    }

    /**
     * Consider a lane change to gain speed.
     * @param context tactical context
     * @param dcas DCAS
     * @return function result of considering a gain in speed
     * @throws OperationalPlanException when a perception category is not available
     * @throws ParameterException when a parameter is not available
     */
    private static DcasFunctionResult gainSpeed(final TacticalContextEgo context, final DcasSystemInterface dcas)
            throws OperationalPlanException, ParameterException
    {
        if (!canVoluntaryChange(context, dcas, LateralDirectionality.LEFT))
        {
            return DcasFunctionResult.NONE;
        }

        Speed systemSpeed = dcas.getSystemSpeed(context);
        var neighbors = context.getPerception().getPerceptionCategory(NeighborsPerception.class);
        var curLeaders = neighbors.getLeaders(RelativeLane.CURRENT);
        var leftLeaders = neighbors.getLeaders(RelativeLane.LEFT);
        double dv = dcas.getSetting(DV_LEFT).si;
        if (curLeaders.isEmpty())
        {
            return keepRight(context, dcas);
        }
        double vCurLeader = curLeaders.underlying().next().getSpeed().si;
        if (vCurLeader < systemSpeed.si - dv)
        {
            if (leftLeaders.isEmpty() || leftLeaders.underlying().next().getSpeed().si > vCurLeader)
            {
                return DcasFunctionResult.CHANGE_LEFT;
            }
            return DcasFunctionResult.NONE;
        }
        return keepRight(context, dcas);
    }

    /**
     * Consider a lane change to the right.
     * @param context tactical context
     * @param dcas DCAS
     * @return function result of considering a right lane change
     * @throws OperationalPlanException when a perception category is not available
     * @throws ParameterException when a parameter is not available
     */
    private static DcasFunctionResult keepRight(final TacticalContextEgo context, final DcasSystemInterface dcas)
            throws OperationalPlanException, ParameterException
    {
        if (!canVoluntaryChange(context, dcas, LateralDirectionality.RIGHT))
        {
            return DcasFunctionResult.NONE;
        }

        Speed systemSpeed = dcas.getSystemSpeed(context);
        var leaders = context.getPerception().getPerceptionCategory(NeighborsPerception.class).getLeaders(RelativeLane.RIGHT);
        if (leaders.isEmpty())
        {
            return DcasFunctionResult.CHANGE_RIGHT;
        }
        DistancedObject<LaneBasedGtu> leader = leaders.underlyingWithDistance().next();
        if (leader.object().getSpeed().si > systemSpeed.si)
        {
            return DcasFunctionResult.CHANGE_RIGHT;
        }
        return DcasFunctionResult.NONE;
    }

    /**
     * Returns whether road markings allow a lane change, and whether the most critical lane change information on the
     * prospective lane is beyond X_LC.
     * @param context tactical context
     * @param dcas DCAS
     * @param lat lateral direction of the prospective lane change
     * @return whether road markings and lane change information allow a lane change
     * @throws OperationalPlanException when a perception category is not available
     * @throws ParameterException when a parameter is not available
     */
    private static boolean canVoluntaryChange(final TacticalContextEgo context, final DcasSystemInterface dcas,
            final LateralDirectionality lat) throws OperationalPlanException, ParameterException
    {
        InfrastructurePerception infra = context.getPerception().getPerceptionCategory(InfrastructurePerception.class);
        if (infra.getLegalLaneChangePossibility(RelativeLane.CURRENT, lat).si <= 0.0)
        {
            return false;
        }
        LaneChangeInfo lcInfo = getLaneChangeInfo(context, dcas, new RelativeLane(lat, 1));
        if (lcInfo == null)
        {
            return false;
        }
        Length distPerLc = lcInfo.remainingDistance().divide(lcInfo.numberOfLaneChanges());
        if (distPerLc.lt(dcas.getSetting(X_LC)))
        {
            return false;
        }
        return true;
    }

}
