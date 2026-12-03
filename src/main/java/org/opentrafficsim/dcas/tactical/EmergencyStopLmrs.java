package org.opentrafficsim.dcas.tactical;

import org.djunits.value.vdouble.scalar.Acceleration;
import org.djunits.value.vdouble.scalar.Duration;
import org.djutils.draw.point.DirectedPoint2d;
import org.opentrafficsim.base.parameters.ParameterException;
import org.opentrafficsim.core.gtu.GtuException;
import org.opentrafficsim.core.gtu.plan.operational.OperationalPlan;
import org.opentrafficsim.core.network.NetworkException;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.perception.LanePerception;
import org.opentrafficsim.road.gtu.tactical.following.CarFollowingModel;
import org.opentrafficsim.road.gtu.tactical.lmrs.Lmrs;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.Cooperation;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.GapAcceptance;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.Synchronization;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.Tailgating;

/**
 * LMRS (human driver without DCAS) that can be ordered to perform an emergency stop. Until then it is exactly the LMRS.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class EmergencyStopLmrs extends Lmrs implements EmergencyStop
{

    /** Deceleration of the emergency stop, {@code null} if no emergency stop. */
    private Acceleration emergencyDeceleration;

    /**
     * Constructor, as for {@link Lmrs}.
     * @param carFollowingModel car-following model
     * @param gtu GTU
     * @param lanePerception perception
     * @param synchronization type of synchronization
     * @param cooperation type of cooperation
     * @param gapAcceptance gap-acceptance
     * @param tailgating tail gating
     */
    public EmergencyStopLmrs(final CarFollowingModel carFollowingModel, final LaneBasedGtu gtu,
            final LanePerception lanePerception, final Synchronization synchronization, final Cooperation cooperation,
            final GapAcceptance gapAcceptance, final Tailgating tailgating)
    {
        super(carFollowingModel, gtu, lanePerception, synchronization, cooperation, gapAcceptance, tailgating);
    }

    @Override
    public OperationalPlan generateOperationalPlan(final Duration startTime, final DirectedPoint2d locationAtStartTime)
            throws GtuException, NetworkException, ParameterException
    {
        if (this.emergencyDeceleration != null)
        {
            return EmergencyStop.emergencyStopPlan(getGtu(), this.emergencyDeceleration);
        }
        return super.generateOperationalPlan(startTime, locationAtStartTime);
    }

    @Override
    public void startEmergencyStop(final Acceleration deceleration)
    {
        this.emergencyDeceleration = deceleration;
    }

    @Override
    public boolean isEmergencyStopping()
    {
        return this.emergencyDeceleration != null;
    }

}
