package org.opentrafficsim.dcas.scenario.tools;

import org.djunits.value.vdouble.scalar.Acceleration;
import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.scalar.Speed;
import org.opentrafficsim.dcas.tactical.DcasMrmState;

/**
 * Data container for all assumptions. Any changes to this class need to be reflected in the resource file
 * {@code assumptions.json}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @param scenario scenario assumptions
 * @param dcas DCAS assumptions
 * @param human human assumptions
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public record Assumptions(Scenario scenario, Dcas dcas, Human human)
{

    /** Singleton instance returned by {@code get()}. */
    private static final Assumptions ASSUMPTIONS = Serialization.fromJsonResource("/assumptions.json", Assumptions.class);

    /**
     * Returns instance from JSON file. This method may be called often as it returns a cached version.
     * @return instance from JSON file
     */
    public static Assumptions get()
    {
        return ASSUMPTIONS;
    }

    /**
     * Scenario assumptions.
     * @param penetrationLow low DCAS penetration rate (vehicle has DCAS)
     * @param penetrationHigh high DCAS penetration rate (vehicle has DCAS)
     * @param activationRate rate of activation on vehicles with DCAS
     * @param tocNonResponseRate DCAS driver transition-of-control non-response rate
     * @param fOverEst fraction of drivers that over-estimates stimuli (safer for speed difference, less safe for distance)
     */
    public record Scenario(double penetrationLow, double penetrationHigh, double activationRate, double tocNonResponseRate,
            double fOverEst)
    {
    }

    /**
     * DCAS assumptions.
     * @param dtDcas DCAS system time step
     * @param tocEscDcas time after which a Transition Of Control request is escalated
     * @param sensorRange DCAS sensor range
     * @param ttcEb time to collision regarding emergency braking
     * @param maxBEb maximum deceleration DCAS may perform for emergency braking
     * @param humanLikeMatrix whether to apply human-like behavior for matrix signs
     * @param cf car-following assumptions
     * @param gap gap-acceptance settings
     * @param lc lane-change settings
     * @param mrm Minimum Risk Maneuver
     */
    public record Dcas(Duration dtDcas, Duration tocEscDcas, Length sensorRange, Duration ttcEb, Acceleration maxBEb,
            boolean humanLikeMatrix, CarFollowing cf, GapAcceptance gap, LaneChange lc, Mrm mrm)
    {

        /**
         * Car-following assumptions.
         * @param s0 DCAS IDM car-following stopping distance
         * @param T DCAS IDM car-following time headway
         * @param a DCAS IDM car-following acceleration parameter
         * @param b DCAS IDM car-following deceleration parameter
         * @param b0 DCAS IDM car-following adjustment deceleration parameter
         * @param delta DCAS IDM car-following delta parameter
         * @param maxBFollow DCAS maximum deceleration
         * @param maxBRelax DCAS maximum deceleration on new leader
         * @param ttcCrit critical TTC below which stronger maximum deceleration is allowed
         * @param maxBCrit stronger deceleration allowed for small TTC values
         */
        public record CarFollowing(Length s0, Duration T, Acceleration a, Acceleration b, Acceleration b0, double delta,
                Acceleration maxBFollow, Acceleration maxBRelax, Duration ttcCrit, Acceleration maxBCrit)
        {
        }

        /**
         * Gap-acceptance assumptions.
         * @param minTtcDcas DCAS LC minimum TTC
         * @param minTDcas DCAS LC minimum time headway
         * @param lcDcas DCAS is able to change lane
         * @param shoulderDcas DCAS is able to perform MRM to the shoulder
         * @param vGhost assumed speed of vehicle at sensor range when checking gap if there is no speed limit
         * @param dvGhostMrm additional speed of assumed ghost vehicle for MRM
         */
        public record GapAcceptance(Duration minTtcDcas, Duration minTDcas, boolean lcDcas, boolean shoulderDcas, Speed vGhost,
                Speed dvGhostMrm)
        {
        }

        /**
         * Lane-change assumptions.
         * @param xNetwork DCAS extent over which it knows the network
         * @param infraLc distance remaining per lane change where DCAS starts to change lane
         * @param infraToc distance remaining per lane change where DCAS starts to request a Transition Of Control
         * @param infraMrm distance remaining per lane change where DCAS starts to perform s Minimum Risk Maneuver
         * @param dvLeft speed gain for which to consider a left lane change
         * @param vCong speed below which the vehicle considers to be in congestion
         * @param vNoCong speed above which the vehicle no longer considers to be in congestion
         */
        public record LaneChange(Length xNetwork, Length infraLc, Length infraToc, Length infraMrm, Speed dvLeft, Speed vCong,
                Speed vNoCong)
        {
        }

        /**
         * Minimum Risk Maneuver.
         * @param maxBMrmDcas maximum deceleration DCAS may perform for Transition Of Control
         * @param seekTimeout time after which {@link DcasMrmState#SEEK_SHOULDER} changes to
         *            {@link DcasMrmState#NEXT_TO_SHOULDER}
         * @param nextToShoulderSpeed speed to slow down to in {@link DcasMrmState#NEXT_TO_SHOULDER}
         * @param nextToShoulderTimeout time after which {@link DcasMrmState#NEXT_TO_SHOULDER} changes to
         *            {@link DcasMrmState#STOP_IN_LANE}
         */
        public record Mrm(Acceleration maxBMrmDcas, Duration seekTimeout, Speed nextToShoulderSpeed,
                Duration nextToShoulderTimeout)
        {
        }

    }

    /**
     * Human assumptions.
     * @param tdTocLow task-demand during low level request for Transition Of Control
     * @param tdTocHigh task-demand during high level request for Transition Of Control
     * @param tauStim duration over which a stimulus has to be persistent for action
     * @param tauMin minimum perception delay (default 0.32s)
     * @param tauMax maximum perception delay (default 1.19s)
     */
    public record Human(double tdTocLow, double tdTocHigh, Duration tauStim, Duration tauMin, Duration tauMax)
    {
    }
}
