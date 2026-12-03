package org.opentrafficsim.dcas.scenario.tools;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;

import org.djunits.value.vdouble.scalar.Acceleration;
import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.scalar.Speed;
import org.djutils.draw.point.DirectedPoint2d;
import org.djutils.exceptions.Try;
import org.opentrafficsim.base.DistancedObject;
import org.opentrafficsim.base.parameters.ParameterException;
import org.opentrafficsim.base.parameters.ParameterSet;
import org.opentrafficsim.base.parameters.ParameterTypes;
import org.opentrafficsim.base.parameters.Parameters;
import org.opentrafficsim.core.gtu.GtuException;
import org.opentrafficsim.core.gtu.GtuType;
import org.opentrafficsim.core.gtu.TurnIndicatorStatus;
import org.opentrafficsim.core.gtu.perception.DirectEgoPerception;
import org.opentrafficsim.core.gtu.plan.operational.OperationalPlan;
import org.opentrafficsim.core.network.LateralDirectionality;
import org.opentrafficsim.core.network.NetworkException;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.operational.LaneOperationalPlanBuilder;
import org.opentrafficsim.road.gtu.operational.SimpleOperationalPlan;
import org.opentrafficsim.road.gtu.perception.CategoricalLanePerception;
import org.opentrafficsim.road.gtu.perception.LanePerception;
import org.opentrafficsim.road.gtu.perception.PerceptionCollectable;
import org.opentrafficsim.road.gtu.perception.RelativeLane;
import org.opentrafficsim.road.gtu.perception.categories.DirectInfrastructurePerception;
import org.opentrafficsim.road.gtu.perception.categories.InfrastructurePerception;
import org.opentrafficsim.road.gtu.perception.categories.neighbors.DirectNeighborsPerception;
import org.opentrafficsim.road.gtu.perception.categories.neighbors.NeighborsPerception;
import org.opentrafficsim.road.gtu.perception.categories.neighbors.PerceivedGtuType;
import org.opentrafficsim.road.gtu.perception.object.PerceivedGtu;
import org.opentrafficsim.road.gtu.perception.structure.LaneRecord;
import org.opentrafficsim.road.gtu.tactical.AbstractLaneBasedTacticalPlanner;
import org.opentrafficsim.road.gtu.tactical.LaneBasedTacticalPlannerFactory;
import org.opentrafficsim.road.gtu.tactical.TacticalContextEgo;
import org.opentrafficsim.road.gtu.tactical.WithDesiredSpeed;
import org.opentrafficsim.road.gtu.tactical.following.AbstractIdm;
import org.opentrafficsim.road.gtu.tactical.following.CarFollowingModel;
import org.opentrafficsim.road.gtu.tactical.following.IdmPlus;
import org.opentrafficsim.road.gtu.tactical.util.CarFollowingUtil;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.LmrsParameters;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.Tailgating;
import org.opentrafficsim.road.network.Lane;
import org.opentrafficsim.road.network.Shoulder;
import org.opentrafficsim.road.network.speed.SpeedLimits;

import nl.tudelft.simulation.jstats.streams.StreamInterface;

/**
 * Scripted driver of a cut-out vehicle. The driver keeps its lane and follows its leader with the IDM+ (exact perception), until
 * a cut-out is possible. The only other lane change is to overtake another cut-out vehicle directly ahead, as two cut-out vehicles
 * behind each other would block each other's cut-out (a cut-out vehicle is no ego vehicle). A cut-out requires, within the zone
 * of the {@link CutOutMonitor}:
 * <ul>
 * <li>an eligible ego vehicle directly behind, i.e. a vehicle of a type the monitor accepts, at a time headway the monitor
 * accepts, and settled in the lane;</li>
 * <li>free road ahead, to place the stopped vehicle at the time-to-collision of the drawn {@link Maneuver};</li>
 * <li>an acceptable gap in an adjacent lane. As this is an evasive maneuver the driver accepts small gaps. If both adjacent lanes
 * are acceptable, the direction is random.</li>
 * </ul>
 * The driver then cuts out: it changes lane immediately, keeping its speed (unless the leader in the target lane requires
 * braking). The position of the stopped vehicle is fixed at that moment, at the drawn time-to-collision ahead in the lane. The
 * monitor places the stopped vehicle there once the cut-out vehicle has left the lane, which reveals it to the ego vehicle. With
 * {@code EDGE} lane bookkeeping the vehicle leaves the lane when its reference point crosses the lane edge, which is after about
 * 70% of the lateral movement as OTS re-plans the lateral path every time step. With {@code START} lane bookkeeping it leaves the
 * lane at the start of the lateral movement.
 * <p>
 * The stopped vehicle only appears at the reveal because OTS has no occlusion. Had it been there before, it would be perceived
 * through the cut-out vehicle: human drivers (LMRS) perceive it as second leader in their multi-anticipative car-following model,
 * and their lane change desire anticipates on all vehicles ahead in the lane. The same holds for the driver of a DCAS vehicle,
 * whose lane change desire leads to lane change requests to DCAS. Placing it at the reveal models that it is hidden behind the
 * cut-out vehicle, for all drivers and DCAS alike.
 * <p>
 * During the cut-out the indicator is on if the maneuver includes the indicator, and during overtaking it is always on. The lane
 * change desire of the driver is then also set to 1 (parameter {@code dLeft} or {@code dRight}), which is how human drivers
 * (LMRS) in the target lane perceive the intention to merge in front of them. After the cut-out the driver continues in the
 * target lane.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class CutOutPlanner extends AbstractLaneBasedTacticalPlanner implements WithDesiredSpeed
{

    /** Time step, short so that the cut-out starts close to the intended time-to-collision. */
    private static final Duration STEP = Duration.ofSI(0.1);

    /** No desired lateral deviation. */
    private static final DistancedObject<Length> NO_DEVIATION = new DistancedObject<>(Length.ZERO, Length.ZERO);

    /** Lateral deviation from the lane center below which a vehicle is settled in its lane [m]. */
    private static final double SETTLED_DEVIATION = 0.3;

    /** Minimum free space between the stopped vehicle and the next vehicle ahead of it, when it is placed [m]. */
    private static final double OBJECT_SPACE = 10.0;

    /** Minimum distance between the stopped vehicle and the end of the lane [m]. */
    private static final double END_SPACE = 100.0;

    /** Minimum gap to the follower in the target lane [m]. */
    private static final double MIN_LAG_GAP = 5.0;

    /** Minimum time headway of the follower in the target lane [s]. */
    private static final double MIN_LAG_HEADWAY = 0.5;

    /** Minimum time-to-collision of a faster follower in the target lane [s]. */
    private static final double MIN_LAG_TTC = 3.0;

    /** Minimum gap to the leader in the target lane [m]. */
    private static final double MIN_LEAD_GAP = 10.0;

    /** Minimum time headway to the leader in the target lane [s]. */
    private static final double MIN_LEAD_HEADWAY = 0.5;

    /** Minimum time-to-collision to a slower leader in the target lane [s]. */
    private static final double MIN_LEAD_TTC = 4.0;

    /** Distance within which another cut-out vehicle ahead is overtaken [m]. */
    private static final double OVERTAKE_DISTANCE = 150.0;

    /**
     * Factor on the minimum gaps, time headways and times-to-collision of the gap acceptance when overtaking, a normal lane
     * change rather than the evasive cut-out. Vehicles in the target lane only respond to the vehicle once it enters their lane,
     * which with EDGE lane bookkeeping is late in the lateral movement.
     */
    private static final double OVERTAKE_GAP_FACTOR = 2.0;

    /** Monitor, which decides on eligible ego vehicles, and places the stopped vehicle. */
    private final CutOutMonitor monitor;

    /** Maneuver. */
    private final Maneuver maneuver;

    /** Random stream for the direction of the cut-out. */
    private final StreamInterface stream;

    /** Phase. */
    private Phase phase = Phase.SEARCHING;

    /** Direction of the current or last lateral movement (cut-out or overtaking). */
    private LateralDirectionality direction = LateralDirectionality.NONE;

    /** Target lane, set at the start of the cut-out. */
    private Lane targetLane;

    /** Number of the event of the monitor, set at the start of the cut-out. */
    private int eventId;

    /** Target lane of a lane change to overtake another cut-out vehicle, {@code null} if not overtaking. */
    private Lane overtakeLane;

    /** Whether the driver indicates during the current lateral movement. */
    private boolean indicate;

    /** Desired speed at the last step. */
    private Speed desiredSpeed;

    /**
     * Constructor.
     * @param carFollowingModel car-following model
     * @param gtu GTU
     * @param lanePerception perception
     * @param monitor monitor, which decides on eligible ego vehicles, and places the stopped vehicle
     * @param maneuver maneuver
     * @param stream random stream for the direction of the cut-out
     */
    public CutOutPlanner(final CarFollowingModel carFollowingModel, final LaneBasedGtu gtu, final LanePerception lanePerception,
            final CutOutMonitor monitor, final Maneuver maneuver, final StreamInterface stream)
    {
        super(carFollowingModel, gtu, lanePerception);
        this.monitor = monitor;
        this.maneuver = maneuver;
        this.stream = stream;
    }

    @Override
    public OperationalPlan generateOperationalPlan(final Duration startTime, final DirectedPoint2d locationAtStartTime)
            throws GtuException, NetworkException, ParameterException
    {
        TacticalContextEgo context = new TacticalContextEgo(getGtu());
        this.desiredSpeed = context.getDesiredSpeed();
        Acceleration acceleration = context.getCarFollowingAcceleration();
        LateralDirectionality laneChange = LateralDirectionality.NONE;
        Duration laneChangeDuration = Duration.ofSI(this.maneuver.laneChangeDuration());

        if (this.phase.equals(Phase.SEARCHING))
        {
            // a lane change to overtake another cut-out vehicle ends once in the target lane
            if (this.overtakeLane != null && getGtu().getLane().equals(this.overtakeLane))
            {
                this.overtakeLane = null;
            }
            if (this.overtakeLane == null && isSettled(getGtu()))
            {
                // search a moment to cut out
                if (this.monitor.isInZone(getGtu()))
                {
                    Optional<Trigger> trigger = findTrigger();
                    if (trigger.isPresent())
                    {
                        Lane lane = getGtu().getLane();
                        this.direction = trigger.get().direction();
                        this.indicate = this.maneuver.indicator();
                        this.targetLane = lane.getAdjacentLane(this.direction, getGtu().getType())
                                .orElseThrow(() -> new GtuException("No lane to cut out to for " + getGtu().getId()));
                        this.phase = Phase.CUTTING_OUT;
                        this.eventId = this.monitor.startEvent(getGtu(), trigger.get().ego(), trigger.get().egoGap(), lane,
                                this.targetLane, this.maneuver, trigger.get().objectRear());
                    }
                }
                // a cut-out vehicle directly ahead blocks both cut-outs (cut-out vehicles are no ego vehicles), so overtake it
                if (this.phase.equals(Phase.SEARCHING))
                {
                    startOvertaking();
                }
            }
            if (this.overtakeLane != null)
            {
                laneChange = this.direction;
                acceleration = Acceleration.min(acceleration, followLeader(context, relativeLane(this.direction)));
                laneChangeDuration = getGtu().getParameters().getParameter(ParameterTypes.LCDUR);
            }
        }

        // the cut-out is done once the target lane is entered (after about 70% of the lateral movement with EDGE bookkeeping, at
        // the start with START), which reveals the stopped vehicle
        if (this.phase.equals(Phase.CUTTING_OUT) && getGtu().getLane().equals(this.targetLane))
        {
            this.phase = Phase.DONE;
            this.monitor.revealObject(this.eventId);
        }
        if (this.phase.equals(Phase.CUTTING_OUT))
        {
            // keep changing lane, keep speed and ignore the stopped vehicle, but do not run in to the leader in the target lane
            laneChange = this.direction;
            acceleration = Acceleration.min(Acceleration.ZERO, followLeader(context, relativeLane(this.direction)));
        }

        setSignals();
        acceleration = getGtu().getVehicleModel().boundAcceleration(acceleration, getGtu());
        return LaneOperationalPlanBuilder.buildPlanFromSimplePlan(getGtu(),
                new SimpleOperationalPlan(acceleration, STEP, laneChange), laneChangeDuration, NO_DEVIATION);
    }

    /**
     * Starts a lane change to overtake a cut-out vehicle directly ahead, if there is an acceptable gap. Left is preferred.
     * @throws ParameterException when a parameter is missing
     * @throws GtuException when there is no adjacent lane
     */
    private void startOvertaking() throws ParameterException, GtuException
    {
        LanePerception perception = getPerception();
        NeighborsPerception neighbors = perception.getPerceptionCategoryOptional(NeighborsPerception.class).orElseThrow();
        PerceptionCollectable<PerceivedGtu, LaneBasedGtu> leaders = neighbors.getLeaders(RelativeLane.CURRENT);
        if (leaders.isEmpty())
        {
            return;
        }
        DistancedObject<LaneBasedGtu> leader = leaders.underlyingWithDistance().next();
        if (leader.distance().si > OVERTAKE_DISTANCE || !this.monitor.isCutOutVehicle(leader.object()))
        {
            return;
        }
        for (LateralDirectionality lat : new LateralDirectionality[] {LateralDirectionality.LEFT, LateralDirectionality.RIGHT})
        {
            if (isGapAcceptable(perception, neighbors, lat, getGtu().getSpeed().si, OVERTAKE_GAP_FACTOR))
            {
                this.direction = lat;
                this.indicate = true;
                this.overtakeLane = getGtu().getLane().getAdjacentLane(lat, getGtu().getType())
                        .orElseThrow(() -> new GtuException("No lane to overtake in for " + getGtu().getId()));
                return;
            }
        }
    }

    /**
     * Returns whether the vehicle is settled in its lane: not changing lane and close to the lane center.
     * @param gtu vehicle
     * @return whether the vehicle is settled in its lane
     */
    static boolean isSettled(final LaneBasedGtu gtu)
    {
        return gtu.getLaneChangeDirection().isNone() && Math.abs(gtu.getDeviation().si) < SETTLED_DEVIATION;
    }

    /**
     * Returns the cut-out to start now, if all conditions are met.
     * @return cut-out to start now, empty if the conditions are not met
     * @throws ParameterException when a parameter is missing
     */
    private Optional<Trigger> findTrigger() throws ParameterException
    {
        LanePerception perception = getPerception();
        NeighborsPerception neighbors = perception.getPerceptionCategoryOptional(NeighborsPerception.class).orElseThrow();
        double speed = getGtu().getSpeed().si;
        if (speed < this.monitor.getMinSpeed())
        {
            return noTrigger("cut-out vehicle too slow");
        }

        // eligible ego vehicle directly behind, at an accepted time headway
        PerceptionCollectable<PerceivedGtu, LaneBasedGtu> followers = neighbors.getFollowers(RelativeLane.CURRENT);
        if (followers.isEmpty())
        {
            return noTrigger("no follower");
        }
        DistancedObject<LaneBasedGtu> follower = followers.underlyingWithDistance().next();
        LaneBasedGtu ego = follower.object();
        Optional<String> ineligible = this.monitor.egoIneligibility(ego);
        if (ineligible.isPresent())
        {
            return noTrigger(ineligible.get());
        }
        if (!isSettled(ego) || ego.getSpeed().si < this.monitor.getMinSpeed())
        {
            return noTrigger("follower changing lane or too slow");
        }
        if (!this.monitor.isAcceptedHeadway(follower.distance().si / ego.getSpeed().si))
        {
            return noTrigger("follower time headway out of range");
        }

        // free road ahead to place the stopped vehicle, at the drawn time-to-collision
        double distance = this.maneuver.ttc() * speed;
        double objectLength = this.monitor.getObjectLength();
        PerceptionCollectable<PerceivedGtu, LaneBasedGtu> leaders = neighbors.getLeaders(RelativeLane.CURRENT);
        if (!leaders.isEmpty()
                && leaders.underlyingWithDistance().next().distance().si < distance + objectLength + OBJECT_SPACE)
        {
            return noTrigger("no free road ahead");
        }
        Lane lane = getGtu().getLane();
        double objectRear = getGtu().getPosition(lane, getGtu().getFront()).si + distance;
        if (objectRear + objectLength + END_SPACE > lane.getLength().si)
        {
            return noTrigger("end of the road");
        }

        // direction with an acceptable gap, random if both are acceptable
        List<LateralDirectionality> directions = new ArrayList<>();
        for (LateralDirectionality lat : new LateralDirectionality[] {LateralDirectionality.LEFT, LateralDirectionality.RIGHT})
        {
            if (isGapAcceptable(perception, neighbors, lat, speed, 1.0))
            {
                directions.add(lat);
            }
        }
        if (directions.isEmpty())
        {
            return noTrigger("no gap in an adjacent lane");
        }
        int index = Math.min(directions.size() - 1, (int) (this.stream.nextDouble() * directions.size()));
        return Optional.of(new Trigger(directions.get(index), ego, follower.distance().si, objectRear));
    }

    /**
     * Registers why the cut-out cannot start now, and returns no trigger.
     * @param reason reason
     * @return empty
     */
    private Optional<Trigger> noTrigger(final String reason)
    {
        this.monitor.countNoTrigger(reason);
        return Optional.empty();
    }

    /**
     * Returns whether the gap in the adjacent lane is acceptable for a lane change.
     * @param perception perception
     * @param neighbors neighbors perception
     * @param lat direction, LEFT or RIGHT
     * @param speed own speed [m/s]
     * @param factor factor on the minimum gaps, time headways and times-to-collision; 1 for the cut-out (an evasive maneuver
     *            with small gaps)
     * @return whether the gap in the adjacent lane is acceptable for a lane change
     * @throws ParameterException when a parameter is missing
     */
    private static boolean isGapAcceptable(final LanePerception perception, final NeighborsPerception neighbors,
            final LateralDirectionality lat, final double speed, final double factor) throws ParameterException
    {
        RelativeLane lane = relativeLane(lat);
        if (!perception.getLaneStructure().exists(lane))
        {
            return false;
        }
        LaneRecord laneRecord = perception.getLaneStructure().getRootRecord(lane);
        InfrastructurePerception infrastructure =
                perception.getPerceptionCategoryOptional(InfrastructurePerception.class).orElseThrow();
        if (laneRecord == null || laneRecord.getLane() instanceof Shoulder
                || !infrastructure.getLegalLaneChangePossibility(RelativeLane.CURRENT, lat).gt0()
                || neighbors.isGtuAlongside(lat))
        {
            return false;
        }
        PerceptionCollectable<PerceivedGtu, LaneBasedGtu> followers = neighbors.getFollowers(lane);
        if (!followers.isEmpty())
        {
            DistancedObject<LaneBasedGtu> follower = followers.underlyingWithDistance().next();
            double followerSpeed = follower.object().getSpeed().si;
            double gap = follower.distance().si;
            double closingSpeed = followerSpeed - speed;
            if (gap < factor * Math.max(MIN_LAG_GAP, MIN_LAG_HEADWAY * followerSpeed)
                    || (closingSpeed > 0.0 && gap / closingSpeed < factor * MIN_LAG_TTC))
            {
                return false;
            }
        }
        PerceptionCollectable<PerceivedGtu, LaneBasedGtu> leaders = neighbors.getLeaders(lane);
        if (!leaders.isEmpty())
        {
            DistancedObject<LaneBasedGtu> leader = leaders.underlyingWithDistance().next();
            double gap = leader.distance().si;
            double closingSpeed = speed - leader.object().getSpeed().si;
            if (gap < factor * Math.max(MIN_LEAD_GAP, MIN_LEAD_HEADWAY * speed)
                    || (closingSpeed > 0.0 && gap / closingSpeed < factor * MIN_LEAD_TTC))
            {
                return false;
            }
        }
        return true;
    }

    /**
     * Returns the acceleration to follow the leader in the given lane.
     * @param context tactical context
     * @param lane lane
     * @return acceleration to follow the leader in the given lane, infinite if there is no leader
     * @throws ParameterException when a parameter is missing
     */
    private Acceleration followLeader(final TacticalContextEgo context, final RelativeLane lane) throws ParameterException
    {
        if (!getPerception().getLaneStructure().exists(lane))
        {
            return Acceleration.POSITIVE_INFINITY;
        }
        PerceptionCollectable<PerceivedGtu, LaneBasedGtu> leaders =
                getPerception().getPerceptionCategoryOptional(NeighborsPerception.class).orElseThrow().getLeaders(lane);
        return leaders.isEmpty() ? Acceleration.POSITIVE_INFINITY : CarFollowingUtil.followSingleLeader(context, leaders.first());
    }

    /**
     * Sets the turn indicator, and the lane change desire (which is how human drivers perceive the intention to change lane),
     * during a lateral movement: always to overtake another cut-out vehicle, and during the cut-out if the maneuver includes
     * the indicator.
     * @throws ParameterException when a parameter cannot be set
     */
    private void setSignals() throws ParameterException
    {
        boolean moving = this.phase.equals(Phase.CUTTING_OUT) || this.overtakeLane != null
                || Math.abs(getGtu().getDeviation().si) > SETTLED_DEVIATION;
        boolean signal = moving && this.indicate;
        boolean left = signal && this.direction.isLeft();
        boolean right = signal && this.direction.isRight();
        getGtu().setTurnIndicatorStatus(
                left ? TurnIndicatorStatus.LEFT : (right ? TurnIndicatorStatus.RIGHT : TurnIndicatorStatus.NONE));
        getGtu().getParameters().setParameter(LmrsParameters.DLEFT, left ? 1.0 : 0.0);
        getGtu().getParameters().setParameter(LmrsParameters.DRIGHT, right ? 1.0 : 0.0);
    }

    /**
     * Returns the adjacent relative lane in the given direction.
     * @param lat direction, LEFT or RIGHT
     * @return adjacent relative lane in the given direction
     */
    private static RelativeLane relativeLane(final LateralDirectionality lat)
    {
        return lat.isLeft() ? RelativeLane.LEFT : RelativeLane.RIGHT;
    }

    @Override
    public Speed getDesiredSpeed()
    {
        return this.desiredSpeed;
    }

    /**
     * Returns the phase.
     * @return phase
     */
    public Phase getPhase()
    {
        return this.phase;
    }

    /**
     * Returns the maneuver.
     * @return maneuver
     */
    public Maneuver getManeuver()
    {
        return this.maneuver;
    }

    /**
     * Phase of the cut-out vehicle.
     */
    public enum Phase
    {
        /** Searching a moment to cut out. */
        SEARCHING,

        /** Changing lane, until the target lane is entered. */
        CUTTING_OUT,

        /** Cut-out done, driving on in the target lane. */
        DONE;
    }

    /**
     * Cut-out maneuver of a driver.
     * @param ttc time-to-collision of the cut-out vehicle to the stopped vehicle, at the start of the cut-out [s]
     * @param laneChangeDuration duration of the lateral movement [s]
     * @param indicator whether the driver uses the indicator during the lateral movement
     */
    public record Maneuver(double ttc, double laneChangeDuration, boolean indicator)
    {
    }

    /**
     * Cut-out to start.
     * @param direction direction of the cut-out
     * @param ego ego vehicle, directly behind the cut-out vehicle
     * @param egoGap gap between the rear of the cut-out vehicle and the front of the ego vehicle [m]
     * @param objectRear position of the rear of the stopped vehicle on the lane [m]
     */
    private record Trigger(LateralDirectionality direction, LaneBasedGtu ego, double egoGap, double objectRear)
    {
    }

    /**
     * Factory of {@link CutOutPlanner}s. The driver has default IDM+ parameters, with a drawn desired speed factor.
     */
    public static class Factory implements LaneBasedTacticalPlannerFactory<CutOutPlanner>
    {

        /** Monitor. */
        private final CutOutMonitor monitor;

        /** Supplier of maneuvers. */
        private final Supplier<Maneuver> maneuvers;

        /** Supplier of desired speed factors. */
        private final Supplier<Double> speedFactors;

        /** Random stream for the direction of cut-outs. */
        private final StreamInterface stream;

        /** Car-following model to peek the desired speed and headway of the next GTU. */
        private final CarFollowingModel peekModel = new IdmPlus();

        /**
         * Constructor.
         * @param monitor monitor
         * @param maneuvers supplier of maneuvers
         * @param speedFactors supplier of desired speed factors, i.e. factors on the speed limit
         * @param stream random stream for the direction of cut-outs
         */
        public Factory(final CutOutMonitor monitor, final Supplier<Maneuver> maneuvers, final Supplier<Double> speedFactors,
                final StreamInterface stream)
        {
            this.monitor = monitor;
            this.maneuvers = maneuvers;
            this.speedFactors = speedFactors;
            this.stream = stream;
        }

        @Override
        public Parameters getParameters(final GtuType gtuType) throws ParameterException
        {
            ParameterSet parameters = new ParameterSet();
            // human drivers (LMRS) also read parameters of their neighbors, e.g. Tmin in gap acceptance and rho for social
            // pressure, so all default parameters are set
            parameters.setDefaultParameters(ParameterTypes.class);
            parameters.setDefaultParameters(AbstractIdm.class);
            parameters.setDefaultParameters(LmrsParameters.class);
            parameters.setDefaultParameter(Tailgating.RHO);
            parameters.setParameter(ParameterTypes.FSPEED, this.speedFactors.get());
            return parameters;
        }

        @Override
        public CutOutPlanner create(final LaneBasedGtu gtu) throws GtuException
        {
            LanePerception perception = new CategoricalLanePerception(gtu);
            perception.addPerceptionCategory(new DirectEgoPerception<>(perception));
            perception.addPerceptionCategory(new DirectNeighborsPerception(perception, PerceivedGtuType.WRAP));
            perception.addPerceptionCategory(new DirectInfrastructurePerception(perception));
            this.monitor.registerCutOutVehicle(gtu);
            return new CutOutPlanner(new IdmPlus(), gtu, perception, this.monitor, this.maneuvers.get(), this.stream);
        }

        @Override
        public Optional<Speed> peekDesiredSpeed(final GtuType gtuType, final SpeedLimits speedLimits,
                final Speed maxVehicleSpeed, final Parameters parameters) throws GtuException
        {
            return Optional.of(Try.assign(() -> this.peekModel.desiredSpeed(parameters, speedLimits, maxVehicleSpeed),
                    IllegalStateException.class, "Parameter for desired speed missing."));
        }

        @Override
        public Optional<Length> peekDesiredHeadway(final GtuType gtuType, final Speed speed, final Parameters parameters)
                throws GtuException
        {
            return Optional.of(Try.assign(() -> this.peekModel.desiredHeadway(parameters, speed), IllegalStateException.class,
                    "Parameter for desired headway missing."));
        }

    }

}
