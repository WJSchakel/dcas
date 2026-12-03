package org.opentrafficsim.dcas.scenario.tools;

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
import org.opentrafficsim.road.gtu.tactical.util.ConflictUtil;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.LmrsParameters;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.LmrsUtil;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.Tailgating;
import org.opentrafficsim.road.network.Lane;
import org.opentrafficsim.road.network.Shoulder;
import org.opentrafficsim.road.network.speed.SpeedLimits;

/**
 * Scripted driver of a cutting-in vehicle. The driver follows its leader with the IDM+ (exact perception, no lane changes),
 * until it finds a target in an adjacent lane: the first vehicle behind it in that lane, of a type the {@link CutInMonitor}
 * accepts as target, that approaches at least at the minimum closing speed. When the time headway of that target to this
 * vehicle, at the moment this vehicle will enter the target lane, drops below the time headway of the drawn {@link Maneuver},
 * the driver cuts in, regardless of the target (this is an aggressive driver), but only if there is room behind the leader in
 * the target lane. The moment of entering is predicted assuming constant speeds, after the indicator phase and (with EDGE lane
 * bookkeeping) part of the lateral movement. A target that is already much closer than the drawn time headway is skipped. The
 * maneuver may include:
 * <ul>
 * <li>an indicator phase before the lane change. During the indicator phase, and the lane change, the lane change desire of
 * the driver is set to 1 (parameter {@code dLeft} or {@code dRight}), which is how human drivers (LMRS) perceive an intention
 * to merge in front of them. DCAS responds to the indicator itself. Without indicator, there are no such cues.</li>
 * <li>braking after entering the target lane, e.g. because of slower traffic ahead or to take an exit.</li>
 * </ul>
 * After the cut-in the driver accelerates to the drawn desired speed after the cut-in. When the target is no longer acceptable,
 * or the gap is gone, at the end of the indicator phase, the attempt is aborted and the driver searches for a new target after
 * some time.
 * <p>
 * The lateral movement takes the lane change duration of the maneuver. When the target lane is entered depends on the lane
 * bookkeeping of the vehicle: with {@code START} at the start of the lateral movement, with {@code EDGE} when the reference point
 * crosses the lane edge, i.e. half-way. Vehicles in the target lane respond to the cutting-in vehicle as their leader from that
 * moment on (only DCAS responds earlier, to the indicator).
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class CutInPlanner extends AbstractLaneBasedTacticalPlanner implements WithDesiredSpeed
{

    /** Time step, short so that the cut-in starts close to the intended time headway. */
    private static final Duration STEP = Duration.ofSI(0.1);

    /** No desired lateral deviation. */
    private static final DistancedObject<Length> NO_DEVIATION = new DistancedObject<>(Length.ZERO, Length.ZERO);

    /** Minimum gap between the rear of this vehicle and the front of the target, at the start and when entering [m]. */
    private static final double MIN_GAP = 2.0;

    /**
     * Fraction of the lane change duration after which the reference point crosses the lane edge, i.e. when the target lane is
     * entered with EDGE lane bookkeeping. The lateral movement of OTS starts gently, test runs showed 0.6.
     */
    private static final double ENTRY_FRACTION = 0.6;

    /**
     * Band below the drawn time headway, within which the expected time headway at entering should be [s]. A target that is
     * already closer, e.g. when the driver enters the zone, is skipped. In this way the time headway at entering follows the
     * drawn distribution, unless speeds change.
     */
    private static final double THW_BAND = 0.15;

    /** Minimum gap to the leader in the target lane [m]. */
    private static final double MIN_LEADER_GAP = 10.0;

    /** Minimum time headway to the leader in the target lane [s]. */
    private static final double MIN_LEADER_HEADWAY = 0.5;

    /** Minimum time-to-collision to a slower leader in the target lane [s]. */
    private static final double MIN_LEADER_TTC = 4.0;

    /** Lateral deviation from the lane center below which a vehicle is settled in its lane [m]. */
    private static final double SETTLED_DEVIATION = 0.3;

    /** Time after an aborted attempt before a new target is searched [s]. */
    private static final double RETRY_DELAY = 3.0;

    /** Speed below which the cutting-in vehicle stops braking [m/s]. */
    private static final double MIN_BRAKE_SPEED = 30.0 / 3.6;

    /** Monitor, which decides on acceptable targets, and is informed of the cut-in. */
    private final CutInMonitor monitor;

    /** Maneuver. */
    private final Maneuver maneuver;

    /** Phase. */
    private Phase phase = Phase.SEARCHING;

    /** Direction of the cut-in. */
    private LateralDirectionality direction = LateralDirectionality.NONE;

    /** Target, i.e. the vehicle in front of which this vehicle cuts in. */
    private LaneBasedGtu target;

    /** Target lane, set at the start of the lane change. */
    private Lane targetLane;

    /** Start time of the current phase [s]. */
    private double phaseStart = Double.NaN;

    /** Time from which a new target may be searched [s]. */
    private double retryAfter = Double.NEGATIVE_INFINITY;

    /** Desired speed at the last step. */
    private Speed desiredSpeed;

    /**
     * Constructor.
     * @param carFollowingModel car-following model
     * @param gtu GTU
     * @param lanePerception perception
     * @param monitor monitor, which decides on acceptable targets, and is informed of the cut-in
     * @param maneuver maneuver
     */
    public CutInPlanner(final CarFollowingModel carFollowingModel, final LaneBasedGtu gtu, final LanePerception lanePerception,
            final CutInMonitor monitor, final Maneuver maneuver)
    {
        super(carFollowingModel, gtu, lanePerception);
        this.monitor = monitor;
        this.maneuver = maneuver;
    }

    @Override
    public OperationalPlan generateOperationalPlan(final Duration startTime, final DirectedPoint2d locationAtStartTime)
            throws GtuException, NetworkException, ParameterException
    {
        TacticalContextEgo context = new TacticalContextEgo(getGtu());
        this.desiredSpeed = context.getDesiredSpeed();
        double now = startTime.si;
        Acceleration acceleration = context.getCarFollowingAcceleration();
        LateralDirectionality laneChange = LateralDirectionality.NONE;

        // search a target
        if (this.phase.equals(Phase.SEARCHING) && now >= this.retryAfter && this.monitor.isInZone(getGtu())
                && Math.abs(getGtu().getDeviation().si) < SETTLED_DEVIATION)
        {
            Optional<Candidate> candidate = findCandidate();
            if (candidate.isPresent())
            {
                this.direction = candidate.get().direction();
                this.target = candidate.get().target();
                this.phaseStart = now;
                this.phase = this.maneuver.indicates() ? Phase.INDICATING : Phase.CHANGING;
            }
        }

        // end of the indicator phase
        if (this.phase.equals(Phase.INDICATING) && now - this.phaseStart >= this.maneuver.indicatorTime() - 1e-9)
        {
            if (isStillPossible())
            {
                this.phase = Phase.CHANGING;
            }
            else
            {
                this.monitor.attemptAborted(getGtu(), this.target);
                this.phase = Phase.SEARCHING;
                this.direction = LateralDirectionality.NONE;
                this.target = null;
                this.retryAfter = now + RETRY_DELAY;
            }
        }

        // lane change, until the target lane is entered
        if (this.phase.equals(Phase.CHANGING))
        {
            if (this.targetLane == null)
            {
                this.targetLane = getGtu().getLane().getAdjacentLane(this.direction, getGtu().getType())
                        .orElseThrow(() -> new GtuException("No lane to cut in to for " + getGtu().getId()));
                this.phaseStart = now;
                // inform the monitor before the plan is build, as with START lane bookkeeping the target lane is entered then
                this.monitor.startEvent(getGtu(), this.target, this.direction, this.maneuver, this.targetLane);
            }
            if (getGtu().getLane().equals(this.targetLane))
            {
                this.phaseStart = now;
                this.phase = this.maneuver.brakes() ? Phase.BRAKING : Phase.DONE;
                if (this.phase.equals(Phase.DONE))
                {
                    applySpeedAfterCutIn();
                }
            }
            else
            {
                // keep changing lane (EDGE bookkeeping), and do not run in to the leader in the target lane
                laneChange = this.direction;
                acceleration = Acceleration.min(acceleration, followLeader(context, relativeLane(this.direction)));
            }
        }

        // braking after entering the target lane
        if (this.phase.equals(Phase.BRAKING))
        {
            if (now - this.phaseStart < this.maneuver.brakeDuration() && getGtu().getSpeed().si > MIN_BRAKE_SPEED)
            {
                acceleration = Acceleration.min(acceleration, Acceleration.ofSI(-this.maneuver.brakeDeceleration()));
            }
            else
            {
                this.phase = Phase.DONE;
                applySpeedAfterCutIn();
            }
        }

        setSignals();
        acceleration = getGtu().getVehicleModel().boundAcceleration(acceleration, getGtu());
        return LaneOperationalPlanBuilder.buildPlanFromSimplePlan(getGtu(),
                new SimpleOperationalPlan(acceleration, STEP, laneChange), Duration.ofSI(this.maneuver.laneChangeDuration()),
                NO_DEVIATION);
    }

    /**
     * Finds a target in an adjacent lane, left before right.
     * @return target, empty if there is no target
     * @throws ParameterException when a parameter is missing
     */
    private Optional<Candidate> findCandidate() throws ParameterException
    {
        LanePerception perception = getPerception();
        NeighborsPerception neighbors = perception.getPerceptionCategoryOptional(NeighborsPerception.class).orElseThrow();
        InfrastructurePerception infrastructure =
                perception.getPerceptionCategoryOptional(InfrastructurePerception.class).orElseThrow();
        double speed = getGtu().getSpeed().si;
        for (LateralDirectionality lat : new LateralDirectionality[] {LateralDirectionality.LEFT, LateralDirectionality.RIGHT})
        {
            RelativeLane lane = relativeLane(lat);
            if (!perception.getLaneStructure().exists(lane))
            {
                continue;
            }
            LaneRecord laneRecord = perception.getLaneStructure().getRootRecord(lane);
            if (laneRecord == null || laneRecord.getLane() instanceof Shoulder
                    || !infrastructure.getLegalLaneChangePossibility(RelativeLane.CURRENT, lat).gt0()
                    || neighbors.isGtuAlongside(lat))
            {
                continue;
            }
            PerceptionCollectable<PerceivedGtu, LaneBasedGtu> followers = neighbors.getFollowers(lane);
            if (followers.isEmpty())
            {
                continue;
            }
            DistancedObject<LaneBasedGtu> follower = followers.underlyingWithDistance().next();
            LaneBasedGtu candidate = follower.object();
            if (!this.monitor.isEligibleTarget(candidate) || Math.abs(candidate.getDeviation().si) > SETTLED_DEVIATION)
            {
                continue;
            }
            double targetSpeed = candidate.getSpeed().si;
            double closingSpeed = targetSpeed - speed;
            if (closingSpeed < this.monitor.getMinClosingSpeed())
            {
                continue;
            }
            // gap when entering the target lane: after the indicator phase, and with EDGE bookkeeping after part of the lateral
            // movement, assuming constant speeds
            double timeToEntry = this.maneuver.indicatorTime()
                    + (getGtu().getBookkeeping().isEdge() ? ENTRY_FRACTION * this.maneuver.laneChangeDuration() : 0.0);
            double gap = follower.distance().si - Math.max(0.0, closingSpeed) * timeToEntry;
            double timeHeadway = gap / Math.max(targetSpeed, 1.0);
            if (gap < MIN_GAP || follower.distance().si < MIN_GAP || timeHeadway > this.maneuver.timeHeadway()
                    || timeHeadway < this.maneuver.timeHeadway() - THW_BAND || !hasRoomBehindLeader(neighbors, lane, speed))
            {
                continue;
            }
            return Optional.of(new Candidate(lat, candidate));
        }
        return Optional.empty();
    }

    /**
     * Returns whether the cut-in in front of the target is still possible, at the end of the indicator phase.
     * @return whether the cut-in in front of the target is still possible
     * @throws ParameterException when a parameter is missing
     */
    private boolean isStillPossible() throws ParameterException
    {
        if (!this.monitor.isEligibleTarget(this.target))
        {
            return false;
        }
        NeighborsPerception neighbors = getPerception().getPerceptionCategoryOptional(NeighborsPerception.class).orElseThrow();
        RelativeLane lane = relativeLane(this.direction);
        if (neighbors.isGtuAlongside(this.direction))
        {
            return false;
        }
        PerceptionCollectable<PerceivedGtu, LaneBasedGtu> followers = neighbors.getFollowers(lane);
        if (followers.isEmpty())
        {
            return false;
        }
        DistancedObject<LaneBasedGtu> follower = followers.underlyingWithDistance().next();
        // gap when entering the target lane, with EDGE bookkeeping after part of the lateral movement
        double closingSpeed = Math.max(0.0, this.target.getSpeed().si - getGtu().getSpeed().si);
        double timeToEntry = getGtu().getBookkeeping().isEdge() ? ENTRY_FRACTION * this.maneuver.laneChangeDuration() : 0.0;
        return follower.object().equals(this.target) && follower.distance().si >= MIN_GAP
                && follower.distance().si - closingSpeed * timeToEntry >= MIN_GAP
                && hasRoomBehindLeader(neighbors, lane, getGtu().getSpeed().si);
    }

    /**
     * Returns whether there is room behind the leader in the target lane.
     * @param neighbors neighbors perception
     * @param lane target lane
     * @param speed own speed [m/s]
     * @return whether there is room behind the leader in the target lane
     */
    private static boolean hasRoomBehindLeader(final NeighborsPerception neighbors, final RelativeLane lane,
            final double speed)
    {
        PerceptionCollectable<PerceivedGtu, LaneBasedGtu> leaders = neighbors.getLeaders(lane);
        if (leaders.isEmpty())
        {
            return true;
        }
        DistancedObject<LaneBasedGtu> leader = leaders.underlyingWithDistance().next();
        double gap = leader.distance().si;
        double closingSpeed = speed - leader.object().getSpeed().si;
        return gap >= Math.max(MIN_LEADER_GAP, MIN_LEADER_HEADWAY * speed)
                && (closingSpeed <= 0.0 || gap / closingSpeed >= MIN_LEADER_TTC);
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
     * Sets the turn indicator, and the lane change desire (which is how human drivers perceive the intention to change lane).
     * Both indicate the cut-in during the indicator phase and the lateral movement, but only if the maneuver includes an
     * indicator phase.
     * @throws ParameterException when a parameter cannot be set
     */
    private void setSignals() throws ParameterException
    {
        boolean moving = this.phase.equals(Phase.INDICATING) || this.phase.equals(Phase.CHANGING)
                || (!this.phase.equals(Phase.SEARCHING) && Math.abs(getGtu().getDeviation().si) > SETTLED_DEVIATION);
        boolean signal = moving && this.maneuver.indicates();
        boolean left = signal && this.direction.isLeft();
        boolean right = signal && this.direction.isRight();
        getGtu().setTurnIndicatorStatus(
                left ? TurnIndicatorStatus.LEFT : (right ? TurnIndicatorStatus.RIGHT : TurnIndicatorStatus.NONE));
        getGtu().getParameters().setParameter(LmrsParameters.DLEFT, left ? 1.0 : 0.0);
        getGtu().getParameters().setParameter(LmrsParameters.DRIGHT, right ? 1.0 : 0.0);
    }

    /**
     * Sets the desired speed after the cut-in.
     * @throws ParameterException when the parameter cannot be set
     */
    private void applySpeedAfterCutIn() throws ParameterException
    {
        getGtu().getParameters().setParameter(ParameterTypes.FSPEED, this.maneuver.speedFactorAfter());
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
     * Phase of the cut-in.
     */
    public enum Phase
    {
        /** Searching a target. */
        SEARCHING,

        /** Indicating before the lane change. */
        INDICATING,

        /** Changing lane, until the target lane is entered. */
        CHANGING,

        /** Braking after entering the target lane. */
        BRAKING,

        /** Cut-in done, driving on in the target lane. */
        DONE;
    }

    /**
     * Cut-in maneuver of a driver.
     * @param timeHeadway time headway of the target to this vehicle when entering the target lane, below which the driver cuts
     *            in [s]
     * @param indicatorTime duration of the indicator phase before the lane change, 0 for no indicator at all [s]
     * @param laneChangeDuration duration of the lateral movement [s]
     * @param brakeDeceleration deceleration after entering the target lane, 0 for no braking [m/s2]
     * @param brakeDuration duration of braking after entering the target lane [s]
     * @param speedFactorAfter desired speed after the cut-in as factor on the speed limit
     */
    public record Maneuver(double timeHeadway, double indicatorTime, double laneChangeDuration, double brakeDeceleration,
            double brakeDuration, double speedFactorAfter)
    {

        /**
         * Returns whether the maneuver includes an indicator phase, and an indicator during the lane change.
         * @return whether the maneuver includes an indicator phase
         */
        public boolean indicates()
        {
            return this.indicatorTime > 0.0;
        }

        /**
         * Returns whether the maneuver includes braking after entering the target lane.
         * @return whether the maneuver includes braking after entering the target lane
         */
        public boolean brakes()
        {
            return this.brakeDeceleration > 0.0 && this.brakeDuration > 0.0;
        }

    }

    /**
     * Candidate target.
     * @param direction direction of the target lane
     * @param target target
     */
    private record Candidate(LateralDirectionality direction, LaneBasedGtu target)
    {
    }

    /**
     * Factory of {@link CutInPlanner}s. The driver has the default parameters of a human driver, with a drawn desired speed
     * factor.
     */
    public static class Factory implements LaneBasedTacticalPlannerFactory<CutInPlanner>
    {

        /** Monitor. */
        private final CutInMonitor monitor;

        /** Supplier of maneuvers. */
        private final Supplier<Maneuver> maneuvers;

        /** Supplier of desired speed factors before the cut-in. */
        private final Supplier<Double> speedFactors;

        /** Car-following model to peek the desired speed and headway of the next GTU. */
        private final CarFollowingModel peekModel = new IdmPlus();

        /**
         * Constructor.
         * @param monitor monitor
         * @param maneuvers supplier of maneuvers
         * @param speedFactors supplier of desired speed factors before the cut-in, i.e. factors on the speed limit
         */
        public Factory(final CutInMonitor monitor, final Supplier<Maneuver> maneuvers, final Supplier<Double> speedFactors)
        {
            this.monitor = monitor;
            this.maneuvers = maneuvers;
            this.speedFactors = speedFactors;
        }

        /**
         * {@inheritDoc} These are the default parameters of a human driver (LMRS), as other drivers use them when they consider
         * this vehicle as leader or follower, e.g. in gap acceptance and social interactions.
         */
        @Override
        public Parameters getParameters(final GtuType gtuType) throws ParameterException
        {
            ParameterSet parameters = new ParameterSet();
            parameters.setDefaultParameters(LmrsUtil.class);
            parameters.setDefaultParameters(LmrsParameters.class);
            parameters.setDefaultParameters(AbstractIdm.class);
            parameters.setDefaultParameters(ConflictUtil.class);
            parameters.setDefaultParameter(ParameterTypes.T0);
            parameters.setDefaultParameter(ParameterTypes.LC_INFO);
            parameters.setDefaultParameter(ParameterTypes.LOOKBACK);
            parameters.setDefaultParameter(ParameterTypes.LOOKAHEAD);
            parameters.setDefaultParameter(ParameterTypes.VCONG);
            parameters.setDefaultParameter(ParameterTypes.LCDUR);
            parameters.setDefaultParameter(Tailgating.RHO);
            parameters.setParameter(ParameterTypes.FSPEED, this.speedFactors.get());
            return parameters;
        }

        @Override
        public CutInPlanner create(final LaneBasedGtu gtu) throws GtuException
        {
            LanePerception perception = new CategoricalLanePerception(gtu);
            perception.addPerceptionCategory(new DirectEgoPerception<LaneBasedGtu, LanePerception>(perception));
            perception.addPerceptionCategory(new DirectNeighborsPerception(perception, PerceivedGtuType.WRAP));
            perception.addPerceptionCategory(new DirectInfrastructurePerception(perception));
            this.monitor.cutterCreated();
            return new CutInPlanner(new IdmPlus(), gtu, perception, this.monitor, this.maneuvers.get());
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
