package org.opentrafficsim.dcas.scenario.tools;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

import org.djunits.unit.SpeedUnit;
import org.djunits.value.vdouble.scalar.Acceleration;
import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.scalar.Speed;
import org.djutils.draw.point.DirectedPoint2d;
import org.djutils.event.Event;
import org.djutils.event.EventListener;
import org.opentrafficsim.base.DistancedObject;
import org.opentrafficsim.base.parameters.ParameterException;
import org.opentrafficsim.base.parameters.ParameterSet;
import org.opentrafficsim.base.parameters.ParameterTypes;
import org.opentrafficsim.base.parameters.Parameters;
import org.opentrafficsim.core.gtu.Gtu;
import org.opentrafficsim.core.gtu.GtuCharacteristics;
import org.opentrafficsim.core.gtu.GtuException;
import org.opentrafficsim.core.gtu.GtuType;
import org.opentrafficsim.core.gtu.RelativePosition;
import org.opentrafficsim.core.gtu.perception.DirectEgoPerception;
import org.opentrafficsim.core.gtu.plan.operational.OperationalPlan;
import org.opentrafficsim.core.network.NetworkException;
import org.opentrafficsim.core.network.Node;
import org.opentrafficsim.core.network.route.Route;
import org.opentrafficsim.dcas.scenario.tools.CutOutPlanner.Maneuver;
import org.opentrafficsim.dcas.tactical.Dcas.TocRequestLevel;
import org.opentrafficsim.dcas.tactical.DcasTacticalPlanner;
import org.opentrafficsim.dcas.tactical.DcasUserInterface.DcasState;
import org.opentrafficsim.road.gtu.CollisionDetector;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.VehicleModel;
import org.opentrafficsim.road.gtu.generator.characteristics.LaneBasedGtuCharacteristics;
import org.opentrafficsim.road.gtu.operational.LaneOperationalPlanBuilder;
import org.opentrafficsim.road.gtu.operational.SimpleOperationalPlan;
import org.opentrafficsim.road.gtu.perception.CategoricalLanePerception;
import org.opentrafficsim.road.gtu.perception.LanePerception;
import org.opentrafficsim.road.gtu.perception.categories.DirectInfrastructurePerception;
import org.opentrafficsim.road.gtu.perception.categories.neighbors.DirectNeighborsPerception;
import org.opentrafficsim.road.gtu.perception.categories.neighbors.PerceivedGtuType;
import org.opentrafficsim.road.gtu.perception.mental.FactorEstimation;
import org.opentrafficsim.road.gtu.strategical.LaneBasedStrategicalRoutePlannerFactory;
import org.opentrafficsim.road.gtu.tactical.AbstractLaneBasedTacticalPlanner;
import org.opentrafficsim.road.gtu.tactical.LaneBasedTacticalPlannerFactory;
import org.opentrafficsim.road.gtu.tactical.WithDesiredSpeed;
import org.opentrafficsim.road.gtu.tactical.following.AbstractIdm;
import org.opentrafficsim.road.gtu.tactical.following.IdmPlus;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.LmrsParameters;
import org.opentrafficsim.road.gtu.tactical.util.lmrs.Tailgating;
import org.opentrafficsim.road.network.Lane;
import org.opentrafficsim.road.network.LanePosition;
import org.opentrafficsim.road.network.RoadNetwork;
import org.opentrafficsim.road.network.object.LaneBasedObject;

/**
 * Monitor of the cut-out scenario. It decides which vehicles are eligible as ego vehicle of a cut-out, places the stopped vehicle
 * that a cut-out reveals, and follows every cut-out event:
 * <ul>
 * <li>start: the cut-out vehicle starts its lateral movement, which fixes the position of the stopped vehicle ahead of it, at
 * the drawn time-to-collision;</li>
 * <li>reveal: the cut-out vehicle has left the lane, the stopped vehicle is placed and becomes the leader of the ego
 * vehicle;</li>
 * <li>response of the ego vehicle: brake onset, maximum deceleration, and for DCAS the Transition Of Control (TOC) request, its
 * escalation, the driver takeover and minimum risk maneuvers;</li>
 * <li>outcome: the ego vehicle stops before the stopped vehicle, collides with it, evades it by changing lane, or collides with
 * another vehicle. Minimum gap and time-to-collision are recorded.</li>
 * </ul>
 * All collisions in the network are recorded, and attributed to an event if they involve its vehicles or happen near its stopped
 * vehicle while the event is ongoing. Vehicles that collide are stopped, and removed after the clearing time. The stopped vehicle
 * of an event is removed the clearing time after the outcome of the ego vehicle. Events are printed when they start and end. At
 * the end of the simulation a summary is printed and {@code events.csv}, {@code collisions.csv} and {@code timeseries.csv} are
 * written.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class CutOutMonitor implements EventListener
{

    /** Sample interval [s]. */
    private static final double DT = 0.1;

    /** Deceleration from which the ego vehicle is considered to brake [m/s2]. */
    private static final double BRAKE_DECELERATION = 1.0;

    /** Speed below which a vehicle is considered to stand still [m/s]. */
    private static final double STAND_STILL_SPEED = 0.1;

    /** Duration of stand-still after which the ego vehicle is considered stopped [s]. */
    private static final double STOP_DURATION = 1.0;

    /** Deceleration above which braking is not physically possible for a car [m/s2]. */
    private static final double PHYSICAL_DECELERATION = 8.0 + 1e-6;

    /** Distance upstream of the stopped vehicle in which collisions are attributed to its event [m]. */
    private static final double ATTRIBUTION_UPSTREAM = 1000.0;

    /** Distance downstream of the stopped vehicle in which collisions are attributed to its event [m]. */
    private static final double ATTRIBUTION_DOWNSTREAM = 50.0;

    /** Length of the stopped vehicle (as the CAR template). */
    private static final Length OBJECT_LENGTH = Length.ofSI(4.19);

    /** Width of the stopped vehicle (as the CAR template). */
    private static final Length OBJECT_WIDTH = Length.ofSI(1.7);

    /** Free space around the stopped vehicle required to place it [m]. */
    private static final double OBJECT_MARGIN = 1.0;

    /** Network. */
    private final RoadNetwork network;

    /** Settings. */
    private final Settings settings;

    /** Output directory. */
    private final Path outputDirectory;

    /** GTU type of human drivers without DCAS. */
    private final GtuType car;

    /** Characteristics of the stopped vehicle. */
    private final LaneBasedGtuCharacteristics objectCharacteristics;

    /** Ids of cut-out vehicles. */
    private final Set<String> cutOutVehicles = ConcurrentHashMap.newKeySet();

    /** Ids of stopped vehicles placed by the cut-outs. */
    private final Set<String> objects = ConcurrentHashMap.newKeySet();

    /** Ids of vehicles that collided. */
    private final Set<String> collided = ConcurrentHashMap.newKeySet();

    /** Ids of ego vehicles of events of which the outcome is not known yet. */
    private final Set<String> runningEgos = ConcurrentHashMap.newKeySet();

    /** Ids of vehicles that are stopped (frozen) by this monitor. */
    private final Set<String> frozen = ConcurrentHashMap.newKeySet();

    /** All events. */
    private final List<CutOut> events = new ArrayList<>();

    /** Events that are being followed, from the start of the cut-out until the stopped vehicle is removed. */
    private final List<CutOut> active = new ArrayList<>();

    /** Recorded collisions. */
    private final List<Collision> collisions = new ArrayList<>();

    /** Number of evaluations (as single-element array) per reason why a cut-out vehicle in the zone could not cut out. */
    private final Map<String, long[]> noTrigger = new LinkedHashMap<>();

    /** Time series. */
    private final StringBuilder timeSeries = new StringBuilder("t_s,event,ego,ego_type,lane,x_m,v_kmh,a_mps2,gap_object_m,"
            + "ttc_object_s,leader,gap_leader_m,dcas_state,toc_request,f_est,cut_out_vehicle_lane\n");

    /** Whether results have been reported. */
    private boolean reported = false;

    /**
     * Constructor. Should be created before GTUs are generated, as the collision detector only follows GTUs generated later.
     * @param network network
     * @param settings settings
     * @param outputDirectory output directory for events.csv, collisions.csv and timeseries.csv
     * @param car GTU type of human drivers without DCAS
     * @param objectType GTU type of the stopped vehicle
     * @param origin origin node of the network, for the route of the stopped vehicle
     * @param destination destination node of the network, for the route of the stopped vehicle
     * @throws NetworkException when the route of the stopped vehicle cannot be created
     */
    public CutOutMonitor(final RoadNetwork network, final Settings settings, final Path outputDirectory, final GtuType car,
            final GtuType objectType, final Node origin, final Node destination) throws NetworkException
    {
        this.network = network;
        this.settings = settings;
        this.outputDirectory = outputDirectory;
        this.car = car;
        GtuCharacteristics characteristics = new GtuCharacteristics(objectType, OBJECT_LENGTH, OBJECT_WIDTH,
                new Speed(180.0, SpeedUnit.KM_PER_HOUR), Acceleration.ofSI(3.0), Acceleration.ofSI(-8.0),
                OBJECT_LENGTH.times(0.75));
        this.objectCharacteristics = new LaneBasedGtuCharacteristics(characteristics,
                new LaneBasedStrategicalRoutePlannerFactory(new StandStillPlanner.Factory()),
                new Route("stopped vehicle", objectType, Arrays.asList(origin, destination)), origin, destination,
                VehicleModel.MINMAX);
        CollisionDetector collisionDetector = new CollisionDetector(network);
        collisionDetector.addListener(this, CollisionDetector.COLLISION);
    }

    /**
     * Starts sampling.
     */
    public void start()
    {
        this.network.getSimulator().scheduleEventRel(Duration.ZERO, this::sample);
    }

    /**
     * Prints the summary and writes the output files, if not done yet. To be called when the simulation ends.
     */
    public void finish()
    {
        report();
    }

    // ==== information for the cut-out vehicles ====

    /**
     * Registers a cut-out vehicle, when it is created.
     * @param gtu cut-out vehicle
     */
    void registerCutOutVehicle(final LaneBasedGtu gtu)
    {
        this.cutOutVehicles.add(gtu.getId());
    }

    /**
     * Returns whether the front of the vehicle is in the zone where cut-outs may start.
     * @param gtu vehicle
     * @return whether the front of the vehicle is in the zone where cut-outs may start
     */
    boolean isInZone(final LaneBasedGtu gtu)
    {
        double x = gtu.getPosition(gtu.getLane(), gtu.getFront()).si;
        return x >= this.settings.zoneStart() && x <= this.settings.zoneEnd();
    }

    /**
     * Returns why a vehicle is not eligible as ego vehicle, if so. Eligible are vehicles with DCAS on, and human drivers without
     * DCAS (type CAR), as selected, that are not involved in an ongoing cut-out, did not collide, and have no desire to change
     * lane (e.g. to overtake the cut-out vehicle), i.e. a lane change desire below {@code dFree}.
     * @param gtu vehicle
     * @return why the vehicle is not eligible as ego vehicle, empty if it is eligible
     */
    Optional<String> egoIneligibility(final LaneBasedGtu gtu)
    {
        String id = gtu.getId();
        if (this.cutOutVehicles.contains(id))
        {
            return Optional.of("follower is a cut-out vehicle");
        }
        if (this.objects.contains(id) || this.collided.contains(id) || this.frozen.contains(id) || this.runningEgos.contains(id))
        {
            return Optional.of("follower involved in a cut-out or collision");
        }
        if (gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
        {
            if (!this.settings.dcasEgo())
            {
                return Optional.of("follower type not selected");
            }
            if (!planner.getState().equals(DcasState.ON))
            {
                return Optional.of("follower DCAS not on");
            }
        }
        else if (!this.settings.humanEgo() || !gtu.getType().equals(this.car))
        {
            return Optional.of("follower type not selected");
        }
        Parameters parameters = gtu.getParameters();
        double desire = Math.max(parameters.getOptionalParameter(LmrsParameters.DLEFT).orElse(0.0),
                parameters.getOptionalParameter(LmrsParameters.DRIGHT).orElse(0.0));
        if (desire >= parameters.getOptionalParameter(LmrsParameters.DFREE).orElse(1.0))
        {
            return Optional.of("follower wants to change lane");
        }
        return Optional.empty();
    }

    /**
     * Counts why a cut-out vehicle in the zone cannot cut out (one count per evaluation, i.e. per time step).
     * @param reason reason
     */
    void countNoTrigger(final String reason)
    {
        this.noTrigger.computeIfAbsent(reason, (r) -> new long[1])[0]++;
    }

    /**
     * Returns whether the time headway of the ego vehicle to the cut-out vehicle is accepted.
     * @param timeHeadway time headway [s]
     * @return whether the time headway of the ego vehicle to the cut-out vehicle is accepted
     */
    boolean isAcceptedHeadway(final double timeHeadway)
    {
        return timeHeadway >= this.settings.thwMin() && timeHeadway <= this.settings.thwMax();
    }

    /**
     * Returns the minimum speed of the cut-out vehicle and the ego vehicle [m/s].
     * @return minimum speed of the cut-out vehicle and the ego vehicle [m/s]
     */
    double getMinSpeed()
    {
        return this.settings.minSpeed();
    }

    /**
     * Returns the length of the stopped vehicle [m].
     * @return length of the stopped vehicle [m]
     */
    double getObjectLength()
    {
        return OBJECT_LENGTH.si;
    }

    /**
     * Starts a cut-out event, at the start of the lateral movement of the cut-out vehicle. The ego vehicle is followed from now.
     * @param cutOutVehicle cut-out vehicle
     * @param ego ego vehicle
     * @param egoGap gap between the rear of the cut-out vehicle and the front of the ego vehicle [m]
     * @param lane lane of the cut-out vehicle and the ego vehicle
     * @param targetLane lane the cut-out vehicle changes to
     * @param maneuver maneuver of the cut-out vehicle
     * @param objectRear position of the rear of the stopped vehicle on the lane [m]
     * @return number of the event, to reveal the stopped vehicle with
     */
    int startEvent(final LaneBasedGtu cutOutVehicle, final LaneBasedGtu ego, final double egoGap, final Lane lane,
            final Lane targetLane, final Maneuver maneuver, final double objectRear)
    {
        CutOut event = new CutOut(this.events.size() + 1, cutOutVehicle, ego, egoGap, lane, targetLane, maneuver, objectRear);
        this.events.add(event);
        this.active.add(event);
        this.runningEgos.add(ego.getId());
        event.egoDistanceAtTrigger = objectRear - egoFront(event);
        print(String.format(Locale.ROOT, "[t = %6.1f s] CUT-OUT  #%d: %s (%.0f km/h) %s -> %s, revealing a stopped vehicle "
                + "%.0f m ahead of it (TTC %.1f s), lateral movement %.1f s%s; ego %s (%s, %s, %.0f km/h, time headway %.1f "
                + "s, %.0f m to the stopped vehicle)", event.tTrigger, event.id, cutOutVehicle.getId(), event.covSpeed * 3.6,
                lane.getId(), targetLane.getId(), event.objectDistance, maneuver.ttc(), maneuver.laneChangeDuration(),
                maneuver.indicator() ? ", indicator" : "", ego.getId(), event.egoType, event.stateAtTrigger,
                event.egoSpeed * 3.6, event.egoHeadway, event.egoDistanceAtTrigger));
        return event.id;
    }

    /**
     * Reveals the stopped vehicle of an event: the cut-out vehicle has left the lane. This is called by the cut-out vehicle
     * while it makes its plan, so the stopped vehicle is placed directly after that.
     * @param eventId number of the event
     */
    void revealObject(final int eventId)
    {
        CutOut event = this.events.get(eventId - 1);
        this.network.getSimulator().scheduleEventRel(Duration.ZERO, () -> placeObject(event));
    }

    // ==== information for the colorer ====

    /**
     * Returns whether the GTU is a cut-out vehicle.
     * @param gtu GTU
     * @return whether the GTU is a cut-out vehicle
     */
    public boolean isCutOutVehicle(final Gtu gtu)
    {
        return this.cutOutVehicles.contains(gtu.getId());
    }

    /**
     * Returns whether the GTU is a stopped vehicle placed by a cut-out.
     * @param gtu GTU
     * @return whether the GTU is a stopped vehicle placed by a cut-out
     */
    public boolean isObject(final Gtu gtu)
    {
        return this.objects.contains(gtu.getId());
    }

    /**
     * Returns whether the GTU collided.
     * @param gtu GTU
     * @return whether the GTU collided
     */
    public boolean isCollided(final Gtu gtu)
    {
        return this.collided.contains(gtu.getId());
    }

    /**
     * Returns whether the GTU is the ego vehicle of a cut-out of which the outcome is not known yet.
     * @param gtu GTU
     * @return whether the GTU is the ego vehicle of a cut-out of which the outcome is not known yet
     */
    public boolean isRunningEgo(final Gtu gtu)
    {
        return this.runningEgos.contains(gtu.getId());
    }

    // ==== stopped vehicle ====

    /**
     * Places the stopped vehicle of an event, if there is room and the cut-out vehicle has not passed its position.
     * @param event event
     */
    private void placeObject(final CutOut event)
    {
        if (!this.active.contains(event))
        {
            return; // already cleared
        }
        double rear = event.objectRear;
        double front = rear + OBJECT_LENGTH.si;
        if (!event.cutOutVehicle.isDestroyed()
                && event.cutOutVehicle.getPosition(event.lane, event.cutOutVehicle.getFront()).si > rear - OBJECT_MARGIN)
        {
            noObject(event, "the cut-out vehicle passed its position before it left the lane");
            return;
        }
        for (LaneBasedGtu gtu : event.lane.getGtuList())
        {
            double gtuRear = gtu.getPosition(event.lane, gtu.getRear()).si;
            double gtuFront = gtu.getPosition(event.lane, gtu.getFront()).si;
            if (gtuFront > rear - OBJECT_MARGIN && gtuRear < front + OBJECT_MARGIN)
            {
                noObject(event, "vehicle " + gtu.getId() + " is where the stopped vehicle should be placed");
                return;
            }
        }
        try
        {
            event.object = spawnObject("stopped-" + event.id, event.lane, rear);
        }
        catch (GtuException | NetworkException | RuntimeException ex)
        {
            noObject(event, "the stopped vehicle could not be placed: " + ex.getMessage());
            return;
        }
        this.objects.add(event.object.getId());
        event.tObject = now();
    }

    /**
     * Places the stopped vehicle: a GTU standing still that will never move.
     * @param id id
     * @param lane lane
     * @param rearPosition position of the rear of the stopped vehicle on the lane [m]
     * @return stopped vehicle
     * @throws GtuException when initial GTU values are not correct
     * @throws NetworkException when the GTU cannot be placed on the lane
     */
    private LaneBasedGtu spawnObject(final String id, final Lane lane, final double rearPosition)
            throws GtuException, NetworkException
    {
        return TestBench.spawnStaticObject(id, this.objectCharacteristics, this.network, lane, Length.ofSI(rearPosition));
    }

    /**
     * Registers that the stopped vehicle of an event could not be placed, which ends the event if it has no outcome yet.
     * @param event event
     * @param reason reason
     */
    private void noObject(final CutOut event, final String reason)
    {
        String text = "no stopped vehicle: " + reason;
        if (event.outcome.equals(Outcome.RUNNING))
        {
            event.details = text;
            event.end(Outcome.NO_OBJECT, now());
        }
        else
        {
            event.details = event.details.isEmpty() ? text : event.details + "; " + text;
        }
    }

    // ==== sampling ====

    /**
     * Samples all active events, and schedules the next sample.
     */
    private void sample()
    {
        double t = now();
        for (CutOut event : new ArrayList<>(this.active))
        {
            try
            {
                event.sample(t);
            }
            catch (RuntimeException ex)
            {
                // e.g. a vehicle that is not on the network anymore; do not stop monitoring other events
                event.details = "sampling failed: " + ex.getMessage();
                if (event.outcome.equals(Outcome.RUNNING))
                {
                    event.end(Outcome.REMOVED, t);
                }
            }
        }
        if (!this.reported)
        {
            this.network.getSimulator().scheduleEventRel(Duration.ofSI(DT), this::sample);
        }
    }

    /**
     * Returns the front position of the ego vehicle on the lane of the event, also when it changed lane [m].
     * @param event event
     * @return front position of the ego vehicle on the lane of the event [m]
     */
    private static double egoFront(final CutOut event)
    {
        return event.ego.getPosition(event.lane, event.ego.getFront()).si;
    }

    /**
     * Removes the stopped vehicle of an event, and stops following it.
     * @param event event
     */
    private void clear(final CutOut event)
    {
        if (event.object != null && !event.object.isDestroyed())
        {
            event.object.destroy();
        }
        this.active.remove(event);
    }

    // ==== collisions ====

    @Override
    public void notify(final Event event)
    {
        if (CollisionDetector.COLLISION.equals(event.getType()))
        {
            Object[] payload = (Object[]) event.getContent();
            collision((LaneBasedGtu) payload[0], (LaneBasedObject) payload[1]);
        }
    }

    /**
     * Records a collision, and stops the GTU, and the GTU it collided with. Both are removed after the clearing time, unless they
     * are the stopped vehicle of an event, which is removed with its event.
     * @param gtu GTU that collided
     * @param other object or GTU it collided with
     */
    private void collision(final LaneBasedGtu gtu, final LaneBasedObject other)
    {
        if (this.collided.contains(gtu.getId()) || this.objects.contains(gtu.getId()))
        {
            return;
        }
        double t = now();
        double vOther = other instanceof Gtu otherGtu ? otherGtu.getSpeed().si : 0.0;
        // running events of which the GTU, or the GTU that it hit, is the ego vehicle come first, as a vehicle can also still
        // be part of an ended event that is not yet cleared
        CutOut egoEvent = runningEvent(gtu);
        CutOut hitEvent = runningEvent(other);
        CutOut event = egoEvent != null ? egoEvent : (hitEvent != null ? hitEvent : attribute(gtu, other));
        if (egoEvent != null && other.equals(egoEvent.object))
        {
            egoEvent.collideWithObject(t); // records the collision with the extrapolated impact speed
        }
        else
        {
            recordCollision(t, gtu, gtu.getSpeed().si, other, vOther, event);
            if (egoEvent != null)
            {
                egoEvent.impactSpeed = gtu.getSpeed().si - vOther;
                egoEvent.details = "hit " + other.getId();
                egoEvent.end(Outcome.COLLISION_OTHER, t);
            }
        }
        if (hitEvent != null)
        {
            // the ego vehicle was hit, and is stopped below: this is not a stop before the stopped vehicle
            hitEvent.impactSpeed = gtu.getSpeed().si - vOther;
            hitEvent.details = "hit by " + gtu.getId();
            hitEvent.end(Outcome.COLLISION_OTHER, t);
        }
        wreck(gtu);
        if (other instanceof LaneBasedGtu otherGtu && !this.objects.contains(otherGtu.getId()))
        {
            wreck(otherGtu);
        }
    }

    /**
     * Returns the running event of which the given GTU is the ego vehicle.
     * @param gtu GTU, or other object
     * @return running event of which the given GTU is the ego vehicle, {@code null} if none
     */
    private CutOut runningEvent(final Object gtu)
    {
        for (CutOut event : this.active)
        {
            if (event.outcome.equals(Outcome.RUNNING) && gtu.equals(event.ego))
            {
                return event;
            }
        }
        return null;
    }

    /**
     * Records and prints a collision.
     * @param t time of the collision [s]
     * @param gtu GTU that collided
     * @param v speed of the GTU that collided [m/s]
     * @param other object or GTU it collided with
     * @param vOther speed of the object or GTU it collided with [m/s]
     * @param event event to which the collision is attributed, may be {@code null}
     */
    private void recordCollision(final double t, final LaneBasedGtu gtu, final double v, final LaneBasedObject other,
            final double vOther, final CutOut event)
    {
        String otherType = other instanceof Gtu otherGtu ? otherGtu.getType().getId() : other.getClass().getSimpleName();
        String lane = "";
        double x = Double.NaN;
        try
        {
            LanePosition position = gtu.getPosition();
            lane = position.lane().getId();
            x = position.position().si;
        }
        catch (RuntimeException ex)
        {
            // no position, leave empty
        }
        Collision collision = new Collision(t, gtu.getId(), gtu.getType().getId(), state(gtu), lane, x, v, other.getId(),
                otherType, v - vOther, event == null ? 0 : event.id);
        this.collisions.add(collision);
        if (event != null)
        {
            event.collisions++;
        }
        print(String.format(Locale.ROOT, "[t = %6.1f s] COLLISION%s: %s (%s, %s) in lane %s at x = %.0f m, %.0f km/h, hit %s "
                + "(%s) at %.0f km/h", t, event == null ? "" : " #" + event.id, gtu.getId(), gtu.getType().getId(),
                collision.state(), lane, x, v * 3.6, other.getId(), otherType, vOther * 3.6));
    }

    /**
     * Marks a vehicle as collided, stops it, and removes it after the clearing time. Only the first call has effect.
     * @param gtu vehicle that collided
     */
    private void wreck(final LaneBasedGtu gtu)
    {
        this.collided.add(gtu.getId());
        if (this.frozen.add(gtu.getId()) && !gtu.isDestroyed())
        {
            gtu.stop();
            this.network.getSimulator().scheduleEventRel(Duration.ofSI(this.settings.clearTime()), () ->
            {
                if (!gtu.isDestroyed())
                {
                    gtu.destroy();
                }
            });
        }
    }

    /**
     * Returns the event to which a collision is attributed: the event of which a vehicle is involved, or else the ongoing event
     * with its stopped vehicle in the lane of the GTU, or the target lane, just downstream of the GTU.
     * @param gtu GTU that collided
     * @param other object or GTU it collided with
     * @return event to which the collision is attributed, {@code null} if none
     */
    private CutOut attribute(final LaneBasedGtu gtu, final LaneBasedObject other)
    {
        for (CutOut event : this.active)
        {
            for (Object party : new Object[] {gtu, other})
            {
                if (party.equals(event.ego) || party.equals(event.object) || party.equals(event.cutOutVehicle))
                {
                    return event;
                }
            }
        }
        for (CutOut event : this.active)
        {
            if (!event.outcome.equals(Outcome.RUNNING) || gtu.getLane() == null
                    || !(gtu.getLane().equals(event.lane) || gtu.getLane().equals(event.targetLane)))
            {
                continue;
            }
            double x = gtu.getPosition(event.lane, gtu.getFront()).si;
            if (x > event.objectRear - ATTRIBUTION_UPSTREAM && x < event.objectRear + ATTRIBUTION_DOWNSTREAM)
            {
                return event;
            }
        }
        return null;
    }

    // ==== reporting ====

    /**
     * Returns the state of a GTU: DCAS state, or MANUAL.
     * @param gtu GTU
     * @return state of a GTU
     */
    private static String state(final LaneBasedGtu gtu)
    {
        if (gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
        {
            return "DCAS_" + planner.getState().name();
        }
        return "MANUAL";
    }

    /**
     * Returns the simulator time [s].
     * @return simulator time [s]
     */
    private double now()
    {
        return this.network.getSimulator().getSimulatorTime().si;
    }

    /**
     * Prints a line.
     * @param line line
     */
    private static void print(final String line)
    {
        System.out.println(line);
    }

    /**
     * Formats a number.
     * @param value value
     * @param decimals number of decimals
     * @param nan text for NaN (and infinite) values
     * @return formatted number
     */
    private static String num(final double value, final int decimals, final String nan)
    {
        return Double.isFinite(value) ? String.format(Locale.ROOT, "%." + decimals + "f", value) : nan;
    }

    /**
     * Prints the summary and writes the output files, once.
     */
    private synchronized void report()
    {
        if (this.reported)
        {
            return;
        }
        this.reported = true;
        List<CutOut> withObject = this.events.stream().filter((e) -> !e.outcome.equals(Outcome.NO_OBJECT)).toList();

        StringBuilder text = new StringBuilder();
        text.append(String.format(Locale.ROOT, "%n=== %s, t = %.1f s ===%n", this.settings.title(), now()));
        text.append(String.format(Locale.ROOT, "Cut-out vehicles: %d entered, %d cut out in front of an ego vehicle (%d "
                + "without stopped vehicle)%n", this.cutOutVehicles.size(), this.events.size(),
                this.events.size() - withObject.size()));
        long evaluations = 0;
        for (long[] count : this.noTrigger.values())
        {
            evaluations += count[0];
        }
        if (evaluations > 0)
        {
            text.append("No cut-out possible in the zone (share of evaluations): ");
            double total = evaluations;
            this.noTrigger.entrySet().stream().sorted((a, b) -> Long.compare(b.getValue()[0], a.getValue()[0]))
                    .forEach((e) -> text.append(String.format(Locale.ROOT, "%s %.0f%%; ", e.getKey(),
                            100.0 * e.getValue()[0] / total)));
            text.append('\n');
        }
        text.append(String.format(Locale.ROOT, "%3s %7s %-13s %5s %5s %5s %5s %5s %8s %6s %6s %6s %6s %6s %6s %8s %6s  %s%n",
                "#", "t_s", "ego (type)", "v", "thw", "ttcCO", "lc_s", "rev_s", "reveal_m", "ttcRev", "aReq", "brake",
                "maxDec", "TOC_s", "TO_s", "minGap_m", "minTTC", "outcome"));
        for (CutOut e : withObject)
        {
            text.append(String.format(Locale.ROOT, "%3d %7.1f %-13s %5.0f %5.1f %5.1f %5.1f %5s %8s %6s %6s %6s %6s %6s %6s %8s %6s"
                    + "  %s%n", e.id, e.tTrigger, e.ego.getId() + " (" + e.egoGroup + ")", e.egoSpeed * 3.6, e.egoHeadway,
                    e.maneuver.ttc(), e.maneuver.laneChangeDuration(), num(e.tReveal - e.tTrigger, 1, "-"),
                    num(e.gapAtReveal, 1, "-"), num(e.ttcAtReveal, 2, "-"), num(e.aReqAtReveal, 1, "-"),
                    num(e.tBrake - e.reference(), 1, "-"), num(e.maxDeceleration, 1, "-") + (e.maxDeceleration > PHYSICAL_DECELERATION
                            ? "*" : ""), num(e.tToc - e.reference(), 1, "-"), num(e.tTakeover - e.tTakeoverToc, 1, "-"),
                    num(e.minGap, 1, "-"), num(e.minTtc, 2, "-"), e.outcomeText()));
        }
        text.append("v: ego speed at the start of the cut-out [km/h]; thw: its time headway [s]; ttcCO: time-to-collision of the "
                + "cut-out vehicle to the stopped vehicle at the start of the cut-out [s]; lc_s: lateral movement [s]\n");
        text.append("rev_s: time from the start of the cut-out until the stopped vehicle is the leader of the ego vehicle "
                + "(reveal); reveal_m, ttcRev: gap [m] and time-to-collision [s] at the reveal; aReq: deceleration needed to "
                + "stop at the reveal [m/s2]\n");
        text.append("brake: brake onset (deceleration >= 1 m/s2), TOC_s: first Transition Of Control request, both in s after "
                + "the reveal (negative if before); TO_s: takeover after the TOC request [s]; maxDec [m/s2], * = beyond 8 m/s2 "
                + "(OTS 1.8.1 LMRS does not bound deceleration)\n");
        for (String group : new String[] {"DCAS", "HUMAN"})
        {
            List<CutOut> list = withObject.stream().filter((e) -> e.egoGroup.equals(group)).toList();
            if (list.isEmpty())
            {
                continue;
            }
            text.append(String.format(Locale.ROOT, "%-5s ego vehicles: %2d cut-outs, %d collisions with the stopped vehicle, %d "
                    + "with other vehicles, %d stopped, %d evaded by changing lane, %d other; mean TTC at reveal %.2f s, "
                    + "mean max deceleration %.1f m/s2", group, list.size(), count(list, Outcome.COLLISION),
                    count(list, Outcome.COLLISION_OTHER), count(list, Outcome.STOPPED), count(list, Outcome.EVADED),
                    list.size() - count(list, Outcome.COLLISION) - count(list, Outcome.COLLISION_OTHER)
                            - count(list, Outcome.STOPPED) - count(list, Outcome.EVADED),
                    list.stream().mapToDouble((e) -> e.ttcAtReveal).filter(Double::isFinite).average().orElse(Double.NaN),
                    list.stream().mapToDouble((e) -> e.maxDeceleration).filter(Double::isFinite).average()
                            .orElse(Double.NaN)));
            if (group.equals("DCAS"))
            {
                text.append(String.format(Locale.ROOT, "; TOC request in %d, takeover in %d, MRM in %d",
                        list.stream().filter((e) -> Double.isFinite(e.tToc)).count(),
                        list.stream().filter((e) -> Double.isFinite(e.tTakeover)).count(),
                        list.stream().filter((e) -> Double.isFinite(e.tMrm)).count()));
            }
            text.append('\n');
        }
        text.append(String.format(Locale.ROOT, "Collisions: %d in total, %d attributed to a cut-out%n", this.collisions.size(),
                this.collisions.stream().filter((c) -> c.event() > 0).count()));
        for (Collision c : this.collisions)
        {
            text.append(String.format(Locale.ROOT, "  t = %.1f s%s: %s (%s, %s) in lane %s at %.0f km/h hit %s (%s), dv = %.0f "
                    + "km/h%n", c.t(), c.event() > 0 ? " #" + c.event() : "", c.gtuId(), c.gtuType(), c.state(), c.lane(),
                    c.v() * 3.6, c.otherId(), c.otherType(), c.dv() * 3.6));
        }

        try
        {
            Files.createDirectories(this.outputDirectory);
            Files.writeString(this.outputDirectory.resolve("events.csv"), eventsCsv(), StandardCharsets.UTF_8);
            Files.writeString(this.outputDirectory.resolve("collisions.csv"), collisionsCsv(), StandardCharsets.UTF_8);
            Files.writeString(this.outputDirectory.resolve("timeseries.csv"), this.timeSeries, StandardCharsets.UTF_8);
            text.append("Results written to " + this.outputDirectory.toAbsolutePath() + "\n");
        }
        catch (IOException ex)
        {
            text.append("Could not write results to " + this.outputDirectory.toAbsolutePath() + ": " + ex.getMessage() + "\n");
        }
        print(text.toString());
    }

    /**
     * Counts the events with the given outcome.
     * @param list events
     * @param outcome outcome
     * @return number of events with the given outcome
     */
    private static long count(final List<CutOut> list, final Outcome outcome)
    {
        return list.stream().filter((e) -> e.outcome.equals(outcome)).count();
    }

    /**
     * Returns the events as CSV.
     * @return events as CSV
     */
    private String eventsCsv()
    {
        StringBuilder csv = new StringBuilder("event,t_cutout_s,cutout_vehicle,lane,target_lane,cutout_speed_kmh,ttc_cutout_s,"
                + "lane_change_duration_s,indicator,stopped_vehicle,stopped_vehicle_x_m,distance_cutout_to_stopped_m,"
                + "t_stopped_vehicle_placed_s,ego,ego_type,"
                + "ego_group,ego_state,ego_speed_kmh,ego_time_headway_s,ego_gap_to_cutout_m,ego_distance_to_stopped_m,"
                + "t_reveal_s,reveal_after_cutout_s,gap_at_reveal_m,speed_at_reveal_kmh,ttc_at_reveal_s,"
                + "decel_needed_at_reveal_mps2,t_brake_s,brake_after_reveal_s,gap_at_brake_m,max_decel_mps2,min_gap_m,"
                + "min_ttc_s,t_toc_s,toc_after_reveal_s,toc_episodes,t_toc_high_s,t_takeover_s,takeover_after_toc_s,t_mrm_s,"
                + "outcome,t_end_s,impact_speed_kmh,stop_gap_m,evade_gap_m,collisions,details\n");
        for (CutOut e : this.events)
        {
            double ref = e.reference();
            csv.append(String.join(",", Integer.toString(e.id), num(e.tTrigger, 2, ""), e.cutOutVehicle.getId(),
                    e.lane.getId(), e.targetLane.getId(), num(e.covSpeed * 3.6, 1, ""), num(e.maneuver.ttc(), 2, ""),
                    num(e.maneuver.laneChangeDuration(), 2, ""), Boolean.toString(e.maneuver.indicator()),
                    e.object == null ? "" : e.object.getId(), num(e.objectRear, 1, ""), num(e.objectDistance, 1, ""),
                    num(e.tObject, 2, ""), e.ego.getId(), e.egoType, e.egoGroup, e.stateAtTrigger, num(e.egoSpeed * 3.6, 1, ""),
                    num(e.egoHeadway, 2, ""), num(e.egoGap, 1, ""), num(e.egoDistanceAtTrigger, 1, ""), num(e.tReveal, 2, ""),
                    num(e.tReveal - e.tTrigger, 2, ""), num(e.gapAtReveal, 2, ""), num(e.vAtReveal * 3.6, 1, ""),
                    num(e.ttcAtReveal, 3, ""), num(e.aReqAtReveal, 2, ""), num(e.tBrake, 2, ""), num(e.tBrake - ref, 2, ""),
                    num(e.gapAtBrake, 2, ""), num(e.maxDeceleration, 2, ""), num(e.minGap, 2, ""), num(e.minTtc, 3, ""),
                    num(e.tToc, 2, ""), num(e.tToc - ref, 2, ""), Integer.toString(e.tocEpisodes), num(e.tTocHigh, 2, ""),
                    num(e.tTakeover, 2, ""), num(e.tTakeover - e.tTakeoverToc, 2, ""), num(e.tMrm, 2, ""),
                    e.outcome.name(), num(e.tEnd, 2, ""), num(e.impactSpeed * 3.6, 1, ""), num(e.stopGap, 2, ""),
                    num(e.evadeGap, 2, ""), Integer.toString(e.collisions), "\"" + e.details.replace("\"", "\"\"") + "\""))
                    .append('\n');
        }
        return csv.toString();
    }

    /**
     * Returns the collisions as CSV.
     * @return collisions as CSV
     */
    private String collisionsCsv()
    {
        StringBuilder csv = new StringBuilder("t_s,event,gtu,gtu_type,state,lane,x_m,v_kmh,other,other_type,dv_kmh\n");
        for (Collision c : this.collisions)
        {
            csv.append(String.join(",", num(c.t(), 2, ""), c.event() > 0 ? Integer.toString(c.event()) : "", c.gtuId(),
                    c.gtuType(), c.state(), c.lane(), num(c.x(), 1, ""), num(c.v() * 3.6, 1, ""), c.otherId(), c.otherType(),
                    num(c.dv() * 3.6, 1, ""))).append('\n');
        }
        return csv.toString();
    }

    /**
     * Outcome of a cut-out for the ego vehicle.
     */
    public enum Outcome
    {
        /** Not known yet. */
        RUNNING,

        /** The ego vehicle stopped before the stopped vehicle. */
        STOPPED,

        /** The ego vehicle collided with the stopped vehicle. */
        COLLISION,

        /** The ego vehicle changed lane before reaching the stopped vehicle. */
        EVADED,

        /** The ego vehicle changed lane before the stopped vehicle was revealed. */
        LEFT_LANE,

        /** The ego vehicle collided with another vehicle, or another vehicle collided with the ego vehicle. */
        COLLISION_OTHER,

        /** No outcome within the time-out of an event. */
        TIMEOUT,

        /** The ego vehicle was removed from the simulation. */
        REMOVED,

        /** The stopped vehicle could not be placed. */
        NO_OBJECT;
    }

    /**
     * Settings of the monitor.
     * @param title title, printed above the summary
     * @param dcasEgo whether vehicles with DCAS on are eligible ego vehicles
     * @param humanEgo whether human drivers without DCAS (type CAR) are eligible ego vehicles
     * @param zoneStart start of the zone in which cut-outs may start [m]
     * @param zoneEnd end of the zone in which cut-outs may start [m]
     * @param minSpeed minimum speed of the cut-out vehicle and ego vehicle [m/s]
     * @param thwMin minimum time headway of the ego vehicle to the cut-out vehicle [s]
     * @param thwMax maximum time headway of the ego vehicle to the cut-out vehicle [s]
     * @param clearTime time after which vehicles that collided, and the stopped vehicle after the outcome, are removed [s]
     * @param eventTimeout time after the start of a cut-out after which it ends without outcome [s]
     */
    public record Settings(String title, boolean dcasEgo, boolean humanEgo, double zoneStart, double zoneEnd, double minSpeed,
            double thwMin, double thwMax, double clearTime, double eventTimeout)
    {
    }

    /**
     * Recorded collision.
     * @param t time [s]
     * @param gtuId id of the GTU that collided
     * @param gtuType type of the GTU that collided
     * @param state state of the GTU that collided (DCAS state or MANUAL)
     * @param lane lane id
     * @param x position on the lane [m]
     * @param v speed [m/s]
     * @param otherId id of the GTU or object it collided with
     * @param otherType type of the GTU or object it collided with
     * @param dv speed difference [m/s]
     * @param event event to which the collision is attributed, 0 if none
     */
    private record Collision(double t, String gtuId, String gtuType, String state, String lane, double x, double v,
            String otherId, String otherType, double dv, int event)
    {
    }

    /**
     * Cut-out event.
     */
    private final class CutOut
    {

        /** Event number. */
        private final int id;

        /** Cut-out vehicle. */
        private final LaneBasedGtu cutOutVehicle;

        /** Ego vehicle. */
        private final LaneBasedGtu ego;

        /** Lane of the cut-out vehicle, the ego vehicle and the stopped vehicle. */
        private final Lane lane;

        /** Lane the cut-out vehicle changes to. */
        private final Lane targetLane;

        /** Maneuver of the cut-out vehicle. */
        private final Maneuver maneuver;

        /** Position of the rear of the stopped vehicle on the lane [m]. */
        private final double objectRear;

        /** Distance between the front of the cut-out vehicle and the rear of the stopped vehicle, at the start [m]. */
        private final double objectDistance;

        /** Time of the start of the cut-out [s]. */
        private final double tTrigger;

        /** Speed of the cut-out vehicle at the start [m/s]. */
        private final double covSpeed;

        /** Speed of the ego vehicle at the start [m/s]. */
        private final double egoSpeed;

        /** Gap between the rear of the cut-out vehicle and the front of the ego vehicle at the start [m]. */
        private final double egoGap;

        /** Time headway of the ego vehicle at the start [s]. */
        private final double egoHeadway;

        /** GTU type of the ego vehicle. */
        private final String egoType;

        /** Group of the ego vehicle, DCAS or HUMAN. */
        private final String egoGroup;

        /** State of the ego vehicle at the start. */
        private final String stateAtTrigger;

        /** Stopped vehicle, {@code null} until placed. */
        private LaneBasedGtu object;

        /** Time the stopped vehicle was placed, i.e. the cut-out vehicle left the lane [s]. */
        private double tObject = Double.NaN;

        /** Distance between the front of the ego vehicle and the rear of the stopped vehicle at the start [m]. */
        private double egoDistanceAtTrigger = Double.NaN;

        /** Time the stopped vehicle became the leader of the ego vehicle [s]. */
        private double tReveal = Double.NaN;

        /** Gap at the reveal [m]. */
        private double gapAtReveal = Double.NaN;

        /** Speed at the reveal [m/s]. */
        private double vAtReveal = Double.NaN;

        /** Time-to-collision at the reveal [s]. */
        private double ttcAtReveal = Double.NaN;

        /** Constant deceleration needed to stop at the stopped vehicle, at the reveal [m/s2]. */
        private double aReqAtReveal = Double.NaN;

        /** Time of brake onset [s]. */
        private double tBrake = Double.NaN;

        /** Gap at brake onset [m]. */
        private double gapAtBrake = Double.NaN;

        /** Maximum deceleration since the start [m/s2]. */
        private double maxDeceleration = 0.0;

        /** Minimum gap to the stopped vehicle while in the lane [m]. */
        private double minGap = Double.NaN;

        /** Minimum time-to-collision to the stopped vehicle while in the lane [s]. */
        private double minTtc = Double.NaN;

        /** Time of the first TOC request [s]. */
        private double tToc = Double.NaN;

        /** Time of the first high level TOC request [s]. */
        private double tTocHigh = Double.NaN;

        /** Time of driver takeover, i.e. DCAS switched off after a TOC request [s]. */
        private double tTakeover = Double.NaN;

        /** Start time of the TOC request episode that preceded the takeover [s]. */
        private double tTakeoverToc = Double.NaN;

        /** Time of the first minimum risk maneuver [s]. */
        private double tMrm = Double.NaN;

        /** Number of TOC request episodes. */
        private int tocEpisodes = 0;

        /** Whether the last sample was in a TOC request episode. */
        private boolean inTocEpisode = false;

        /** Start time of the last TOC request episode [s]. */
        private double tTocEpisode = Double.NaN;

        /** Outcome. */
        private Outcome outcome = Outcome.RUNNING;

        /** Time of the outcome [s]. */
        private double tEnd = Double.NaN;

        /** Impact speed [m/s]. */
        private double impactSpeed = Double.NaN;

        /** Gap when stopped [m]. */
        private double stopGap = Double.NaN;

        /** Gap when the ego vehicle left the lane [m]. */
        private double evadeGap = Double.NaN;

        /** Time since which the ego vehicle stands still [s]. */
        private double standStillSince = Double.NaN;

        /** Time of previous sample [s]. */
        private double tPrevious = Double.NaN;

        /** Gap at previous sample [m]. */
        private double gapPrevious = Double.NaN;

        /** Speed at previous sample [m/s]. */
        private double vPrevious = Double.NaN;

        /** Acceleration at previous sample [m/s2]. */
        private double aPrevious = Double.NaN;

        /** Number of collisions attributed to this event. */
        private int collisions = 0;

        /** Details. */
        private String details = "";

        /**
         * Constructor, at the start of the cut-out.
         * @param id event number
         * @param cutOutVehicle cut-out vehicle
         * @param ego ego vehicle
         * @param egoGap gap between the rear of the cut-out vehicle and the front of the ego vehicle [m]
         * @param lane lane of the cut-out vehicle and the ego vehicle
         * @param targetLane lane the cut-out vehicle changes to
         * @param maneuver maneuver of the cut-out vehicle
         * @param objectRear position of the rear of the stopped vehicle on the lane [m]
         */
        CutOut(final int id, final LaneBasedGtu cutOutVehicle, final LaneBasedGtu ego, final double egoGap, final Lane lane,
                final Lane targetLane, final Maneuver maneuver, final double objectRear)
        {
            this.id = id;
            this.cutOutVehicle = cutOutVehicle;
            this.ego = ego;
            this.egoGap = egoGap;
            this.lane = lane;
            this.targetLane = targetLane;
            this.maneuver = maneuver;
            this.objectRear = objectRear;
            this.objectDistance = objectRear - cutOutVehicle.getPosition(lane, cutOutVehicle.getFront()).si;
            this.tTrigger = now();
            this.covSpeed = cutOutVehicle.getSpeed().si;
            this.egoSpeed = ego.getSpeed().si;
            this.egoHeadway = egoGap / Math.max(this.egoSpeed, 0.1);
            this.egoType = ego.getType().getId();
            this.egoGroup = ego.getTacticalPlanner() instanceof DcasTacticalPlanner ? "DCAS" : "HUMAN";
            this.stateAtTrigger = state(ego);
        }

        /**
         * Returns the reference time of the response of the ego vehicle: the reveal, or the start if there is no reveal.
         * @return reference time of the response of the ego vehicle [s]
         */
        double reference()
        {
            return Double.isNaN(this.tReveal) ? this.tTrigger : this.tReveal;
        }

        /**
         * Samples the ego vehicle.
         * @param t time [s]
         */
        void sample(final double t)
        {
            if (this.ego.isDestroyed())
            {
                if (this.outcome.equals(Outcome.RUNNING))
                {
                    this.details = "ego vehicle removed from the simulation";
                    end(Outcome.REMOVED, t);
                }
                return;
            }
            double v = this.ego.getSpeed().si;
            double a = this.ego.getAcceleration().si;
            double x = egoFront(this);
            double gap = this.objectRear - x;
            Lane egoLane = this.ego.getLane();
            boolean inLane = this.lane.equals(egoLane);

            // DCAS state
            String state = "MANUAL";
            String toc = "";
            if (this.ego.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
            {
                DcasState dcasState = planner.getState();
                TocRequestLevel level = planner.getTransitionOfControlRequest(this.ego.getSimulator().getSimulatorTime());
                state = dcasState.name();
                toc = level.name();
                boolean tocNow = DcasState.TOC.equals(dcasState);
                if (tocNow && !this.inTocEpisode)
                {
                    this.tocEpisodes++;
                    this.tTocEpisode = t;
                    if (Double.isNaN(this.tToc))
                    {
                        this.tToc = t;
                    }
                }
                this.inTocEpisode = tocNow;
                if (TocRequestLevel.HIGH.equals(level) && Double.isNaN(this.tTocHigh))
                {
                    this.tTocHigh = t;
                }
                if (DcasState.OFF.equals(dcasState) && !Double.isNaN(this.tToc) && Double.isNaN(this.tTakeover))
                {
                    this.tTakeover = t;
                    this.tTakeoverToc = this.tTocEpisode;
                }
                if (DcasState.MRM.equals(dcasState) && Double.isNaN(this.tMrm))
                {
                    this.tMrm = t;
                }
            }

            // reveal: the stopped vehicle is the leader of the ego vehicle
            Duration time = this.ego.getSimulator().getSimulatorTime();
            if (Double.isNaN(this.tReveal) && inLane && this.outcome.equals(Outcome.RUNNING))
            {
                Optional<LaneBasedGtu> leader = this.lane.getGtuAhead(Length.ofSI(x), RelativePosition.REAR, time);
                if (leader.isPresent() && leader.get().equals(this.object))
                {
                    this.tReveal = t;
                    this.gapAtReveal = gap;
                    this.vAtReveal = v;
                    this.ttcAtReveal = v > STAND_STILL_SPEED ? gap / v : Double.NaN;
                    this.aReqAtReveal = gap > 0.0 ? v * v / (2.0 * gap) : Double.NaN;
                }
            }

            if (this.outcome.equals(Outcome.RUNNING))
            {
                // response
                if (Double.isNaN(this.tBrake) && a <= -BRAKE_DECELERATION)
                {
                    this.tBrake = t;
                    this.gapAtBrake = gap;
                }
                this.maxDeceleration = Math.max(this.maxDeceleration, -a);
                if (inLane && gap > 0.0)
                {
                    this.minGap = Double.isNaN(this.minGap) ? gap : Math.min(this.minGap, gap);
                    if (v > STAND_STILL_SPEED)
                    {
                        this.minTtc = Double.isNaN(this.minTtc) ? gap / v : Math.min(this.minTtc, gap / v);
                    }
                }

                // outcome (before the reveal only a lane change, as there is no stopped vehicle yet)
                if (!inLane && gap > 0.0)
                {
                    this.evadeGap = gap;
                    this.details = "changed to lane " + (egoLane == null ? "?" : egoLane.getId());
                    end(this.object == null ? Outcome.LEFT_LANE : Outcome.EVADED, t);
                }
                else if (this.object == null)
                {
                    this.standStillSince = Double.NaN;
                }
                else if (inLane && gap <= 0.0)
                {
                    collideWithObject(t);
                }
                else if (v < STAND_STILL_SPEED)
                {
                    if (Double.isNaN(this.standStillSince))
                    {
                        this.standStillSince = t;
                    }
                    if (t - this.standStillSince >= STOP_DURATION - 1e-9)
                    {
                        this.stopGap = gap;
                        end(Outcome.STOPPED, this.standStillSince);
                    }
                }
                else
                {
                    this.standStillSince = Double.NaN;
                }
                if (this.outcome.equals(Outcome.RUNNING) && t - this.tTrigger > CutOutMonitor.this.settings.eventTimeout())
                {
                    end(Outcome.TIMEOUT, t);
                }
            }

            // time series
            String leaderId = "";
            double leaderGap = Double.NaN;
            if (egoLane != null)
            {
                double egoLaneFront = this.ego.getPosition(egoLane, this.ego.getFront()).si;
                Optional<LaneBasedGtu> leader = egoLane.getGtuAhead(Length.ofSI(egoLaneFront), RelativePosition.REAR, time);
                if (leader.isPresent())
                {
                    leaderId = leader.get().getId();
                    leaderGap = leader.get().getPosition(egoLane, leader.get().getRear()).si - egoLaneFront;
                }
            }
            String covLane = this.cutOutVehicle.isDestroyed() || this.cutOutVehicle.getLane() == null ? ""
                    : this.cutOutVehicle.getLane().getId();
            // estimation factor of the driver on perceived distance and speed difference (attention, Fuller)
            double estimationFactor = this.ego.getParameters().getOptionalParameter(FactorEstimation.EST_FACTOR).orElse(Double.NaN);
            CutOutMonitor.this.timeSeries.append(String.join(",", num(t, 2, ""), Integer.toString(this.id), this.ego.getId(),
                    this.egoType, egoLane == null ? "" : egoLane.getId(), num(x, 2, ""), num(v * 3.6, 2, ""), num(a, 3, ""),
                    num(gap, 2, ""), inLane && gap > 0.0 && v > STAND_STILL_SPEED ? num(gap / v, 3, "") : "", leaderId,
                    num(leaderGap, 2, ""), state, toc, num(estimationFactor, 3, ""), covLane)).append('\n');
            this.tPrevious = t;
            this.gapPrevious = gap;
            this.vPrevious = v;
            this.aPrevious = a;
        }

        /**
         * Ends the event with a collision of the ego vehicle with the stopped vehicle. The moment and speed of impact are
         * extrapolated from the last sample before the impact, as the ego vehicle may be stopped before it is sampled.
         * @param t time at which the collision is detected [s]
         */
        void collideWithObject(final double t)
        {
            if (!this.outcome.equals(Outcome.RUNNING))
            {
                return;
            }
            if (Double.isFinite(this.gapPrevious) && this.gapPrevious > 0.0)
            {
                // constant acceleration from the last sample: s = v*t + a*t^2/2, impact speed v' = sqrt(v^2 + 2*a*s)
                double vImpact2 = this.vPrevious * this.vPrevious + 2.0 * this.aPrevious * this.gapPrevious;
                this.impactSpeed = Math.sqrt(Math.max(0.0, vImpact2));
                double dt = Math.abs(this.aPrevious) > 1e-6 ? (this.impactSpeed - this.vPrevious) / this.aPrevious
                        : this.gapPrevious / Math.max(this.vPrevious, 1e-6);
                this.tEnd = this.tPrevious + Math.max(0.0, Math.min(dt, t - this.tPrevious));
            }
            else
            {
                this.impactSpeed = this.ego.getSpeed().si;
                this.tEnd = t;
            }
            this.minGap = 0.0;
            recordCollision(this.tEnd, this.ego, this.impactSpeed, this.object, 0.0, this);
            wreck(this.ego);
            end(Outcome.COLLISION, this.tEnd);
        }

        /**
         * Ends the event with an outcome, prints the result, and schedules removal of the stopped vehicle.
         * @param result outcome
         * @param t time of the outcome [s]
         */
        void end(final Outcome result, final double t)
        {
            this.outcome = result;
            if (Double.isNaN(this.tEnd))
            {
                this.tEnd = t;
            }
            CutOutMonitor.this.runningEgos.remove(this.ego.getId());
            String dcas = this.egoGroup.equals("DCAS")
                    ? String.format(Locale.ROOT, ", TOC %s, takeover %s", Double.isNaN(this.tToc) ? "none"
                            : String.format(Locale.ROOT, "%.1f s after reveal", this.tToc - reference()),
                            Double.isNaN(this.tTakeover) ? "none"
                                    : String.format(Locale.ROOT, "%.1f s after TOC", this.tTakeover - this.tTakeoverToc))
                    : "";
            String ref = Double.isNaN(this.tReveal) ? "start" : "reveal";
            print(String.format(Locale.ROOT, "[t = %6.1f s] RESULT   #%d: ego %s (%s) %s | reveal %s, brake onset %s, max "
                    + "deceleration %.1f m/s2%s", now(), this.id, this.ego.getId(), this.egoType, outcomeText(),
                    Double.isNaN(this.tReveal) ? "none"
                            : String.format(Locale.ROOT, "%.1f s after start at %.0f m (TTC %.1f s, needs %.1f m/s2)",
                                    this.tReveal - this.tTrigger, this.gapAtReveal, this.ttcAtReveal, this.aReqAtReveal),
                    Double.isNaN(this.tBrake) ? "none"
                            : String.format(Locale.ROOT, "%.1f s after %s", this.tBrake - reference(), ref),
                    this.maxDeceleration, dcas));
            CutOutMonitor.this.network.getSimulator().scheduleEventRel(Duration.ofSI(CutOutMonitor.this.settings.clearTime()),
                    () -> clear(this));
        }

        /**
         * Returns a textual outcome.
         * @return textual outcome
         */
        String outcomeText()
        {
            return switch (this.outcome)
            {
                case STOPPED -> String.format(Locale.ROOT, "STOPPED %.1f m before the stopped vehicle", this.stopGap);
                case COLLISION -> String.format(Locale.ROOT, "COLLISION with the stopped vehicle at %.0f km/h",
                        this.impactSpeed * 3.6);
                case EVADED -> String.format(Locale.ROOT, "EVADED, changed lane %.0f m before the stopped vehicle",
                        this.evadeGap);
                case LEFT_LANE -> String.format(Locale.ROOT, "LEFT LANE before the reveal, %.0f m before the stopped vehicle",
                        this.evadeGap);
                case COLLISION_OTHER -> String.format(Locale.ROOT, "COLLISION with another vehicle at dv = %.0f km/h (%s)",
                        this.impactSpeed * 3.6, this.details);
                case TIMEOUT -> "TIMEOUT, no outcome";
                case REMOVED -> "REMOVED (" + this.details + ")";
                case NO_OBJECT -> this.details;
                default -> "running";
            };
        }

    }

    /**
     * Tactical planner of the stopped vehicle: it stands still. It has the perception and parameters that the collision
     * detector and the models of other vehicles may request.
     */
    public static final class StandStillPlanner extends AbstractLaneBasedTacticalPlanner implements WithDesiredSpeed
    {

        /** No desired lateral deviation. */
        private static final DistancedObject<Length> NO_DEVIATION = new DistancedObject<>(Length.ZERO, Length.ZERO);

        /**
         * Constructor.
         * @param gtu GTU
         * @param perception perception
         */
        StandStillPlanner(final LaneBasedGtu gtu, final LanePerception perception)
        {
            super(new IdmPlus(), gtu, perception);
        }

        @Override
        public OperationalPlan generateOperationalPlan(final Duration startTime, final DirectedPoint2d locationAtStartTime)
                throws GtuException, NetworkException, ParameterException
        {
            return LaneOperationalPlanBuilder.buildPlanFromSimplePlan(getGtu(),
                    new SimpleOperationalPlan(Acceleration.ZERO, Duration.ofSI(1.0)),
                    getGtu().getParameters().getParameter(ParameterTypes.LCDUR), NO_DEVIATION);
        }

        @Override
        public Speed getDesiredSpeed()
        {
            return Speed.ZERO;
        }

        /**
         * Factory of {@link StandStillPlanner}s.
         */
        public static final class Factory implements LaneBasedTacticalPlannerFactory<StandStillPlanner>
        {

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
                return parameters;
            }

            @Override
            public StandStillPlanner create(final LaneBasedGtu gtu) throws GtuException
            {
                LanePerception perception = new CategoricalLanePerception(gtu);
                perception.addPerceptionCategory(new DirectEgoPerception<>(perception));
                perception.addPerceptionCategory(new DirectNeighborsPerception(perception, PerceivedGtuType.WRAP));
                perception.addPerceptionCategory(new DirectInfrastructurePerception(perception));
                return new StandStillPlanner(gtu, perception);
            }

        }

    }

}
