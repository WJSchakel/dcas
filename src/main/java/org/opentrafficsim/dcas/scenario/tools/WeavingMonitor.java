package org.opentrafficsim.dcas.scenario.tools;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Deque;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.Predicate;

import org.djunits.value.vdouble.scalar.Duration;
import org.djutils.event.Event;
import org.djutils.event.EventListener;
import org.opentrafficsim.base.parameters.ParameterException;
import org.opentrafficsim.base.parameters.ParameterTypeLength;
import org.opentrafficsim.core.gtu.Gtu;
import org.opentrafficsim.core.network.Link;
import org.opentrafficsim.core.network.Network;
import org.opentrafficsim.core.network.Node;
import org.opentrafficsim.dcas.tactical.DcasFunctionInfrastructure;
import org.opentrafficsim.dcas.tactical.DcasTacticalPlanner;
import org.opentrafficsim.dcas.tactical.DcasUserInterface.DcasState;
import org.opentrafficsim.road.gtu.CollisionDetector;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.strategical.LaneBasedStrategicalPlanner;
import org.opentrafficsim.road.network.CrossSectionLink;
import org.opentrafficsim.road.network.Lane;
import org.opentrafficsim.road.network.LanePosition;
import org.opentrafficsim.road.network.RoadNetwork;
import org.opentrafficsim.road.network.Shoulder;
import org.opentrafficsim.road.network.object.LaneBasedObject;

/**
 * Monitors traffic in a weaving section, where an on-ramp continues as an auxiliary lane that leaves the highway again as an
 * off-ramp. Vehicles are sampled at 10 Hz and classified by their {@link Movement}. Per vehicle the monitor records where it
 * makes the lane change its movement requires (leaving the auxiliary lane, or entering it), its travel time through the weaving
 * section, its lane changes, the time it stands still near the weaving section, and whether it leaves the network at its
 * destination. Of vehicles with DCAS it records the DCAS state: Transition Of Control (TOC) requests (including whether a lane
 * change for the weaving was pending at that moment), takeovers, TOC requests that end without takeover, re-activations and
 * minimum risk maneuvers, and the share of time DCAS is in control in the weaving section.
 * <p>
 * Positions are given as {@code s}: the distance along the road from the start of the weaving section, i.e. negative upstream
 * of the weaving section (highway or on-ramp), from 0 to the weaving length in the weaving section, and beyond downstream
 * (highway or off-ramp).
 * <p>
 * Collisions are detected anywhere in the network. A vehicle that collides is removed from the simulation, so that it does not
 * block the weaving section. Minimum risk maneuvers, collisions, and vehicles that are removed before they reach the end of the
 * network (e.g. by OTS after an exception, such as a vehicle that reaches the end of the auxiliary lane without the lane change
 * its route requires) are printed when they happen. TOC requests and takeovers can be numerous, see the summary. Everything is
 * summarized at the end of the simulation, and written to {@code vehicles.csv}, {@code events.csv} and {@code summary.txt}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class WeavingMonitor implements EventListener
{

    /** Sample interval [s]. */
    private static final double DT = 0.1;

    /** Speed below which a vehicle stands still [m/s]. */
    private static final double STOP_SPEED = 1.0;

    /** Distance upstream of the weaving section in which standing still is counted [m]. */
    private static final double STOP_ZONE = 500.0;

    /** Distance to the end of the network within which a vehicle that is removed has arrived at the sink [m]. */
    private static final double ARRIVAL_DISTANCE = 25.0;

    /** Event types that are printed when they happen. */
    private static final Set<String> PRINTED = Set.of("MRM", "COLLISION", "REMOVED");

    /** Network. */
    private final RoadNetwork network;

    /** Title, printed above the summary. */
    private final String title;

    /** Output directory. */
    private final Path outputDirectory;

    /** Length of the weaving section [m]. */
    private final double weavingLength;

    /** Origin on the highway. */
    private final Node highwayOrigin;

    /** Origin of the on-ramp. */
    private final Node rampOrigin;

    /** Destination on the highway. */
    private final Node highwayDestination;

    /** Destination of the off-ramp. */
    private final Node rampDestination;

    /**
     * Lateral index of each lane, as the index of the lane in the weaving section it is connected to: 0 is the left lane, and
     * the auxiliary lane (and so the on-ramp and off-ramp) has the highest index.
     */
    private final Map<Lane, Integer> lateralIndex = new LinkedHashMap<>();

    /** Position of the start of each lane, relative to the start of the weaving section [m]. */
    private final Map<Lane, Double> laneStart = new LinkedHashMap<>();

    /** Position of the start of each link, relative to the start of the weaving section [m], for shoulders. */
    private final Map<Link, Double> linkStart = new LinkedHashMap<>();

    /** Lateral index of the auxiliary lane. */
    private final int auxiliaryIndex;

    /** Remaining length per lane change below which DCAS attempts a lane change (default) [m]. */
    private final double xLc = defaultValue(DcasFunctionInfrastructure.X_LC);

    /** Remaining length per lane change below which DCAS requests Transition Of Control (default) [m]. */
    private final double xToc = defaultValue(DcasFunctionInfrastructure.X_TOC);

    /** Remaining length per lane change below which DCAS performs a Minimum Risk Maneuver (default) [m]. */
    private final double xMrm = defaultValue(DcasFunctionInfrastructure.X_MRM);

    /** Movement per GTU id, of GTUs in the network (also read by colorers in the animation thread). */
    private final Map<String, Movement> movements = new ConcurrentHashMap<>();

    /** Ids of GTUs that collided (also read by colorers in the animation thread). */
    private final Set<String> collided = ConcurrentHashMap.newKeySet();

    /** Vehicles, in order of appearance. */
    private final Map<String, Vehicle> vehicles = new LinkedHashMap<>();

    /** Recorded events. */
    private final List<Entry> entries = new ArrayList<>();

    /** Whether results have been reported. */
    private boolean reported = false;

    /**
     * Constructor. Should be created before GTUs are generated, so that the collision detector sees all GTUs.
     * @param network network
     * @param weavingLink weaving section, of which the right-most lane is the auxiliary lane
     * @param highwayOrigin origin on the highway
     * @param rampOrigin origin of the on-ramp
     * @param highwayDestination destination on the highway
     * @param rampDestination destination of the off-ramp
     * @param title title, printed above the summary
     * @param outputDirectory output directory
     */
    @SuppressWarnings("checkstyle:parameternumber")
    public WeavingMonitor(final RoadNetwork network, final CrossSectionLink weavingLink, final Node highwayOrigin,
            final Node rampOrigin, final Node highwayDestination, final Node rampDestination, final String title,
            final Path outputDirectory)
    {
        this.network = network;
        this.title = title;
        this.outputDirectory = outputDirectory;
        this.weavingLength = weavingLink.getLength().si;
        this.highwayOrigin = highwayOrigin;
        this.rampOrigin = rampOrigin;
        this.highwayDestination = highwayDestination;
        this.rampDestination = rampDestination;
        this.auxiliaryIndex = weavingLink.getLanes().size() - 1;
        indexLanes(weavingLink);

        CollisionDetector collisionDetector = new CollisionDetector(network);
        collisionDetector.addListener(this, CollisionDetector.COLLISION);
        network.addListener(this, Network.GTU_REMOVE_EVENT);
    }

    /**
     * Stores the lateral index and start position of all lanes connected to the weaving section, by following the lanes
     * downstream and upstream from the lanes in the weaving section. Shoulders are skipped.
     * @param weavingLink weaving section
     */
    private void indexLanes(final CrossSectionLink weavingLink)
    {
        List<Lane> lanes = new ArrayList<>(weavingLink.getLanes());
        lanes.sort(Comparator.comparingDouble((Lane lane) -> -lane.getOffsetAtBegin().si)); // positive offset is left
        Deque<Lane> downstream = new ArrayDeque<>();
        Deque<Lane> upstream = new ArrayDeque<>();
        for (int i = 0; i < lanes.size(); i++)
        {
            this.lateralIndex.put(lanes.get(i), i);
            this.laneStart.put(lanes.get(i), 0.0);
            downstream.add(lanes.get(i));
            upstream.add(lanes.get(i));
        }
        while (!downstream.isEmpty())
        {
            Lane lane = downstream.poll();
            for (Lane next : lane.nextLanes(null))
            {
                if (!(next instanceof Shoulder) && !this.laneStart.containsKey(next))
                {
                    this.lateralIndex.put(next, this.lateralIndex.get(lane));
                    this.laneStart.put(next, this.laneStart.get(lane) + lane.getLength().si);
                    downstream.add(next);
                }
            }
        }
        while (!upstream.isEmpty())
        {
            Lane lane = upstream.poll();
            for (Lane previous : lane.prevLanes(null))
            {
                if (!(previous instanceof Shoulder) && !this.laneStart.containsKey(previous))
                {
                    this.lateralIndex.put(previous, this.lateralIndex.get(lane));
                    this.laneStart.put(previous, this.laneStart.get(lane) - previous.getLength().si);
                    upstream.add(previous);
                }
            }
        }
        this.laneStart.forEach((lane, start) -> this.linkStart.putIfAbsent(lane.getLink(), start));
    }

    /**
     * Starts sampling.
     */
    public void start()
    {
        this.network.getSimulator().scheduleEventRel(Duration.ZERO, this::sample);
    }

    /**
     * Returns the movement of a GTU.
     * @param gtu GTU
     * @return movement of the GTU, {@code UNKNOWN} if its origin or destination is not (yet) known
     */
    public Movement getMovement(final Gtu gtu)
    {
        Movement movement = this.movements.get(gtu.getId());
        if (movement == null)
        {
            movement = classify(gtu);
            if (!movement.equals(Movement.UNKNOWN) && !gtu.isDestroyed())
            {
                this.movements.put(gtu.getId(), movement);
            }
        }
        return movement;
    }

    /**
     * Classifies the movement of a GTU from its origin and destination.
     * @param gtu GTU
     * @return movement of the GTU
     */
    private Movement classify(final Gtu gtu)
    {
        if (!(gtu instanceof LaneBasedGtu laneBasedGtu))
        {
            return Movement.UNKNOWN;
        }
        LaneBasedStrategicalPlanner planner;
        try
        {
            planner = laneBasedGtu.getStrategicalPlanner();
        }
        catch (RuntimeException ex)
        {
            return Movement.UNKNOWN;
        }
        if (planner == null)
        {
            return Movement.UNKNOWN;
        }
        Node origin = planner.getOrigin().orElse(null);
        Node destination = planner.getDestination().orElse(null);
        boolean toHighway = this.highwayDestination.equals(destination);
        boolean toRamp = this.rampDestination.equals(destination);
        if (this.highwayOrigin.equals(origin))
        {
            return toHighway ? Movement.HIGHWAY_TO_HIGHWAY : (toRamp ? Movement.HIGHWAY_TO_RAMP : Movement.UNKNOWN);
        }
        if (this.rampOrigin.equals(origin))
        {
            return toHighway ? Movement.RAMP_TO_HIGHWAY : (toRamp ? Movement.RAMP_TO_RAMP : Movement.UNKNOWN);
        }
        return Movement.UNKNOWN;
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
     * Prints the summary and writes the output files, if not done yet. To be called when the simulation ends.
     */
    public void finish()
    {
        report();
    }

    @Override
    public void notify(final Event event)
    {
        if (CollisionDetector.COLLISION.equals(event.getType()))
        {
            Object[] payload = (Object[]) event.getContent();
            collision((LaneBasedGtu) payload[0], (LaneBasedObject) payload[1]);
        }
        else if (Network.GTU_REMOVE_EVENT.equals(event.getType()))
        {
            removed((String) event.getContent());
        }
    }

    /**
     * Samples all vehicles.
     */
    private void sample()
    {
        if (this.reported)
        {
            return;
        }
        double t = now();
        for (Gtu gtu : this.network.getGTUs())
        {
            if (gtu instanceof LaneBasedGtu laneBasedGtu && !this.collided.contains(gtu.getId()))
            {
                sample(laneBasedGtu, t);
            }
        }
        this.network.getSimulator().scheduleEventRel(Duration.ofSI(DT), this::sample);
    }

    /**
     * Samples a vehicle.
     * @param gtu vehicle
     * @param t time [s]
     */
    private void sample(final LaneBasedGtu gtu, final double t)
    {
        LanePosition position;
        try
        {
            position = gtu.getPosition();
        }
        catch (RuntimeException ex)
        {
            return; // e.g. being destroyed
        }
        if (position == null)
        {
            return;
        }
        Vehicle vehicle = this.vehicles.computeIfAbsent(gtu.getId(), (id) -> new Vehicle(gtu, getMovement(gtu), t));
        Lane lane = position.lane();
        double s = s(lane, position.position().si);
        Integer index = this.lateralIndex.get(lane); // null on a shoulder
        double v = gtu.getSpeed().si;
        boolean inWeavingSection = s >= 0.0 && s < this.weavingLength;
        vehicle.lastLink = lane.getLink();
        vehicle.lastLaneId = lane.getId();
        vehicle.lastSpeed = v;
        vehicle.lastRemaining = lane.getLength().si - position.position().si;
        vehicle.lastS = s;

        // lane changes, by lateral position (so also a lane change at the transition to the next link is found)
        if (index != null)
        {
            if (vehicle.lastIndex >= 0 && index != vehicle.lastIndex)
            {
                vehicle.laneChanges++;
                if (inWeavingSection)
                {
                    vehicle.laneChangesWeaving++;
                }
            }
            vehicle.lastIndex = index;
        }

        // position of the lane change that the movement requires in the weaving section
        if (Double.isNaN(vehicle.sManeuver) && index != null && s >= 0.0)
        {
            if ((vehicle.movement.equals(Movement.RAMP_TO_HIGHWAY) && index < this.auxiliaryIndex)
                    || (vehicle.movement.equals(Movement.HIGHWAY_TO_RAMP) && index == this.auxiliaryIndex))
            {
                vehicle.sManeuver = s;
            }
        }

        // speed and standing still
        if (inWeavingSection)
        {
            vehicle.minSpeedWeaving = Math.min(vehicle.minSpeedWeaving, v);
        }
        if (s >= -STOP_ZONE && s < this.weavingLength && v < STOP_SPEED)
        {
            vehicle.stopTime += DT;
        }

        // DCAS state
        DcasState state = null;
        if (gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
        {
            state = planner.getState();
            DcasState previous = vehicle.state;
            vehicle.state = state;
            if (previous != null && !previous.equals(state))
            {
                transition(gtu, vehicle, previous, state, t, lane, s, index);
            }
            if (inWeavingSection)
            {
                vehicle.weavingSamples++;
                if (inControl(state))
                {
                    vehicle.weavingSamplesInControl++;
                }
            }
        }

        // passing the start and end of the weaving section
        if (s >= 0.0 && Double.isNaN(vehicle.tWeavingIn))
        {
            vehicle.tWeavingIn = t;
            vehicle.stateAtWeavingIn = state == null ? "" : state.name();
        }
        if (s >= this.weavingLength && Double.isNaN(vehicle.tWeavingOut))
        {
            vehicle.tWeavingOut = t;
        }
    }

    /**
     * Records a change of the DCAS state.
     * @param gtu vehicle
     * @param vehicle vehicle data
     * @param previous previous DCAS state
     * @param state current DCAS state
     * @param t time [s]
     * @param lane lane
     * @param s position relative to the start of the weaving section [m]
     * @param index lateral index of the lane, {@code null} on a shoulder
     */
    @SuppressWarnings("checkstyle:parameternumber")
    private void transition(final LaneBasedGtu gtu, final Vehicle vehicle, final DcasState previous, final DcasState state,
            final double t, final Lane lane, final double s, final Integer index)
    {
        int pending = pendingLaneChanges(vehicle.movement, index, s);
        switch (state)
        {
            case TOC:
                vehicle.tocRequests++;
                vehicle.tocStart = t;
                add(entry(t, "TOC_REQUEST", gtu, vehicle, lane, s, pending, null, Double.NaN, describePending(pending, s)));
                break;
            case OFF:
                if (!Double.isNaN(vehicle.tocStart))
                {
                    vehicle.takeovers++;
                    add(entry(t, "TAKEOVER", gtu, vehicle, lane, s, pending, null, Double.NaN,
                            String.format(Locale.ROOT, "driver took over %.1f s after the TOC request; %s", t - vehicle.tocStart,
                                    describePending(pending, s))));
                    vehicle.tocStart = Double.NaN;
                }
                else
                {
                    add(entry(t, "DCAS_OFF", gtu, vehicle, lane, s, pending, null, Double.NaN,
                            "DCAS switched off without TOC request"));
                }
                break;
            case MRM:
                vehicle.mrms++;
                add(entry(t, "MRM", gtu, vehicle, lane, s, pending, null, Double.NaN,
                        "DCAS starts a minimum risk maneuver; " + describePending(pending, s)));
                break;
            case ON:
            case SYNC:
                if (previous.equals(DcasState.TOC) || previous.equals(DcasState.MRM))
                {
                    vehicle.cancelledTocs++;
                    add(entry(t, "TOC_CANCELLED", gtu, vehicle, lane, s, pending, null, Double.NaN,
                            String.format(Locale.ROOT, "DCAS continues without takeover, %.1f s after the TOC request",
                                    t - vehicle.tocStart)));
                    vehicle.tocStart = Double.NaN;
                }
                else if (previous.equals(DcasState.OFF))
                {
                    vehicle.activations++;
                    add(entry(t, "DCAS_ON", gtu, vehicle, lane, s, pending, null, Double.NaN, "DCAS (re)activated"));
                }
                break;
            default:
                break;
        }
    }

    /**
     * Returns the number of lane changes that the movement still requires in the weaving section, at the given lane and
     * position.
     * @param movement movement
     * @param index lateral index of the lane, {@code null} on a shoulder
     * @param s position relative to the start of the weaving section [m]
     * @return number of lane changes that the movement still requires in the weaving section
     */
    private int pendingLaneChanges(final Movement movement, final Integer index, final double s)
    {
        if (index == null || s >= this.weavingLength)
        {
            return 0;
        }
        if (movement.equals(Movement.HIGHWAY_TO_HIGHWAY) || movement.equals(Movement.RAMP_TO_HIGHWAY))
        {
            return index == this.auxiliaryIndex ? 1 : 0;
        }
        if (movement.equals(Movement.HIGHWAY_TO_RAMP) || movement.equals(Movement.RAMP_TO_RAMP))
        {
            return this.auxiliaryIndex - index;
        }
        return 0;
    }

    /**
     * Describes the lane changes that are still required in the weaving section.
     * @param pending number of lane changes that are still required
     * @param s position relative to the start of the weaving section [m]
     * @return description of the lane changes that are still required in the weaving section
     */
    private String describePending(final int pending, final double s)
    {
        if (pending == 0)
        {
            return "no lane change pending for the weaving";
        }
        double remaining = this.weavingLength - s;
        return String.format(Locale.ROOT, "%d lane change(s) pending for the weaving, within %.0f m (%.0f m per lane change)",
                pending, remaining, remaining / pending);
    }

    /**
     * Records a collision and removes the vehicle that collided, so that it does not block the weaving section.
     * @param gtu vehicle that collided
     * @param other object or vehicle it collided with
     */
    private void collision(final LaneBasedGtu gtu, final LaneBasedObject other)
    {
        if (!this.collided.add(gtu.getId()))
        {
            return;
        }
        double t = now();
        Vehicle vehicle = this.vehicles.computeIfAbsent(gtu.getId(), (id) -> new Vehicle(gtu, getMovement(gtu), t));
        vehicle.collided = true;
        Lane lane = null;
        double s = Double.NaN;
        Integer index = null;
        try
        {
            LanePosition position = gtu.getPosition();
            lane = position.lane();
            s = s(lane, position.position().si);
            index = this.lateralIndex.get(lane);
        }
        catch (RuntimeException ex)
        {
            // no position, record without
        }
        double vOther = other instanceof Gtu otherGtu ? otherGtu.getSpeed().si : 0.0;
        String otherDescription = other instanceof LaneBasedGtu otherGtu
                ? String.format(Locale.ROOT, "%s, %s, %s", otherGtu.getType().getId(), getMovement(otherGtu).getLabel(),
                        state(otherGtu))
                : other.getClass().getSimpleName();
        add(entry(t, "COLLISION", gtu, vehicle, lane, s, pendingLaneChanges(vehicle.movement, index, s), other,
                gtu.getSpeed().si - vOther, String.format(Locale.ROOT, "hit %s (%s) driving at %.0f km/h; vehicle removed",
                        other.getId(), otherDescription, vOther * 3.6)));
        // remove after the move in which the collision is detected is finished
        this.network.getSimulator().scheduleEventRel(Duration.ZERO, () ->
        {
            if (!gtu.isDestroyed())
            {
                gtu.destroy();
            }
        });
    }

    /**
     * Registers that a GTU left the network, at a sink or after a collision.
     * @param id GTU id
     */
    private void removed(final String id)
    {
        this.movements.remove(id);
        Vehicle vehicle = this.vehicles.get(id);
        if (vehicle == null || this.reported)
        {
            return;
        }
        vehicle.tEnd = now();
        if (vehicle.lastLink == null)
        {
            return; // never sampled on a lane
        }
        Node endNode = vehicle.lastLink.getEndNode();
        if (vehicle.collided)
        {
            vehicle.end = "collision";
        }
        else if (vehicle.lastRemaining < ARRIVAL_DISTANCE
                && (this.highwayDestination.equals(endNode) || this.rampDestination.equals(endNode)))
        {
            vehicle.end = endNode.equals(expectedDestination(vehicle.movement)) ? "destination" : "wrong destination";
        }
        else
        {
            // not at the end of the network, e.g. removed by OTS after an exception (see log)
            vehicle.end = String.format(Locale.ROOT, "removed at s = %.0f m", vehicle.lastS);
            int pending = pendingLaneChanges(vehicle.movement, vehicle.lastIndex < 0 ? null : vehicle.lastIndex, vehicle.lastS);
            add(new Entry(vehicle.tEnd, "REMOVED", vehicle.id, vehicle.type, vehicle.movement,
                    vehicle.state == null ? "MANUAL" : "DCAS_" + vehicle.state.name(), vehicle.lastLink.getId(),
                    vehicle.lastLaneId, vehicle.lastS, vehicle.lastSpeed, pending, "", "", Double.NaN,
                    "removed before the end of the network, e.g. by OTS after an exception (see the log); "
                            + describePending(pending, vehicle.lastS)));
        }
    }

    /**
     * Returns the destination of a movement.
     * @param movement movement
     * @return destination of the movement, {@code null} if unknown
     */
    private Node expectedDestination(final Movement movement)
    {
        return switch (movement)
        {
            case HIGHWAY_TO_HIGHWAY, RAMP_TO_HIGHWAY -> this.highwayDestination;
            case HIGHWAY_TO_RAMP, RAMP_TO_RAMP -> this.rampDestination;
            default -> null;
        };
    }

    /**
     * Returns the position relative to the start of the weaving section.
     * @param lane lane
     * @param position position on the lane [m]
     * @return position relative to the start of the weaving section [m], NaN if the lane is not connected to the weaving
     *         section
     */
    private double s(final Lane lane, final double position)
    {
        Double start = this.laneStart.get(lane);
        if (start == null)
        {
            start = this.linkStart.get(lane.getLink()); // shoulder
        }
        return start == null ? Double.NaN : start + position;
    }

    /**
     * Returns whether a TOC request happened while a lane change for the weaving was pending, with less than {@code xToc} per
     * lane change left, i.e. when DCAS requests TOC because it did not make the lane change in time.
     * @param entry TOC request
     * @return whether a TOC request happened for a lane change for the weaving
     */
    private boolean isForWeavingLaneChange(final Entry entry)
    {
        return entry.pending() > 0 && (this.weavingLength - entry.s()) / entry.pending() < this.xToc;
    }

    /**
     * Returns the default value of a parameter.
     * @param parameterType parameter type
     * @return default value of the parameter, NaN if it has none
     */
    private static double defaultValue(final ParameterTypeLength parameterType)
    {
        try
        {
            return parameterType.getDefaultValue().si;
        }
        catch (ParameterException ex)
        {
            return Double.NaN;
        }
    }

    /**
     * Returns whether DCAS is in control in the given state.
     * @param state DCAS state
     * @return whether DCAS is in control in the given state
     */
    private static boolean inControl(final DcasState state)
    {
        return state.equals(DcasState.ON) || state.equals(DcasState.SYNC);
    }

    /**
     * Returns the state of a GTU: DCAS state, or MANUAL.
     * @param gtu GTU
     * @return state of a GTU
     */
    private static String state(final LaneBasedGtu gtu)
    {
        return gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner ? "DCAS_" + planner.getState().name()
                : "MANUAL";
    }

    /**
     * Creates an entry.
     * @param t time [s]
     * @param type event type
     * @param gtu GTU
     * @param vehicle vehicle data
     * @param lane lane, may be {@code null}
     * @param s position relative to the start of the weaving section [m]
     * @param pending number of lane changes that are still required in the weaving section
     * @param other other GTU or object, may be {@code null}
     * @param dv speed difference with the other GTU or object [m/s]
     * @param details details
     * @return entry
     */
    @SuppressWarnings("checkstyle:parameternumber")
    private static Entry entry(final double t, final String type, final LaneBasedGtu gtu, final Vehicle vehicle,
            final Lane lane, final double s, final int pending, final LaneBasedObject other, final double dv,
            final String details)
    {
        return new Entry(t, type, gtu.getId(), gtu.getType().getId(), vehicle.movement, state(gtu),
                lane == null ? "" : lane.getLink().getId(), lane == null ? "" : lane.getId(), s, gtu.getSpeed().si, pending,
                other == null ? "" : other.getId(),
                other == null ? "" : (other instanceof Gtu otherGtu ? otherGtu.getType().getId() : "object"), dv, details);
    }

    /**
     * Adds and possibly prints an entry.
     * @param entry entry
     */
    private void add(final Entry entry)
    {
        this.entries.add(entry);
        if (PRINTED.contains(entry.type()))
        {
            System.out.println(String.format(Locale.ROOT, "[t = %6.1f s] %-11s %s (%s, %s, %s) lane %s/%s at s = %.0f m, "
                    + "%.0f km/h: %s", entry.t(), entry.type(), entry.gtuId(), entry.gtuType(), entry.movement().getLabel(),
                    entry.state(), entry.link(), entry.lane(), entry.s(), entry.v() * 3.6, entry.details()));
        }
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
     * Prints the summary and writes the output files, once.
     */
    private synchronized void report()
    {
        if (this.reported)
        {
            return;
        }
        this.reported = true;
        double t = now();

        StringBuilder text = new StringBuilder();
        text.append(String.format(Locale.ROOT, "%n=== %s, t = %.1f s ===%n", this.title, t));
        text.append(String.format(Locale.ROOT, "Positions s are relative to the start of the weaving section (0 to %.0f m).%n",
                this.weavingLength));

        // traffic per movement
        text.append(String.format(Locale.ROOT, "%n%-22s %8s %8s %8s %8s %8s %8s %9s %10s %8s %8s %22s%n", "Movement",
                "vehicles", "arrived", "wrong", "removed", "crashed", "in net", "tt weave", "v weave", "LC weave", "stopped",
                "weaving LC at s [m]"));
        text.append(String.format(Locale.ROOT, "%-22s %8s %8s %8s %8s %8s %8s %9s %10s %8s %8s %22s%n", "", "", "", "dest.",
                "en route", "", "", "[s]", "[km/h]", "[-/veh]", "[veh]", "p10 / p50 / p90"));
        for (Movement movement : Movement.values())
        {
            List<Vehicle> group = select((v) -> v.movement.equals(movement));
            if (group.isEmpty())
            {
                continue;
            }
            List<Double> travelTimes = new ArrayList<>();
            List<Double> maneuvers = new ArrayList<>();
            double laneChanges = 0.0;
            int passed = 0;
            for (Vehicle vehicle : group)
            {
                if (!Double.isNaN(vehicle.tWeavingIn) && !Double.isNaN(vehicle.tWeavingOut))
                {
                    travelTimes.add(vehicle.tWeavingOut - vehicle.tWeavingIn);
                    laneChanges += vehicle.laneChangesWeaving;
                    passed++;
                }
                if (!Double.isNaN(vehicle.sManeuver))
                {
                    maneuvers.add(vehicle.sManeuver);
                }
            }
            double meanTravelTime = travelTimes.stream().mapToDouble((d) -> d).average().orElse(Double.NaN);
            maneuvers.sort(null);
            String maneuverText = movement.isWeaving() ? String.format(Locale.ROOT, "%.0f / %.0f / %.0f",
                    percentile(maneuvers, 0.1), percentile(maneuvers, 0.5), percentile(maneuvers, 0.9)) : "-";
            text.append(String.format(Locale.ROOT, "%-22s %8d %8d %8d %8d %8d %8d %9.1f %10.1f %8.2f %8d %22s%n",
                    movement.getLabel(), group.size(), count(group, (v) -> v.end.equals("destination")),
                    count(group, (v) -> v.end.equals("wrong destination")), count(group, (v) -> v.end.startsWith("removed")),
                    count(group, (v) -> v.collided), count(group, (v) -> Double.isNaN(v.tEnd)), meanTravelTime,
                    this.weavingLength / meanTravelTime * 3.6, passed == 0 ? Double.NaN : laneChanges / passed,
                    count(group, (v) -> v.stopTime > 0.0), maneuverText));
        }
        text.append(String.format(Locale.ROOT, "removed en route: removed from the simulation before reaching the end of the "
                + "network, e.g. by OTS after an exception (see the log);%ntt/v weave: travel time and space-mean speed "
                + "through the weaving section; LC weave: lane changes in the weaving section;%nstopped: vehicles standing "
                + "still from %.0f m upstream to the end of the weaving section; weaving LC: position of leaving (on-ramp to "
                + "highway) or entering (highway to off-ramp) the auxiliary lane.%n", STOP_ZONE));

        // DCAS per movement
        text.append(String.format(Locale.ROOT, "%n%-22s %8s %10s %10s %8s %9s %9s %9s %10s %8s %8s%n", "DCAS", "vehicles",
                "on at", "in control", "TOC", "TOC in", "TOC for", "takeover", "TOC ended", "MRM", "re-"));
        text.append(String.format(Locale.ROOT, "%-22s %8s %10s %10s %8s %9s %9s %9s %10s %8s %8s%n", "", "", "entry [%]",
                "weave [%]", "requests", "weave", "weave LC", "", "no t/o", "", "activ."));
        for (Movement movement : Movement.values())
        {
            List<Vehicle> group = select((v) -> v.dcas && v.movement.equals(movement));
            if (group.isEmpty())
            {
                continue;
            }
            List<Vehicle> entered = group.stream().filter((v) -> !v.stateAtWeavingIn.isEmpty()).toList();
            double onAtEntry = 100.0 * count(entered, (v) -> inControl(DcasState.valueOf(v.stateAtWeavingIn)))
                    / entered.size();
            double samples = group.stream().mapToInt((v) -> v.weavingSamples).sum();
            double inControl = 100.0 * group.stream().mapToInt((v) -> v.weavingSamplesInControl).sum() / samples;
            List<Entry> tocs = this.entries.stream()
                    .filter((e) -> e.type().equals("TOC_REQUEST") && e.movement().equals(movement)).toList();
            text.append(String.format(Locale.ROOT, "%-22s %8d %10.1f %10.1f %8d %9d %9d %9d %10d %8d %8d%n",
                    movement.getLabel(), group.size(), onAtEntry, inControl, tocs.size(),
                    tocs.stream().filter((e) -> e.s() >= 0.0 && e.s() < this.weavingLength).count(),
                    tocs.stream().filter(this::isForWeavingLaneChange).count(),
                    group.stream().mapToInt((v) -> v.takeovers).sum(), group.stream().mapToInt((v) -> v.cancelledTocs).sum(),
                    group.stream().mapToInt((v) -> v.mrms).sum(), group.stream().mapToInt((v) -> v.activations).sum()));
        }
        text.append(String.format(Locale.ROOT, "on at entry: DCAS in control (ON or SYNC) when entering the weaving section; in "
                + "control weave: share of DCAS vehicle time in the weaving section with DCAS in control;%nTOC for weave LC: TOC "
                + "request while a lane change for the weaving was pending, with less than xToc = %.0f m per lane change left "
                + "(DCAS%nlane change < %.0f m, TOC < %.0f m, MRM < %.0f m per lane change, defaults of DcasFunctionInfrastructure); "
                + "TOC ended no t/o: TOC request ended without takeover.%n", this.xToc, this.xLc, this.xToc, this.xMrm));

        // collisions
        List<Entry> collisions = this.entries.stream().filter((e) -> e.type().equals("COLLISION")).toList();
        text.append(String.format(Locale.ROOT, "%nCollisions: %d%n", collisions.size()));
        for (Entry entry : collisions)
        {
            text.append(String.format(Locale.ROOT, "  t = %.1f s: %s (%s, %s, %s) in lane %s/%s at s = %.0f m, %.0f km/h, %s%n",
                    entry.t(), entry.gtuId(), entry.gtuType(), entry.movement().getLabel(), entry.state(), entry.link(),
                    entry.lane(), entry.s(), entry.v() * 3.6, entry.details()));
        }

        try
        {
            Files.createDirectories(this.outputDirectory);
            Files.writeString(this.outputDirectory.resolve("vehicles.csv"), vehiclesCsv(), StandardCharsets.UTF_8);
            Files.writeString(this.outputDirectory.resolve("events.csv"), eventsCsv(), StandardCharsets.UTF_8);
            text.append("Output written to " + this.outputDirectory.toAbsolutePath() + " (vehicles.csv, events.csv, summary.txt)\n");
            Files.writeString(this.outputDirectory.resolve("summary.txt"), text, StandardCharsets.UTF_8);
        }
        catch (IOException ex)
        {
            text.append("Could not write output to " + this.outputDirectory.toAbsolutePath() + ": " + ex.getMessage() + "\n");
        }
        System.out.println(text);
    }

    /**
     * Returns the vehicles as CSV.
     * @return vehicles as CSV
     */
    private String vehiclesCsv()
    {
        StringBuilder csv = new StringBuilder("gtu,gtu_type,movement,dcas,t_start_s,t_end_s,end,tt_weaving_s,"
                + "weaving_lc_s_m,lane_changes,lane_changes_weaving,min_v_weaving_kmh,stop_time_s,dcas_at_weaving_entry,"
                + "dcas_in_control_weaving,toc_requests,takeovers,toc_ended_without_takeover,mrm,dcas_activations\n");
        for (Vehicle v : this.vehicles.values())
        {
            csv.append(String.format(Locale.ROOT, "%s,%s,%s,%b,%.1f,%s,%s,%s,%s,%d,%d,%s,%.1f,%s,%s,%d,%d,%d,%d,%d%n", v.id,
                    v.type, v.movement, v.dcas, v.tStart, number(v.tEnd, 1), v.end, number(v.tWeavingOut - v.tWeavingIn, 1),
                    number(v.sManeuver, 1), v.laneChanges, v.laneChangesWeaving,
                    number(Double.isInfinite(v.minSpeedWeaving) ? Double.NaN : v.minSpeedWeaving * 3.6, 1), v.stopTime,
                    v.stateAtWeavingIn,
                    v.weavingSamples == 0 ? "" : number((double) v.weavingSamplesInControl / v.weavingSamples, 3),
                    v.tocRequests, v.takeovers, v.cancelledTocs, v.mrms, v.activations));
        }
        return csv.toString();
    }

    /**
     * Returns the events as CSV.
     * @return events as CSV
     */
    private String eventsCsv()
    {
        StringBuilder csv = new StringBuilder(
                "t_s,event,gtu,gtu_type,movement,state,link,lane,s_m,v_kmh,pending_weaving_lc,other,other_type,dv_kmh,details\n");
        for (Entry e : this.entries)
        {
            csv.append(String.format(Locale.ROOT, "%.2f,%s,%s,%s,%s,%s,%s,%s,%s,%.1f,%d,%s,%s,%s,\"%s\"%n", e.t(), e.type(),
                    e.gtuId(), e.gtuType(), e.movement(), e.state(), e.link(), e.lane(), number(e.s(), 1), e.v() * 3.6,
                    e.pending(), e.otherId(), e.otherType(), number(e.dv() * 3.6, 1), e.details()));
        }
        return csv.toString();
    }

    /**
     * Returns the vehicles that comply with a condition.
     * @param condition condition
     * @return vehicles that comply with the condition
     */
    private List<Vehicle> select(final Predicate<Vehicle> condition)
    {
        return this.vehicles.values().stream().filter(condition).toList();
    }

    /**
     * Counts the vehicles that comply with a condition.
     * @param vehicles vehicles
     * @param condition condition
     * @return number of vehicles that comply with the condition
     */
    private static int count(final List<Vehicle> vehicles, final Predicate<Vehicle> condition)
    {
        return (int) vehicles.stream().filter(condition).count();
    }

    /**
     * Returns a percentile, by linear interpolation.
     * @param sorted sorted values
     * @param p percentile, 0 to 1
     * @return percentile, NaN if there are no values
     */
    private static double percentile(final List<Double> sorted, final double p)
    {
        if (sorted.isEmpty())
        {
            return Double.NaN;
        }
        double rank = p * (sorted.size() - 1);
        int low = (int) Math.floor(rank);
        int high = (int) Math.ceil(rank);
        return sorted.get(low) + (sorted.get(high) - sorted.get(low)) * (rank - low);
    }

    /**
     * Formats a number for CSV, empty if NaN.
     * @param value value
     * @param decimals number of decimals
     * @return formatted number, empty if NaN
     */
    private static String number(final double value, final int decimals)
    {
        return Double.isNaN(value) ? "" : String.format(Locale.ROOT, "%." + decimals + "f", value);
    }

    /**
     * Movement of a vehicle through the weaving section. Movements from the highway to the off-ramp and from the on-ramp to the
     * highway are weaving movements: they have to change lane in the weaving section.
     */
    public enum Movement
    {
        /** From the highway to the highway. */
        HIGHWAY_TO_HIGHWAY("highway -> highway", false),

        /** From the highway to the off-ramp: enters the auxiliary lane in the weaving section. */
        HIGHWAY_TO_RAMP("highway -> off-ramp", true),

        /** From the on-ramp to the highway: leaves the auxiliary lane in the weaving section. */
        RAMP_TO_HIGHWAY("on-ramp -> highway", true),

        /** From the on-ramp to the off-ramp: stays in the auxiliary lane. */
        RAMP_TO_RAMP("on-ramp -> off-ramp", false),

        /** Origin or destination not known. */
        UNKNOWN("unknown", false);

        /** Label. */
        private final String label;

        /** Whether this is a weaving movement. */
        private final boolean weaving;

        /**
         * Constructor.
         * @param label label
         * @param weaving whether this is a weaving movement
         */
        Movement(final String label, final boolean weaving)
        {
            this.label = label;
            this.weaving = weaving;
        }

        /**
         * Returns the label.
         * @return label
         */
        public String getLabel()
        {
            return this.label;
        }

        /**
         * Returns whether this is a weaving movement, i.e. one that has to change lane in the weaving section.
         * @return whether this is a weaving movement
         */
        public boolean isWeaving()
        {
            return this.weaving;
        }
    }

    /**
     * Data of a vehicle.
     */
    private static final class Vehicle
    {
        /** GTU id. */
        private final String id;

        /** GTU type id. */
        private final String type;

        /** Movement. */
        private final Movement movement;

        /** Whether the vehicle has DCAS. */
        private final boolean dcas;

        /** Time of the first sample [s]. */
        private final double tStart;

        /** Time the vehicle left the network [s]. */
        private double tEnd = Double.NaN;

        /** How the vehicle left the network. */
        private String end = "in network";

        /** Link of the last sample. */
        private Link lastLink;

        /** Lane id of the last sample. */
        private String lastLaneId = "";

        /** Speed of the last sample [m/s]. */
        private double lastSpeed = Double.NaN;

        /** Remaining distance on the lane of the last sample [m]. */
        private double lastRemaining = Double.POSITIVE_INFINITY;

        /** Position of the last sample, relative to the start of the weaving section [m]. */
        private double lastS = Double.NaN;

        /** Lateral lane index of the last sample, -1 if none yet. */
        private int lastIndex = -1;

        /** Time of entering the weaving section [s]. */
        private double tWeavingIn = Double.NaN;

        /** Time of leaving the weaving section [s]. */
        private double tWeavingOut = Double.NaN;

        /** Position of the lane change that the movement requires in the weaving section [m]. */
        private double sManeuver = Double.NaN;

        /** Number of lane changes. */
        private int laneChanges;

        /** Number of lane changes in the weaving section. */
        private int laneChangesWeaving;

        /** Minimum speed in the weaving section [m/s]. */
        private double minSpeedWeaving = Double.POSITIVE_INFINITY;

        /** Time standing still near the weaving section [s]. */
        private double stopTime;

        /** Last DCAS state. */
        private DcasState state;

        /** DCAS state when entering the weaving section, empty if no DCAS or not entered. */
        private String stateAtWeavingIn = "";

        /** Number of samples in the weaving section. */
        private int weavingSamples;

        /** Number of samples in the weaving section with DCAS in control. */
        private int weavingSamplesInControl;

        /** Start time of the current TOC request [s]. */
        private double tocStart = Double.NaN;

        /** Number of TOC requests. */
        private int tocRequests;

        /** Number of takeovers. */
        private int takeovers;

        /** Number of TOC requests that ended without takeover. */
        private int cancelledTocs;

        /** Number of minimum risk maneuvers. */
        private int mrms;

        /** Number of DCAS activations, after the first sample. */
        private int activations;

        /** Whether the vehicle collided. */
        private boolean collided;

        /**
         * Constructor.
         * @param gtu GTU
         * @param movement movement
         * @param tStart time of the first sample [s]
         */
        Vehicle(final LaneBasedGtu gtu, final Movement movement, final double tStart)
        {
            this.id = gtu.getId();
            this.type = gtu.getType().getId();
            this.movement = movement;
            this.dcas = gtu.getTacticalPlanner() instanceof DcasTacticalPlanner;
            this.tStart = tStart;
        }
    }

    /**
     * Recorded event.
     * @param t time [s]
     * @param type event type
     * @param gtuId GTU id
     * @param gtuType GTU type id
     * @param movement movement
     * @param state state of the GTU (DCAS state or MANUAL)
     * @param link link id
     * @param lane lane id
     * @param s position relative to the start of the weaving section [m]
     * @param v speed [m/s]
     * @param pending number of lane changes that are still required in the weaving section
     * @param otherId id of other GTU or object
     * @param otherType type of other GTU or object
     * @param dv speed difference [m/s]
     * @param details details
     */
    private record Entry(double t, String type, String gtuId, String gtuType, Movement movement, String state, String link,
            String lane, double s, double v, int pending, String otherId, String otherType, double dv, String details)
    {
    }

}
