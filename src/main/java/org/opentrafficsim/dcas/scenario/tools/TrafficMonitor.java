package org.opentrafficsim.dcas.scenario.tools;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.TreeMap;
import java.util.concurrent.ConcurrentHashMap;
import java.util.stream.Collectors;

import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Length;
import org.djutils.event.Event;
import org.djutils.event.EventListener;
import org.opentrafficsim.core.gtu.Gtu;
import org.opentrafficsim.core.gtu.RelativePosition;
import org.opentrafficsim.dcas.tactical.DcasTacticalPlanner;
import org.opentrafficsim.dcas.tactical.DcasUserInterface.DcasState;
import org.opentrafficsim.dcas.tactical.EmergencyStop;
import org.opentrafficsim.road.gtu.CollisionDetector;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.network.LanePosition;
import org.opentrafficsim.road.network.RoadNetwork;
import org.opentrafficsim.road.network.object.LaneBasedObject;

/**
 * Monitors traffic in a scenario with an incident. It records collisions anywhere in the network (a vehicle that collides is
 * removed, or stops together with the vehicle it hit, see {@link CollisionHandling}), and DCAS events of all DCAS vehicles:
 * Transition Of Control (TOC) requests,
 * driver takeovers and minimum risk maneuvers. For TOC requests also the leader is recorded, to tell closing in on a slower
 * vehicle from a short gap (e.g. after a cut-in). The incident, collisions and minimum risk maneuvers are printed when they
 * happen. All events are counted before and after the incident, summarized at the end of the simulation, and written to
 * {@code events.csv}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class TrafficMonitor implements EventListener
{

    /** Sample interval of DCAS states [s]. */
    private static final double DT = 0.1;

    /** Event types, in order of the summary. */
    private static final String[] COUNTED = {"TOC_REQUEST", "TAKEOVER", "MRM", "COLLISION"};

    /** Event types that are printed when they happen (TOC requests and takeovers can be numerous, see the summary). */
    private static final Set<String> PRINTED = Set.of("INCIDENT", "COLLISION", "MRM");

    /** Speed difference above which a DCAS vehicle is considered to close in on its leader [m/s]. */
    private static final double CLOSING_SPEED = 2.0 / 3.6;

    /** Network. */
    private final RoadNetwork network;

    /** Title, printed above the summary. */
    private final String title;

    /** Output directory. */
    private final Path outputDirectory;

    /** What happens with vehicles that collide. */
    private final CollisionHandling collisionHandling;

    /** Collision detector. */
    private final CollisionDetector collisionDetector;

    /** Last sampled DCAS state per GTU id. */
    private final Map<String, DcasState> dcasStates = new HashMap<>();

    /** Start time of the last TOC request per GTU id. */
    private final Map<String, Double> tocStart = new HashMap<>();

    /** Ids of GTUs that collided. */
    private final Set<String> collided = ConcurrentHashMap.newKeySet();

    /** Ids of objects, including the vehicle that causes the incident. */
    private final Set<String> objects = ConcurrentHashMap.newKeySet();

    /** Type id per vehicle id, of all vehicles seen. */
    private final Map<String, String> vehicles = new HashMap<>();

    /** Highest speed per vehicle type, with the vehicle id. */
    private final Map<String, TopSpeed> topSpeeds = new TreeMap<>();

    /** Ids of DCAS vehicles that accelerated (more than 0.5 m/s2) while DCAS requested a takeover. */
    private final Set<String> acceleratingDuringToc = new java.util.LinkedHashSet<>();

    /** Recorded events. */
    private final List<Entry> entries = new ArrayList<>();

    /** Time of the incident [s]. */
    private double incidentTime = Double.NaN;

    /** Description of the incident. */
    private String incident = "none";

    /** Whether results have been reported. */
    private boolean reported = false;

    /**
     * Constructor. Should be created before GTUs are generated.
     * @param network network
     * @param title title, printed above the summary
     * @param outputDirectory output directory for events.csv
     * @param collisionHandling what happens with vehicles that collide
     */
    public TrafficMonitor(final RoadNetwork network, final String title, final Path outputDirectory,
            final CollisionHandling collisionHandling)
    {
        this.network = network;
        this.title = title;
        this.outputDirectory = outputDirectory;
        this.collisionHandling = collisionHandling;
        this.collisionDetector = new CollisionDetector(network);
        this.collisionDetector.addListener(this, CollisionDetector.COLLISION);
    }

    /**
     * Starts sampling DCAS states.
     */
    public void start()
    {
        this.network.getSimulator().scheduleEventRel(Duration.ZERO, this::sample);
    }

    /**
     * Registers the incident, at the moment it starts.
     * @param gtu static object, or vehicle that causes the incident
     * @param description description of the incident
     */
    public void setIncident(final LaneBasedGtu gtu, final String description)
    {
        this.objects.add(gtu.getId());
        this.incidentTime = now();
        this.incident = String.format(Locale.ROOT, "t = %.1f s, %s", this.incidentTime, description);
        add(entry(this.incidentTime, "INCIDENT", gtu, "", "", Double.NaN, description));
    }

    /**
     * Returns whether the GTU is an object, or the vehicle that causes the incident.
     * @param gtu GTU
     * @return whether the GTU is an object, or the vehicle that causes the incident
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
     * Prints the summary and writes events.csv, if not done yet. To be called when the simulation ends.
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
    }

    /**
     * Records a collision. Then either removes the GTU that collided (REMOVE), so that the collision does not become a second
     * incident, or stops it and the GTU it collided with, unless that is an object (STOP).
     * @param gtu GTU that collided
     * @param other object or GTU it collided with
     */
    private void collision(final LaneBasedGtu gtu, final LaneBasedObject other)
    {
        if (this.collided.contains(gtu.getId()) || this.objects.contains(gtu.getId()))
        {
            return;
        }
        this.collided.add(gtu.getId());
        double vOther = other instanceof Gtu otherGtu ? otherGtu.getSpeed().si : 0.0;
        String otherType = other instanceof Gtu otherGtu ? otherGtu.getType().getId() : other.getClass().getSimpleName();
        String otherState = other instanceof LaneBasedGtu otherGtu ? state(otherGtu) : "";
        boolean remove = this.collisionHandling.equals(CollisionHandling.REMOVE);
        add(entry(now(), "COLLISION", gtu, other.getId(), otherType, gtu.getSpeed().si - vOther,
                String.format(Locale.ROOT, "hit %s %s (%s) driving at %.0f km/h; %s", this.objects.contains(other.getId())
                        ? "the incident object/vehicle" : "vehicle", other.getId(), otherState, vOther * 3.6,
                        remove ? "vehicle removed from the simulation" : "both vehicles stop")));
        if (remove)
        {
            gtu.destroy();
        }
        else
        {
            gtu.stop();
            if (other instanceof LaneBasedGtu otherGtu && !this.objects.contains(otherGtu.getId())
                    && this.collided.add(otherGtu.getId()))
            {
                otherGtu.stop();
            }
        }
    }

    /**
     * Samples the DCAS state of all DCAS vehicles, and records changes.
     */
    private void sample()
    {
        double t = now();
        for (Gtu gtu : this.network.getGTUs())
        {
            String id = gtu.getId();
            if (!this.objects.contains(id))
            {
                String type = gtu.getType().getId();
                this.vehicles.putIfAbsent(id, type);
                TopSpeed top = this.topSpeeds.computeIfAbsent(type, (k) -> new TopSpeed());
                if (gtu.getSpeed().si > top.speed)
                {
                    top.speed = gtu.getSpeed().si;
                    top.gtuId = id;
                }
            }
            if (!(gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner) || this.collided.contains(id))
            {
                continue;
            }
            DcasState state = planner.getState();
            if (DcasState.TOC.equals(state) && gtu.getAcceleration().si > 0.5)
            {
                this.acceleratingDuringToc.add(id);
            }
            DcasState previous = this.dcasStates.put(id, state);
            if (previous == null || previous.equals(state))
            {
                continue;
            }
            LaneBasedGtu laneBasedGtu = (LaneBasedGtu) gtu;
            switch (state)
            {
                case TOC:
                    this.tocStart.put(id, t);
                    add(tocEntry(t, laneBasedGtu));
                    break;
                case OFF:
                    if (!planner.isEmergencyStopping())
                    {
                        Double start = this.tocStart.remove(id);
                        add(entry(t, "TAKEOVER", laneBasedGtu, "", "", Double.NaN, start == null ? "driver switched DCAS off"
                                : String.format(Locale.ROOT, "driver took over %.1f s after the TOC request", t - start)));
                    }
                    break;
                case MRM:
                    add(entry(t, "MRM", laneBasedGtu, "", "", Double.NaN, "DCAS starts a minimum risk maneuver"));
                    break;
                default:
                    break;
            }
        }
        if (!this.reported)
        {
            this.network.getSimulator().scheduleEventRel(Duration.ofSI(DT), this::sample);
        }
    }

    /**
     * Creates an entry for a TOC request, including the leader in the lane at that moment: its gap and speed difference show
     * whether the request is due to closing in on a slower vehicle, or due to a short gap (e.g. after a cut-in).
     * @param t time [s]
     * @param gtu DCAS vehicle
     * @return entry for a TOC request
     */
    private static Entry tocEntry(final double t, final LaneBasedGtu gtu)
    {
        try
        {
            LanePosition position = gtu.getPosition();
            Length front = gtu.getPosition(position.lane(), gtu.getFront());
            Optional<LaneBasedGtu> leader =
                    position.lane().getGtuAhead(front, RelativePosition.REAR, gtu.getSimulator().getSimulatorTime());
            if (leader.isPresent())
            {
                double gap = leader.get().getPosition(position.lane(), leader.get().getRear()).si - front.si;
                double dv = gtu.getSpeed().si - leader.get().getSpeed().si;
                return entry(t, "TOC_REQUEST", gtu, leader.get().getId(), leader.get().getType().getId(), dv,
                        String.format(Locale.ROOT, "leader at %.1f m driving %.0f km/h (%s); own acceleration %.1f m/s2", gap,
                                leader.get().getSpeed().si * 3.6, dv > CLOSING_SPEED ? "closing in" : "not slower",
                                gtu.getAcceleration().si));
            }
        }
        catch (RuntimeException ex)
        {
            // no position, record without leader
        }
        return entry(t, "TOC_REQUEST", gtu, "", "", Double.NaN, "no leader found in the lane");
    }

    /**
     * Returns the state of a GTU: DCAS state, EMERGENCY_STOP or MANUAL.
     * @param gtu GTU
     * @return state of a GTU
     */
    private static String state(final LaneBasedGtu gtu)
    {
        if (gtu.getTacticalPlanner() instanceof EmergencyStop stop && stop.isEmergencyStopping())
        {
            return "EMERGENCY_STOP";
        }
        if (gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
        {
            return "DCAS_" + planner.getState().name();
        }
        return "MANUAL";
    }

    /**
     * Creates an entry.
     * @param t time [s]
     * @param type event type
     * @param gtu GTU
     * @param otherId id of other GTU or object
     * @param otherType type of other GTU or object
     * @param dv speed difference [m/s]
     * @param details details
     * @return entry
     */
    private static Entry entry(final double t, final String type, final LaneBasedGtu gtu, final String otherId,
            final String otherType, final double dv, final String details)
    {
        String lane = "";
        double x = Double.NaN;
        try
        {
            LanePosition position = gtu.getPosition();
            if (position != null)
            {
                lane = position.lane().getId();
                x = position.position().si;
            }
        }
        catch (RuntimeException ex)
        {
            // not on a lane, leave empty
        }
        return new Entry(t, type, gtu.getId(), gtu.getType().getId(), state(gtu), lane, x, gtu.getSpeed().si, otherId,
                otherType, dv, details);
    }

    /**
     * Adds and prints an entry.
     * @param entry entry
     */
    private void add(final Entry entry)
    {
        this.entries.add(entry);
        if (PRINTED.contains(entry.type()))
        {
            System.out.println(String.format(Locale.ROOT, "[t = %6.1f s] %-9s %s (%s, %s) lane %s at x = %.0f m, %.0f km/h: %s",
                    entry.t(), entry.type(), entry.gtuId(), entry.gtuType(), entry.state(), entry.lane(), entry.x(),
                    entry.v() * 3.6, entry.details()));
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
     * Prints the summary and writes the events, once.
     */
    private synchronized void report()
    {
        if (this.reported)
        {
            return;
        }
        this.reported = true;

        StringBuilder text = new StringBuilder();
        text.append(String.format(Locale.ROOT, "%n=== %s, t = %.1f s ===%n", this.title, now()));
        text.append("Incident: ").append(this.incident).append('\n');
        Map<String, Long> perType = this.vehicles.values().stream()
                .collect(Collectors.groupingBy((type) -> type, TreeMap::new, Collectors.counting()));
        text.append("Vehicles: ").append(this.vehicles.size()).append(' ').append(perType).append('\n');
        long ordered = this.network.getGTUs().stream()
                .filter((gtu) -> gtu.getTacticalPlanner() instanceof EmergencyStop stop && stop.isEmergencyStopping()).count();
        text.append(String.format(Locale.ROOT, "Vehicles ordered to stop by the scenario: %d; collisions handled with %s%n",
                ordered, this.collisionHandling));
        text.append(String.format(Locale.ROOT, "%-14s %15s %15s%n", "", "before incident", "after incident"));
        for (String type : COUNTED)
        {
            int before = 0;
            int after = 0;
            for (Entry entry : this.entries)
            {
                if (entry.type().equals(type))
                {
                    if (Double.isNaN(this.incidentTime) || entry.t() < this.incidentTime)
                    {
                        before++;
                    }
                    else
                    {
                        after++;
                    }
                }
            }
            text.append(String.format(Locale.ROOT, "%-14s %15d %15d%n", type, before, after));
        }
        long tocs = this.entries.stream().filter((e) -> e.type().equals("TOC_REQUEST")).count();
        long notSlower = this.entries.stream()
                .filter((e) -> e.type().equals("TOC_REQUEST") && !Double.isNaN(e.dv()) && e.dv() <= CLOSING_SPEED).count();
        long vehiclesWithToc = this.entries.stream().filter((e) -> e.type().equals("TOC_REQUEST")).map((e) -> e.gtuId())
                .distinct().count();
        long dcasVehicles = this.vehicles.values().stream().filter((type) -> type.startsWith("DCAS")).count();
        text.append(String.format(Locale.ROOT, "TOC requests: %d, by %d of %d DCAS vehicles; in %d of them the leader was not "
                + "slower (short gap, e.g. a cut-in), in the other %d DCAS was closing in on a slower leader%n", tocs,
                vehiclesWithToc, dcasVehicles, notSlower, tocs - notSlower));
        text.append(String.format(Locale.ROOT, "DCAS vehicles that accelerated (> 0.5 m/s2) while DCAS requested a takeover: %d%n",
                this.acceleratingDuringToc.size()));
        text.append("Highest speed per type:");
        this.topSpeeds.forEach((type, top) -> text.append(String.format(Locale.ROOT, " %s %.0f km/h (vehicle %s);", type,
                top.speed * 3.6, top.gtuId)));
        text.append('\n');
        for (Entry entry : this.entries)
        {
            if (entry.type().equals("COLLISION"))
            {
                text.append(String.format(Locale.ROOT, "  collision t = %.1f s: %s (%s, %s) at %.0f km/h, %s%n", entry.t(),
                        entry.gtuId(), entry.gtuType(), entry.state(), entry.v() * 3.6, entry.details()));
            }
        }

        StringBuilder csv = new StringBuilder("t_s,event,gtu,gtu_type,state,lane,x_m,v_kmh,other,other_type,dv_kmh,details\n");
        for (Entry entry : this.entries)
        {
            csv.append(String.format(Locale.ROOT, "%.2f,%s,%s,%s,%s,%s,%s,%.1f,%s,%s,%s,\"%s\"%n", entry.t(), entry.type(),
                    entry.gtuId(), entry.gtuType(), entry.state(), entry.lane(),
                    Double.isNaN(entry.x()) ? "" : String.format(Locale.ROOT, "%.1f", entry.x()), entry.v() * 3.6,
                    entry.otherId(), entry.otherType(),
                    Double.isNaN(entry.dv()) ? "" : String.format(Locale.ROOT, "%.1f", entry.dv() * 3.6), entry.details()));
        }
        try
        {
            Files.createDirectories(this.outputDirectory);
            Files.writeString(this.outputDirectory.resolve("events.csv"), csv, StandardCharsets.UTF_8);
            text.append("Events written to " + this.outputDirectory.resolve("events.csv").toAbsolutePath() + "\n");
        }
        catch (IOException ex)
        {
            text.append("Could not write events to " + this.outputDirectory.toAbsolutePath() + ": " + ex.getMessage() + "\n");
        }
        System.out.println(text);
    }

    /**
     * Highest speed of a vehicle type, and the vehicle that drove it.
     */
    private static final class TopSpeed
    {
        /** Speed [m/s]. */
        private double speed = 0.0;

        /** Vehicle id. */
        private String gtuId = "";
    }

    /**
     * What happens with vehicles that collide.
     */
    public enum CollisionHandling
    {
        /** The vehicle that collided is removed, the vehicle it hit continues: a collision never causes a new blockage. */
        REMOVE,

        /** Both vehicles stop and stay, as an obstacle for others (pile-ups possible). */
        STOP;
    }

    /**
     * Recorded event.
     * @param t time [s]
     * @param type event type
     * @param gtuId GTU id
     * @param gtuType GTU type id
     * @param state state of the GTU (DCAS state, EMERGENCY_STOP or MANUAL)
     * @param lane lane id
     * @param x position on the lane [m]
     * @param v speed [m/s]
     * @param otherId id of other GTU or object
     * @param otherType type of other GTU or object
     * @param dv speed difference [m/s]
     * @param details details
     */
    private record Entry(double t, String type, String gtuId, String gtuType, String state, String lane, double x, double v,
            String otherId, String otherType, double dv, String details)
    {
    }

}
