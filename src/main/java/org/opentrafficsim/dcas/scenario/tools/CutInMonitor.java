package org.opentrafficsim.dcas.scenario.tools;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;

import org.djunits.value.vdouble.scalar.Duration;
import org.djutils.event.Event;
import org.djutils.event.EventListener;
import org.opentrafficsim.core.dsol.OtsSimulatorInterface;
import org.opentrafficsim.core.gtu.Gtu;
import org.opentrafficsim.core.gtu.GtuType;
import org.opentrafficsim.core.gtu.RelativePosition;
import org.opentrafficsim.core.network.LateralDirectionality;
import org.opentrafficsim.dcas.scenario.tools.CutInPlanner.Maneuver;
import org.opentrafficsim.dcas.tactical.Dcas.TocRequestLevel;
import org.opentrafficsim.dcas.tactical.DcasTacticalPlanner;
import org.opentrafficsim.dcas.tactical.DcasUserInterface.DcasState;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.network.Lane;

/**
 * Monitors the cut-ins of a {@link CutInPlanner} in front of a target, and all collisions. A cut-in event starts when the
 * cutting-in vehicle starts its lateral movement, and is observed for a fixed time. Every 0.1s the gap between the rear of the
 * cutting-in vehicle and the front of the target is sampled, and the time headway (THW) and time-to-collision (TTC) of the target
 * while the cutting-in vehicle is in its path (lateral overlap). Further key moments are detected: entering the target lane (lane
 * bookkeeping), brake onset of the target, and for DCAS targets a Transition Of Control (TOC) request, its escalation, the driver
 * taking over and a Minimum Risk Maneuver (MRM).
 * <p>
 * Collisions are found by this monitor for the cut-in (also before the target lane is entered), and through
 * {@link #notifyCollision(Event)} for all other collisions (e.g. a follower of the target). Vehicles that collide stop, and are
 * removed after a clearance time. Results are printed per event, summarized at the end, and written to {@code events.csv},
 * {@code timeseries.csv} and {@code collisions.csv}. The road is assumed straight along the x-axis.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class CutInMonitor
{

    /** Sample interval [s]. */
    private static final double DT = 0.1;

    /** Deceleration from which the target is considered to brake [m/s2]. */
    private static final double BRAKE_DECELERATION = 1.0;

    /** Minimum time-to-collision below which a cut-in is critical [s]. */
    private static final double TTC_CRITICAL = 1.5;

    /** Minimum time-to-collision below which a cut-in is a conflict [s]. */
    private static final double TTC_CONFLICT = 3.0;

    /** Deceleration a car can achieve [m/s2]. In OTS 1.8.1 the deceleration of human drivers (LMRS) is not bounded by it. */
    private static final double CAR_DECELERATION_LIMIT = 8.0;

    /** Header of the event output. */
    private static final String EVENTS_HEADER = "event,t_start_s,x_start_m,side,cutter,target,target_type,target_state,"
            + "thw_drawn_s,indicator_s,lane_change_s,cutter_brake_mps2,cutter_brake_s,v_target_kmh,v_cutter_kmh,dv_kmh,"
            + "gap_start_m,thw_start_s,ttc_start_s,t_entry_s,gap_entry_m,thw_entry_s,ttc_entry_s,dv_entry_kmh,a_required_entry_mps2,"
            + "t_in_path_s,brake_onset_after_entry_s,max_decel_mps2,decel_beyond_car_limit,min_gap_m,min_thw_s,min_ttc_s,"
            + "toc_after_entry_s,toc_high_after_entry_s,takeover_after_toc_s,mrm_after_entry_s,target_changed_lane,"
            + "secondary_collisions,outcome,severity,impact_speed_kmh,t_end_s\n";

    /** Simulator. */
    private final OtsSimulatorInterface simulator;

    /** Settings. */
    private final Settings settings;

    /** Output directory. */
    private final Path outputDirectory;

    /** GTU type of human drivers that can be a target (cars without DCAS). */
    private final GtuType humanType;

    /** All cut-in events. */
    private final List<CutInEvent> events = new ArrayList<>();

    /** Running events by target GTU id. */
    private final Map<String, CutInEvent> running = new ConcurrentHashMap<>();

    /** Ids of GTUs that collided, and were stopped. */
    private final Set<String> collided = ConcurrentHashMap.newKeySet();

    /** Cut-in event of GTUs that collided in a cut-in (target and cutting-in vehicle), by GTU id. */
    private final Map<String, CutInEvent> crashes = new ConcurrentHashMap<>();

    /** Time series. */
    private final StringBuilder timeSeries = new StringBuilder("t_s,event,gap_m,thw_s,ttc_s,v_target_kmh,v_cutter_kmh,"
            + "a_target_mps2,a_cutter_mps2,lateral_m,cutter_in_target_lane,in_path,dcas_state,toc_request\n");

    /** Collisions. */
    private final StringBuilder collisions =
            new StringBuilder("t_s,kind,event,gtu,gtu_type,collided_into,collided_into_type,x_m,dv_kmh\n");

    /** Number of collisions that are not between a cutting-in vehicle and its target. */
    private int otherCollisions = 0;

    /** Number of cutting-in vehicles created. */
    private int cutters = 0;

    /** Number of aborted cut-in attempts. */
    private int abortedAttempts = 0;

    /** Whether results have been reported. */
    private boolean reported = false;

    /**
     * Constructor.
     * @param simulator simulator
     * @param settings settings
     * @param outputDirectory output directory
     * @param humanType GTU type of human drivers that can be a target (cars without DCAS)
     */
    public CutInMonitor(final OtsSimulatorInterface simulator, final Settings settings, final Path outputDirectory,
            final GtuType humanType)
    {
        this.simulator = simulator;
        this.settings = settings;
        this.outputDirectory = outputDirectory;
        this.humanType = humanType;
    }

    /**
     * Starts sampling.
     */
    public void start()
    {
        this.simulator.scheduleEventRel(Duration.ZERO, this::sample);
    }

    /**
     * Ends all running events, prints the summary and writes the output, once. To be called when the simulation ends.
     */
    public synchronized void finish()
    {
        if (this.reported)
        {
            return;
        }
        this.reported = true;
        double t = now();
        for (CutInEvent event : new ArrayList<>(this.running.values()))
        {
            event.end(t, Outcome.INCOMPLETE, false);
        }
        System.out.println(summary());
        write();
    }

    // Interaction with cutting-in vehicles

    /**
     * Counts a created cutting-in vehicle.
     */
    void cutterCreated()
    {
        this.cutters++;
    }

    /**
     * Counts an aborted cut-in attempt (the target, or the gap, was gone at the end of the indicator phase).
     * @param cutter cutting-in vehicle
     * @param target target
     */
    void attemptAborted(final LaneBasedGtu cutter, final LaneBasedGtu target)
    {
        this.abortedAttempts++;
    }

    /**
     * Returns whether the front of the cutting-in vehicle is in the zone where cut-ins may start.
     * @param cutter cutting-in vehicle
     * @return whether the front of the cutting-in vehicle is in the zone where cut-ins may start
     */
    boolean isInZone(final LaneBasedGtu cutter)
    {
        double x = longitudinal(cutter, cutter.getFront());
        return x >= this.settings.zoneStart() && x <= this.settings.zoneEnd();
    }

    /**
     * Returns the minimum closing speed of the target to the cutting-in vehicle.
     * @return minimum closing speed of the target to the cutting-in vehicle [m/s]
     */
    double getMinClosingSpeed()
    {
        return this.settings.minClosingSpeed();
    }

    /**
     * Returns whether the GTU is an acceptable target: a DCAS vehicle with DCAS on, or a human driver (cars without DCAS),
     * depending on the settings, that is not already a target, and did not collide.
     * @param gtu GTU
     * @return whether the GTU is an acceptable target
     */
    boolean isEligibleTarget(final LaneBasedGtu gtu)
    {
        if (gtu == null || gtu.isDestroyed() || this.collided.contains(gtu.getId()) || this.running.containsKey(gtu.getId()))
        {
            return false;
        }
        if (gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
        {
            return this.settings.dcasTargets() && DcasState.ON.equals(planner.getState());
        }
        return this.settings.humanTargets() && gtu.getType().equals(this.humanType);
    }

    /**
     * Starts a cut-in event, at the start of the lane change of the cutting-in vehicle.
     * @param cutter cutting-in vehicle
     * @param target target
     * @param direction direction of the cut-in
     * @param maneuver maneuver of the cutting-in vehicle
     * @param targetLane target lane
     */
    void startEvent(final LaneBasedGtu cutter, final LaneBasedGtu target, final LateralDirectionality direction,
            final Maneuver maneuver, final Lane targetLane)
    {
        CutInEvent event = new CutInEvent(this.events.size() + 1, cutter, target, direction, maneuver, targetLane);
        this.events.add(event);
        this.running.put(target.getId(), event);
        System.out.println(event.startText());
    }

    // Collisions

    /**
     * Handles a collision event of a {@code CollisionDetector}: a GTU collided into its leader.
     * @param collisionEvent collision event, with as content the GTU and the object it collided into
     */
    public void notifyCollision(final Event collisionEvent)
    {
        Object[] payload = (Object[]) collisionEvent.getContent();
        LaneBasedGtu gtu = (LaneBasedGtu) payload[0];
        if (payload[1] instanceof LaneBasedGtu leader)
        {
            collision(gtu, leader);
        }
        else if (!this.collided.contains(gtu.getId()))
        {
            this.otherCollisions++;
            this.collisions.append(String.join(",", num(now(), 2, ""), "object", "", gtu.getId(), gtu.getType().getId(),
                    String.valueOf(payload[1]), "", num(longitudinal(gtu, gtu.getFront()), 1, ""), "")).append('\n');
            freeze(gtu);
        }
    }

    /**
     * Handles a collision of a GTU into a leading GTU.
     * @param gtu GTU that collided
     * @param leader GTU that it collided into
     */
    private void collision(final LaneBasedGtu gtu, final LaneBasedGtu leader)
    {
        if (this.collided.contains(gtu.getId()) && this.collided.contains(leader.getId()))
        {
            return; // already handled
        }
        CutInEvent event = this.running.get(gtu.getId());
        if (event != null && event.cutter.equals(leader))
        {
            event.collide(now());
            return;
        }
        // any other collision: involving the vehicles of a running cut-in (secondary), into the vehicles that collided in a
        // cut-in (into crash), or unrelated to cut-ins (other)
        this.otherCollisions++;
        CutInEvent related = null;
        String kind = "other";
        for (CutInEvent running : this.running.values())
        {
            if (running.involves(gtu) || running.involves(leader))
            {
                related = running;
                kind = "secondary";
                running.secondaryCollisions++;
            }
        }
        if (related == null && this.crashes.containsKey(leader.getId()))
        {
            related = this.crashes.get(leader.getId());
            kind = "into crash";
        }
        recordCollision(kind, related, gtu, leader);
        System.out.println(String.format(Locale.ROOT, "%7.1f s  COLLISION: %s (%s) into %s (%s) at %.1f km/h%s", now(),
                gtu.getId(), gtu.getType().getId(), leader.getId(), leader.getType().getId(),
                (gtu.getSpeed().si - leader.getSpeed().si) * 3.6,
                related == null ? "" : String.format(" (%s, cut-in #%d)", kind, related.id)));
        freeze(gtu);
        freeze(leader);
    }

    /**
     * Records a collision.
     * @param kind kind of collision
     * @param event related cut-in event, may be {@code null}
     * @param gtu GTU that collided
     * @param leader GTU that it collided into
     */
    private void recordCollision(final String kind, final CutInEvent event, final LaneBasedGtu gtu, final LaneBasedGtu leader)
    {
        this.collisions.append(String.join(",", num(now(), 2, ""), kind, event == null ? "" : Integer.toString(event.id),
                gtu.getId(), gtu.getType().getId(), leader.getId(), leader.getType().getId(),
                num(longitudinal(gtu, gtu.getFront()), 1, ""), num((gtu.getSpeed().si - leader.getSpeed().si) * 3.6, 1, "")))
                .append('\n');
    }

    /**
     * Stops a GTU that collided, and removes it after the clearance time.
     * @param gtu GTU
     */
    private void freeze(final LaneBasedGtu gtu)
    {
        if (this.collided.add(gtu.getId()))
        {
            gtu.stop();
            this.simulator.scheduleEventRel(Duration.ofSI(this.settings.clearTime()), () ->
            {
                if (!gtu.isDestroyed())
                {
                    gtu.destroy();
                }
            });
        }
    }

    // Information for the colorer

    /**
     * Returns whether the GTU collided (and stands still until it is removed).
     * @param gtu GTU
     * @return whether the GTU collided
     */
    public boolean isCollided(final Gtu gtu)
    {
        return this.collided.contains(gtu.getId());
    }

    /**
     * Returns whether the GTU is the target of a running cut-in.
     * @param gtu GTU
     * @return whether the GTU is the target of a running cut-in
     */
    public boolean isTarget(final Gtu gtu)
    {
        return this.running.containsKey(gtu.getId());
    }

    // Sampling and output

    /**
     * Samples all running events, and schedules the next sample.
     */
    private void sample()
    {
        double t = now();
        for (CutInEvent event : new ArrayList<>(this.running.values()))
        {
            event.sample(t);
        }
        this.simulator.scheduleEventRel(Duration.ofSI(DT), this::sample);
    }

    /**
     * Returns the summary of all events.
     * @return summary of all events
     */
    private String summary()
    {
        StringBuilder table = new StringBuilder();
        table.append(String.format(Locale.ROOT, "%n=== %s, t = %.1f s ===%n", this.settings.title(), now()));
        String format = "%4s %7s %6s %5s %-8s %-5s %3s %3s %6s %6s %5s %5s %6s %5s %6s %6s %6s %6s %8s  %s%n";
        table.append(String.format(Locale.ROOT, format, "#", "t_s", "x_m", "side", "target", "type", "ind", "brk", "vT_kmh",
                "gap_m", "THW_s", "TTC_s", "dv_kmh", "aReq", "minTTC", "maxDec", "TOC_s", "HIGH_s", "takeov_s", "outcome"));
        for (CutInEvent event : this.events)
        {
            table.append(String.format(Locale.ROOT, format, event.id, num(event.tStart, 1, ""), num(event.xStart, 0, ""),
                    event.direction.isLeft() ? "left" : "right", event.target.getId(), event.targetType,
                    event.maneuver.indicates() ? "yes" : "no", event.maneuver.brakes() ? "yes" : "no",
                    num(event.vTargetStart * 3.6, 0, "-"), num(event.gapEntry, 1, "-"), num(event.thwEntry, 2, "-"),
                    num(event.ttcEntry, 1, "-"),
                    num(event.dvEntry * 3.6, 1, "-"), num(event.requiredDecelerationEntry, 1, "-"), num(event.minTtc, 2, "-"),
                    num(event.maxDeceleration, 1, "-") + (event.maxDeceleration > CAR_DECELERATION_LIMIT ? "!" : ""),
                    num(event.tToc - event.tEntry, 1, "-"), num(event.tTocHigh - event.tEntry, 1, "-"),
                    num(event.tTakeover - event.tToc, 1, "-"), event.outcomeText()));
        }
        table.append("ind/brk: cutting-in driver indicates / brakes after entering; vT: target speed at the start of the lane "
                + "change; gap/THW/TTC/dv/aReq: when the cutting-in "
                + "vehicle entered the target lane (aReq: deceleration needed if it keeps its speed); minTTC: while the "
                + "cutting-in vehicle is in the path of the target; maxDec: of the target; TOC/HIGH: after entering; takeov: "
                + "after the TOC request\n");
        table.append(classSummary("DCAS targets", (event) -> event.dcas));
        table.append(classSummary("Human targets", (event) -> !event.dcas));
        long cutIns = this.events.size();
        table.append(String.format(Locale.ROOT, "Cutting-in vehicles: %d entered, %d cut in, %d attempts aborted. ", this.cutters,
                cutIns, this.abortedAttempts));
        table.append(String.format(Locale.ROOT, "Other collisions in traffic: %d.%n", this.otherCollisions));
        if (this.events.stream().anyMatch((event) -> event.maxDeceleration > CAR_DECELERATION_LIMIT))
        {
            table.append(String.format(Locale.ROOT, "!: deceleration beyond what a car can do (%.0f m/s2). OTS 1.8.1 does not bound"
                    + " the deceleration of human drivers (LMRS); DCAS vehicles are bounded.%n", CAR_DECELERATION_LIMIT));
        }
        return table.toString();
    }

    /**
     * Returns a summary line for a class of targets, or an empty string if there are no events of the class.
     * @param name name of the class
     * @param filter filter of events in the class
     * @return summary line for a class of targets
     */
    private String classSummary(final String name, final java.util.function.Predicate<CutInEvent> filter)
    {
        List<CutInEvent> classEvents = this.events.stream().filter(filter).toList();
        if (classEvents.isEmpty())
        {
            return "";
        }
        long n = classEvents.size();
        long collision = classEvents.stream().filter((e) -> e.outcome.equals(Outcome.COLLISION)).count();
        long critical = classEvents.stream().filter((e) -> e.severity().equals("critical")).count();
        long conflict = classEvents.stream().filter((e) -> e.severity().equals("conflict")).count();
        StringBuilder line = new StringBuilder(String.format(Locale.ROOT,
                "%s: %d cut-ins, %d collisions, %d critical (min TTC < %.1f s), %d conflicts (min TTC < %.1f s)", name, n,
                collision, critical, TTC_CRITICAL, conflict, TTC_CONFLICT));
        long toc = classEvents.stream().filter((e) -> !Double.isNaN(e.tToc)).count();
        if (classEvents.stream().anyMatch((e) -> e.dcas))
        {
            long high = classEvents.stream().filter((e) -> !Double.isNaN(e.tTocHigh)).count();
            long takeover = classEvents.stream().filter((e) -> !Double.isNaN(e.tTakeover)).count();
            long mrm = classEvents.stream().filter((e) -> !Double.isNaN(e.tMrm)).count();
            line.append(String.format(Locale.ROOT, "; TOC request in %d (%.0f%%), escalated to HIGH in %d, takeover in %d, MRM in %d",
                    toc, 100.0 * toc / n, high, takeover, mrm));
        }
        return line.append('\n').toString();
    }

    /**
     * Writes the output files.
     */
    private void write()
    {
        StringBuilder eventRows = new StringBuilder(EVENTS_HEADER);
        for (CutInEvent event : this.events)
        {
            if (!event.outcome.equals(Outcome.RUNNING))
            {
                eventRows.append(event.csvRow()).append('\n');
            }
        }
        try
        {
            Files.createDirectories(this.outputDirectory);
            Files.writeString(this.outputDirectory.resolve("events.csv"), eventRows, StandardCharsets.UTF_8);
            Files.writeString(this.outputDirectory.resolve("timeseries.csv"), this.timeSeries, StandardCharsets.UTF_8);
            Files.writeString(this.outputDirectory.resolve("collisions.csv"), this.collisions, StandardCharsets.UTF_8);
        }
        catch (IOException ex)
        {
            System.out.println("Could not write results to " + this.outputDirectory.toAbsolutePath() + ": " + ex.getMessage());
        }
        if (this.reported)
        {
            System.out.println("Results written to " + this.outputDirectory.toAbsolutePath());
        }
    }

    /**
     * Returns the current simulation time.
     * @return current simulation time [s]
     */
    private double now()
    {
        return this.simulator.getSimulatorTime().si;
    }

    /**
     * Returns the x-coordinate of a relative position of a GTU, which is the longitudinal position on a road along the x-axis.
     * @param gtu GTU
     * @param position relative position
     * @return x-coordinate of the relative position of the GTU
     */
    private static double longitudinal(final LaneBasedGtu gtu, final RelativePosition position)
    {
        return gtu.getLocation().x + position.dx().si * Math.cos(gtu.getLocation().dirZ);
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
     * Settings of the monitor.
     * @param title title, printed above the summary
     * @param dcasTargets whether DCAS vehicles with DCAS on can be a target
     * @param humanTargets whether human drivers (cars without DCAS) can be a target
     * @param zoneStart start of the zone in which cut-ins may start (front of the cutting-in vehicle) [m]
     * @param zoneEnd end of the zone in which cut-ins may start (front of the cutting-in vehicle) [m]
     * @param minClosingSpeed minimum speed difference of the target to the cutting-in vehicle [m/s]
     * @param observeTime duration of the observation of a cut-in event [s]
     * @param clearTime time after which vehicles that collided are removed [s]
     */
    public record Settings(String title, boolean dcasTargets, boolean humanTargets, double zoneStart, double zoneEnd,
            double minClosingSpeed, double observeTime, double clearTime)
    {
    }

    /**
     * Outcome of a cut-in event.
     */
    public enum Outcome
    {
        /** Under observation. */
        RUNNING,

        /** Observed for the full observation time without collision between the target and the cutting-in vehicle. */
        OK,

        /** The target collided with the cutting-in vehicle. */
        COLLISION,

        /** The target or the cutting-in vehicle left the simulation before the end of the observation time. */
        ENDED,

        /** The simulation ended before the end of the observation time. */
        INCOMPLETE;
    }

    /**
     * Positions and kinematics of the target and the cutting-in vehicle at a moment.
     * @param gap gap between the rear of the cutting-in vehicle and the front of the target [m]
     * @param lateral lateral distance between the vehicles [m]
     * @param inPath whether the vehicles overlap laterally, i.e. the cutting-in vehicle is in the path of the target
     * @param longitudinalOverlap whether the vehicles overlap longitudinally
     * @param vTarget speed of the target [m/s]
     * @param vCutter speed of the cutting-in vehicle [m/s]
     * @param aTarget acceleration of the target [m/s2]
     * @param aCutter acceleration of the cutting-in vehicle [m/s2]
     */
    private record Snapshot(double gap, double lateral, boolean inPath, boolean longitudinalOverlap, double vTarget,
            double vCutter, double aTarget, double aCutter)
    {
        /**
         * Returns the time headway of the target.
         * @return time headway of the target [s], NaN if not applicable
         */
        double thw()
        {
            return this.gap > 0.0 && this.vTarget > 0.1 ? this.gap / this.vTarget : Double.NaN;
        }

        /**
         * Returns the time-to-collision of the target.
         * @return time-to-collision of the target [s], NaN if not closing in
         */
        double ttc()
        {
            return this.gap > 0.0 && this.vTarget > this.vCutter ? this.gap / (this.vTarget - this.vCutter) : Double.NaN;
        }
    }

    /**
     * Cut-in event.
     */
    public final class CutInEvent
    {

        /** Event number. */
        private final int id;

        /** Cutting-in vehicle. */
        private final LaneBasedGtu cutter;

        /** Target. */
        private final LaneBasedGtu target;

        /** GTU type id of the target. */
        private final String targetType;

        /** Whether the target is a DCAS vehicle. */
        private final boolean dcas;

        /** DCAS state of the target at the start, or MANUAL for a human driver. */
        private final String targetState;

        /** Direction of the cut-in. */
        private final LateralDirectionality direction;

        /** Maneuver of the cutting-in vehicle. */
        private final Maneuver maneuver;

        /** Target lane. */
        private final Lane targetLane;

        /** Start time [s]. */
        private final double tStart;

        /** Position of the front of the target at the start [m]. */
        private final double xStart;

        /** Speed of the target at the start [m/s]. */
        private final double vTargetStart;

        /** Speed of the cutting-in vehicle at the start [m/s]. */
        private final double vCutterStart;

        /** Gap at the start [m]. */
        private final double gapStart;

        /** Time headway at the start [s]. */
        private final double thwStart;

        /** Time-to-collision at the start [s]. */
        private final double ttcStart;

        /** Time the cutting-in vehicle entered the target lane [s]. */
        private double tEntry = Double.NaN;

        /** Gap when the cutting-in vehicle entered the target lane [m]. */
        private double gapEntry = Double.NaN;

        /** Time headway when the cutting-in vehicle entered the target lane [s]. */
        private double thwEntry = Double.NaN;

        /** Time-to-collision when the cutting-in vehicle entered the target lane [s]. */
        private double ttcEntry = Double.NaN;

        /** Speed difference (target - cutting-in vehicle) when the cutting-in vehicle entered the target lane [m/s]. */
        private double dvEntry = Double.NaN;

        /** Deceleration needed to avoid a collision if the cutting-in vehicle keeps its speed, at entering [m/s2]. */
        private double requiredDecelerationEntry = Double.NaN;

        /** Time the cutting-in vehicle came in the path of the target (lateral overlap) [s]. */
        private double tInPath = Double.NaN;

        /** Time of brake onset of the target [s]. */
        private double tBrake = Double.NaN;

        /** Maximum deceleration of the target [m/s2]. */
        private double maxDeceleration = 0.0;

        /** Minimum gap while in path [m]. */
        private double minGap = Double.NaN;

        /** Minimum time headway while in path [s]. */
        private double minThw = Double.NaN;

        /** Minimum time-to-collision while in path [s]. */
        private double minTtc = Double.NaN;

        /** Time of the first TOC request [s]. */
        private double tToc = Double.NaN;

        /** Time of the first high level TOC request [s]. */
        private double tTocHigh = Double.NaN;

        /** Time the driver took over after a TOC request [s]. */
        private double tTakeover = Double.NaN;

        /** Time of the first MRM [s]. */
        private double tMrm = Double.NaN;

        /** Whether the target changed lane. */
        private boolean targetChangedLane = false;

        /** Number of collisions of the target or the cutting-in vehicle with other vehicles. */
        private int secondaryCollisions = 0;

        /** Outcome. */
        private Outcome outcome = Outcome.RUNNING;

        /** End time [s]. */
        private double tEnd = Double.NaN;

        /** Impact speed, i.e. speed difference at the collision [m/s]. */
        private double impactSpeed = Double.NaN;

        /** Listener for entering the target lane. Kept as field as the GTU may keep a weak reference only. */
        private final EventListener entryListener = (laneChangeEvent) -> entered();

        /**
         * Constructor.
         * @param id event number
         * @param cutter cutting-in vehicle
         * @param target target
         * @param direction direction of the cut-in
         * @param maneuver maneuver of the cutting-in vehicle
         * @param targetLane target lane
         */
        private CutInEvent(final int id, final LaneBasedGtu cutter, final LaneBasedGtu target,
                final LateralDirectionality direction, final Maneuver maneuver, final Lane targetLane)
        {
            this.id = id;
            this.cutter = cutter;
            this.target = target;
            this.targetType = target.getType().getId();
            this.direction = direction;
            this.maneuver = maneuver;
            this.targetLane = targetLane;
            if (target.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
            {
                this.dcas = true;
                this.targetState = planner.getState().name();
            }
            else
            {
                this.dcas = false;
                this.targetState = "MANUAL";
            }
            this.tStart = now();
            this.xStart = longitudinal(target, target.getFront());
            Snapshot snapshot = snapshot();
            this.vTargetStart = snapshot.vTarget();
            this.vCutterStart = snapshot.vCutter();
            this.gapStart = snapshot.gap();
            this.thwStart = snapshot.thw();
            this.ttcStart = snapshot.ttc();
            cutter.addListener(this.entryListener, LaneBasedGtu.LANE_CHANGE_EVENT);
        }

        /**
         * Returns whether the GTU is the target or the cutting-in vehicle of this event.
         * @param gtu GTU
         * @return whether the GTU is the target or the cutting-in vehicle of this event
         */
        private boolean involves(final LaneBasedGtu gtu)
        {
            return gtu.equals(this.target) || gtu.equals(this.cutter);
        }

        /**
         * Returns the current positions and kinematics.
         * @return current positions and kinematics
         */
        private Snapshot snapshot()
        {
            double targetFront = longitudinal(this.target, this.target.getFront());
            double targetRear = longitudinal(this.target, this.target.getRear());
            double cutterFront = longitudinal(this.cutter, this.cutter.getFront());
            double cutterRear = longitudinal(this.cutter, this.cutter.getRear());
            double lateral = Math.abs(this.cutter.getLocation().y - this.target.getLocation().y);
            boolean inPath = lateral < 0.5 * (this.cutter.getWidth().si + this.target.getWidth().si);
            boolean longitudinalOverlap = targetFront > cutterRear && cutterFront > targetRear;
            return new Snapshot(cutterRear - targetFront, lateral, inPath, longitudinalOverlap, this.target.getSpeed().si,
                    this.cutter.getSpeed().si, this.target.getAcceleration().si, this.cutter.getAcceleration().si);
        }

        /**
         * Registers that the cutting-in vehicle entered the target lane.
         */
        private void entered()
        {
            if (!Double.isNaN(this.tEntry) || !this.outcome.equals(Outcome.RUNNING) || this.target.isDestroyed())
            {
                return;
            }
            Snapshot snapshot = snapshot();
            this.tEntry = now();
            this.gapEntry = snapshot.gap();
            this.thwEntry = snapshot.thw();
            this.ttcEntry = snapshot.ttc();
            this.dvEntry = snapshot.vTarget() - snapshot.vCutter();
            this.requiredDecelerationEntry =
                    this.dvEntry > 0.0 && snapshot.gap() > 0.0 ? this.dvEntry * this.dvEntry / (2.0 * snapshot.gap()) : 0.0;
        }

        /**
         * Samples the event.
         * @param t time [s]
         */
        private void sample(final double t)
        {
            if (!this.outcome.equals(Outcome.RUNNING))
            {
                return;
            }
            if (this.cutter.isDestroyed() || this.target.isDestroyed())
            {
                end(t, Outcome.ENDED, true);
                return;
            }
            Snapshot snapshot = snapshot();
            if (snapshot.inPath())
            {
                if (snapshot.longitudinalOverlap())
                {
                    collide(t);
                    return;
                }
                if (Double.isNaN(this.tInPath))
                {
                    this.tInPath = t;
                }
                if (snapshot.gap() > 0.0)
                {
                    this.minGap = min(this.minGap, snapshot.gap());
                    this.minThw = min(this.minThw, snapshot.thw());
                    this.minTtc = min(this.minTtc, snapshot.ttc());
                }
            }
            if (Double.isNaN(this.tBrake) && snapshot.aTarget() <= -BRAKE_DECELERATION)
            {
                this.tBrake = t;
            }
            this.maxDeceleration = Math.max(this.maxDeceleration, -snapshot.aTarget());
            if (this.target.getLane() != null && !this.target.getLane().equals(this.targetLane))
            {
                this.targetChangedLane = true;
            }

            String state = "MANUAL";
            String toc = "";
            if (this.target.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
            {
                DcasState dcasState = planner.getState();
                TocRequestLevel level = planner.getTransitionOfControlRequest(CutInMonitor.this.simulator.getSimulatorTime());
                state = dcasState.name();
                toc = level.name();
                if (Double.isNaN(this.tToc) && (DcasState.TOC.equals(dcasState) || !TocRequestLevel.OFF.equals(level)))
                {
                    this.tToc = t;
                }
                if (Double.isNaN(this.tTocHigh) && TocRequestLevel.HIGH.equals(level))
                {
                    this.tTocHigh = t;
                }
                if (Double.isNaN(this.tMrm) && DcasState.MRM.equals(dcasState))
                {
                    this.tMrm = t;
                }
                if (Double.isNaN(this.tTakeover) && !Double.isNaN(this.tToc) && DcasState.OFF.equals(dcasState))
                {
                    this.tTakeover = t;
                }
            }

            CutInMonitor.this.timeSeries.append(String.join(",", num(t, 2, ""), Integer.toString(this.id),
                    num(snapshot.gap(), 2, ""), num(snapshot.thw(), 3, ""), num(snapshot.ttc(), 3, ""),
                    num(snapshot.vTarget() * 3.6, 2, ""), num(snapshot.vCutter() * 3.6, 2, ""), num(snapshot.aTarget(), 3, ""),
                    num(snapshot.aCutter(), 3, ""), num(snapshot.lateral(), 2, ""),
                    this.targetLane.equals(this.cutter.getLane()) ? "1" : "0", snapshot.inPath() ? "1" : "0", state, toc))
                    .append('\n');

            if (t - this.tStart >= CutInMonitor.this.settings.observeTime() - 1e-9)
            {
                end(t, Outcome.OK, true);
            }
        }

        /**
         * Registers a collision of the target with the cutting-in vehicle, and stops both.
         * @param t time [s]
         */
        private void collide(final double t)
        {
            if (!this.outcome.equals(Outcome.RUNNING))
            {
                return;
            }
            this.impactSpeed = this.target.getSpeed().si - this.cutter.getSpeed().si;
            this.minGap = 0.0;
            CutInMonitor.this.recordCollision("cut-in", this, this.target, this.cutter);
            CutInMonitor.this.crashes.put(this.target.getId(), this);
            CutInMonitor.this.crashes.put(this.cutter.getId(), this);
            System.out.println(String.format(Locale.ROOT, "%7.1f s  COLLISION: cut-in #%d, %s (%s) into %s at %.1f km/h", t,
                    this.id, this.target.getId(), this.targetType, this.cutter.getId(), this.impactSpeed * 3.6));
            freeze(this.target);
            freeze(this.cutter);
            end(t, Outcome.COLLISION, true);
        }

        /**
         * Ends the event.
         * @param t time [s]
         * @param result outcome
         * @param print whether to print the result and write the output
         */
        private void end(final double t, final Outcome result, final boolean print)
        {
            this.outcome = result;
            this.tEnd = t;
            CutInMonitor.this.running.remove(this.target.getId());
            if (print)
            {
                System.out.println(endText());
                write();
            }
        }

        /**
         * Returns the severity: collision, critical (min TTC below 1.5s), conflict (min TTC below 3s), or mild.
         * @return severity
         */
        private String severity()
        {
            if (this.outcome.equals(Outcome.COLLISION))
            {
                return "collision";
            }
            if (this.minTtc < TTC_CRITICAL)
            {
                return "critical";
            }
            return this.minTtc < TTC_CONFLICT ? "conflict" : "mild";
        }

        /**
         * Returns the outcome as text.
         * @return outcome as text
         */
        private String outcomeText()
        {
            return switch (this.outcome)
            {
                case COLLISION -> String.format(Locale.ROOT, "COLLISION at %.1f km/h", this.impactSpeed * 3.6);
                case ENDED -> severity() + " (vehicle left before end of observation)";
                case INCOMPLETE -> severity() + " (simulation ended during observation)";
                default -> severity();
            };
        }

        /**
         * Returns the text printed at the start.
         * @return text printed at the start
         */
        private String startText()
        {
            String signal = this.maneuver.indicates()
                    ? String.format(Locale.ROOT, "indicator %.1f s", this.maneuver.indicatorTime()) : "no indicator";
            String brake = this.maneuver.brakes() ? String.format(Locale.ROOT, ", then brakes %.1f m/s2 for %.1f s",
                    this.maneuver.brakeDeceleration(), this.maneuver.brakeDuration()) : "";
            return String.format(Locale.ROOT,
                    "%7.1f s  cut-in #%d: %s cuts in %s in front of %s (%s, %s) at %.0f m, now gap %.1f m, THW %.2f s, "
                            + "TTC %s s, %.0f -> %.0f km/h; %s, lane change %.1f s%s",
                    this.tStart, this.id, this.cutter.getId(), this.direction.isLeft() ? "left" : "right", this.target.getId(),
                    this.targetType, this.targetState, this.xStart, this.gapStart, this.thwStart, num(this.ttcStart, 1, "-"),
                    this.vTargetStart * 3.6, this.vCutterStart * 3.6, signal, this.maneuver.laneChangeDuration(), brake);
        }

        /**
         * Returns the text printed at the end.
         * @return text printed at the end
         */
        private String endText()
        {
            StringBuilder text = new StringBuilder(String.format(Locale.ROOT,
                    "%7.1f s  cut-in #%d %s: entered at gap %s m, THW %s s, TTC %s s; min TTC %s s, min gap %s m, "
                            + "max deceleration %.1f m/s2",
                    this.tEnd, this.id, outcomeText(), num(this.gapEntry, 1, "-"), num(this.thwEntry, 2, "-"),
                    num(this.ttcEntry, 1, "-"), num(this.minTtc, 2, "-"), num(this.minGap, 1, "-"), this.maxDeceleration));
            if (this.dcas)
            {
                if (Double.isNaN(this.tToc))
                {
                    text.append(", no TOC request");
                }
                else
                {
                    text.append(String.format(Locale.ROOT, ", TOC request at %s s", signedNum(this.tToc - this.tEntry)));
                    if (!Double.isNaN(this.tTocHigh))
                    {
                        text.append(String.format(Locale.ROOT, " (HIGH at %s s)", signedNum(this.tTocHigh - this.tEntry)));
                    }
                    if (!Double.isNaN(this.tTakeover))
                    {
                        text.append(String.format(Locale.ROOT, ", driver took over %.1f s later", this.tTakeover - this.tToc));
                    }
                }
                if (!Double.isNaN(this.tMrm))
                {
                    text.append(", MRM");
                }
            }
            if (this.targetChangedLane)
            {
                text.append(", target changed lane");
            }
            if (this.secondaryCollisions > 0)
            {
                text.append(", ").append(this.secondaryCollisions).append(" secondary collision(s)");
            }
            return text.toString();
        }

        /**
         * Returns the output row.
         * @return output row
         */
        private String csvRow()
        {
            return String.join(",", Integer.toString(this.id), num(this.tStart, 2, ""), num(this.xStart, 1, ""),
                    this.direction.isLeft() ? "LEFT" : "RIGHT", this.cutter.getId(), this.target.getId(), this.targetType,
                    this.targetState, num(this.maneuver.timeHeadway(), 2, ""), num(this.maneuver.indicatorTime(), 2, ""),
                    num(this.maneuver.laneChangeDuration(), 2, ""), num(this.maneuver.brakeDeceleration(), 2, ""),
                    num(this.maneuver.brakeDuration(), 2, ""), num(this.vTargetStart * 3.6, 1, ""),
                    num(this.vCutterStart * 3.6, 1, ""), num((this.vTargetStart - this.vCutterStart) * 3.6, 1, ""),
                    num(this.gapStart, 2, ""), num(this.thwStart, 3, ""), num(this.ttcStart, 3, ""), num(this.tEntry, 2, ""),
                    num(this.gapEntry, 2, ""), num(this.thwEntry, 3, ""), num(this.ttcEntry, 3, ""),
                    num(this.dvEntry * 3.6, 1, ""), num(this.requiredDecelerationEntry, 3, ""), num(this.tInPath, 2, ""), num(this.tBrake - this.tEntry, 2, ""),
                    num(this.maxDeceleration, 3, ""), Boolean.toString(this.maxDeceleration > CAR_DECELERATION_LIMIT),
                    num(this.minGap, 2, ""), num(this.minThw, 3, ""), num(this.minTtc, 3, ""),
                    num(this.tToc - this.tEntry, 2, ""), num(this.tTocHigh - this.tEntry, 2, ""),
                    num(this.tTakeover - this.tToc, 2, ""), num(this.tMrm - this.tEntry, 2, ""),
                    Boolean.toString(this.targetChangedLane), Integer.toString(this.secondaryCollisions), this.outcome.name(),
                    severity(), num(this.impactSpeed * 3.6, 1, ""), num(this.tEnd, 2, ""));
        }

    }

    /**
     * Returns the minimum of a running minimum and a value, ignoring NaN.
     * @param minimum running minimum, NaN if none yet
     * @param value value, may be NaN
     * @return minimum of a running minimum and a value
     */
    private static double min(final double minimum, final double value)
    {
        if (Double.isNaN(value))
        {
            return minimum;
        }
        return Double.isNaN(minimum) ? value : Math.min(minimum, value);
    }

    /**
     * Formats a time relative to entering the target lane with sign.
     * @param value value [s]
     * @return formatted value with sign, e.g. +0.4 or -0.2
     */
    private static String signedNum(final double value)
    {
        return Double.isFinite(value) ? String.format(Locale.ROOT, "%+.1f", value) : "-";
    }

}
