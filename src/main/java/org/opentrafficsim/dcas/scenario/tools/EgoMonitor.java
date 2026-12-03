package org.opentrafficsim.dcas.scenario.tools;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Length;
import org.opentrafficsim.base.logger.Logger;
import org.opentrafficsim.core.dsol.OtsSimulatorInterface;
import org.opentrafficsim.core.gtu.Gtu;
import org.opentrafficsim.dcas.tactical.Dcas.TocRequestLevel;
import org.opentrafficsim.dcas.tactical.DcasTacticalPlanner;
import org.opentrafficsim.dcas.tactical.DcasUserInterface.DcasState;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.network.Lane;

/**
 * Monitors the ego vehicles of a test bench scenario. Every 0.1s each ego vehicle is sampled relative to its object (e.g. a
 * static object in its lane). Key events are detected: the object coming within detection range (DCAS sensor range, or the
 * look-ahead of a human driver), brake onset, Transition Of Control (TOC) request and escalation, driver takeover, and either a
 * stop or a collision. On a collision the ego vehicle is frozen, so it does not drive through the object. When all ego vehicles
 * are done, or when the simulation ends, a summary is printed and {@code summary.csv} and {@code timeseries.csv} are written.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class EgoMonitor
{

    /** Sample interval [s]. */
    private static final double DT = 0.1;

    /** Deceleration from which the ego vehicle is considered to brake [m/s2]. */
    private static final double BRAKE_DECELERATION = 0.5;

    /** Speed below which the ego vehicle is considered to be at stand-still [m/s]. */
    private static final double STAND_STILL_SPEED = 0.1;

    /** Duration of stand-still after which the ego vehicle is considered stopped [s]. */
    private static final double STOP_DURATION = 2.0;

    /** Simulator. */
    private final OtsSimulatorInterface simulator;

    /** Title of the test, printed above the summary. */
    private final String title;

    /** Output directory. */
    private final Path outputDirectory;

    /** Ego vehicles, by GTU id. */
    private final Map<String, Ego> egos = new LinkedHashMap<>();

    /** Time series. */
    private final StringBuilder timeSeries =
            new StringBuilder("t_s,condition,x_m,v_kmh,a_mps2,gap_m,ttc_s,dcas_state,toc_request\n");

    /** Whether results have been reported. */
    private boolean reported = false;

    /**
     * Constructor.
     * @param simulator simulator
     * @param title title of the test, printed above the summary
     * @param outputDirectory output directory for summary.csv and timeseries.csv
     */
    public EgoMonitor(final OtsSimulatorInterface simulator, final String title, final Path outputDirectory)
    {
        this.simulator = simulator;
        this.title = title;
        this.outputDirectory = outputDirectory;
    }

    /**
     * Adds an ego vehicle to monitor.
     * @param gtu ego vehicle
     * @param lane lane of the ego vehicle and its object
     * @param attributes test condition attributes, written to the summary; should contain "condition" with a short label
     * @param detectionRange range within which the object can be detected (DCAS sensor range, or look-ahead of a human driver)
     * @return monitored ego vehicle, which should be given its object with {@link Ego#setObject} when it is placed
     */
    public Ego addEgo(final LaneBasedGtu gtu, final Lane lane, final Map<String, Object> attributes, final Length detectionRange)
    {
        Ego ego = new Ego(gtu, lane, attributes, detectionRange.si);
        this.egos.put(gtu.getId(), ego);
        return ego;
    }

    /**
     * Starts sampling.
     */
    public void start()
    {
        this.simulator.scheduleEventRel(Duration.ZERO, this::sample);
    }

    /**
     * Reports results if not reported yet. To be called when the simulation ends.
     */
    public void finish()
    {
        report();
    }

    /**
     * Returns whether the GTU is a monitored ego vehicle.
     * @param gtu GTU
     * @return whether the GTU is a monitored ego vehicle
     */
    public boolean isEgo(final Gtu gtu)
    {
        return this.egos.containsKey(gtu.getId());
    }

    /**
     * Returns whether the GTU is an ego vehicle that collided.
     * @param gtu GTU
     * @return whether the GTU is an ego vehicle that collided
     */
    public boolean isCollided(final Gtu gtu)
    {
        Ego ego = this.egos.get(gtu.getId());
        return ego != null && ego.outcome == Outcome.COLLISION;
    }

    /**
     * Samples all ego vehicles, and schedules the next sample unless all ego vehicles are done.
     */
    private void sample()
    {
        double t = this.simulator.getSimulatorTime().si;
        boolean allDone = true;
        for (Ego ego : this.egos.values())
        {
            ego.sample(t);
            allDone &= ego.isDone();
        }
        if (allDone)
        {
            report();
        }
        else
        {
            this.simulator.scheduleEventRel(Duration.ofSI(DT), this::sample);
        }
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

        StringBuilder table = new StringBuilder();
        table.append(String.format(Locale.ROOT, "%n=== %s, t = %.1f s ===%n", this.title, this.simulator.getSimulatorTime().si));
        table.append(String.format(Locale.ROOT, "%-10s %9s %9s %9s %9s %4s %9s %10s %9s %8s  %s%n", "condition", "detect@m",
                "brake@m", "latency_s", "TOC_s", "TOCs", "HIGH_s", "takeover_s", "maxDec", "minTTC", "outcome"));
        StringBuilder summary = new StringBuilder();
        boolean header = true;
        for (Ego ego : this.egos.values())
        {
            if (header)
            {
                ego.attributes.keySet().forEach((key) -> summary.append(key).append(','));
                summary.append("detection_range_m,t_object_s,gap_at_object_m,t_detect_s,gap_at_detect_m,v_at_detect_kmh,"
                        + "t_brake_s,gap_at_brake_m,brake_latency_s,t_toc_s,toc_after_detect_s,toc_episodes,t_toc_high_s,"
                        + "t_takeover_s,takeover_after_toc_s,max_decel_mps2,min_gap_m,min_ttc_s,outcome,t_end_s,"
                        + "impact_speed_kmh,final_gap_m\n");
                header = false;
            }
            double t0 = ego.reference();
            String tocs = ego.tocEpisodes > 0 ? Integer.toString(ego.tocEpisodes) : "-";
            table.append(String.format(Locale.ROOT, "%-10s %9s %9s %9s %9s %4s %9s %10s %9s %8s  %s%n", ego.condition,
                    num(ego.gapAtDetect, 1, "-"), num(ego.gapAtBrake, 1, "-"), num(ego.tBrake - t0, 1, "-"),
                    num(ego.tToc - t0, 1, "-"), tocs, num(ego.tTocHigh - t0, 1, "-"),
                    num(ego.tTakeover - ego.tTakeoverToc, 1, "-"), num(ego.maxDeceleration, 2, "-"), num(ego.minTtc, 2, "-"),
                    ego.outcomeText()));
            ego.attributes.values().forEach((value) -> summary.append(value).append(','));
            summary.append(String.join(",", num(ego.detectionRange, 1, ""), num(ego.tObject, 2, ""),
                    num(ego.gapAtObject, 2, ""), num(ego.tDetect, 2, ""), num(ego.gapAtDetect, 2, ""),
                    num(ego.vAtDetect * 3.6, 1, ""), num(ego.tBrake, 2, ""), num(ego.gapAtBrake, 2, ""),
                    num(ego.tBrake - t0, 2, ""), num(ego.tToc, 2, ""), num(ego.tToc - t0, 2, ""),
                    Integer.toString(ego.tocEpisodes), num(ego.tTocHigh, 2, ""), num(ego.tTakeover, 2, ""),
                    num(ego.tTakeover - ego.tTakeoverToc, 2, ""), num(ego.maxDeceleration, 3, ""),
                    num(ego.minGap, 2, ""), num(ego.minTtc, 3, ""), ego.outcome.name(), num(ego.tEnd, 2, ""),
                    num(ego.impactSpeed * 3.6, 1, ""), num(ego.finalGap, 2, ""))).append('\n');
        }
        table.append("detect/brake@m: gap to the object when it came within detection range / when the ego started braking"
                + " (deceleration >= 0.5 m/s2)\n");
        table.append("latency/TOC/HIGH: time after the object was detectable; TOCs: number of TOC request episodes; "
                + "takeover: time after the start of the TOC request that the driver responded to\n");

        try
        {
            Files.createDirectories(this.outputDirectory);
            Files.writeString(this.outputDirectory.resolve("summary.csv"), summary, StandardCharsets.UTF_8);
            Files.writeString(this.outputDirectory.resolve("timeseries.csv"), this.timeSeries, StandardCharsets.UTF_8);
            table.append("Results written to " + this.outputDirectory.toAbsolutePath() + "\n");
        }
        catch (IOException ex)
        {
            table.append("Could not write results to " + this.outputDirectory.toAbsolutePath() + ": " + ex.getMessage() + "\n");
        }
        System.out.println(table);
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
     * Outcome of a test condition.
     */
    public enum Outcome
    {
        /** Not done yet. */
        RUNNING,

        /** Ego vehicle stopped before the object. */
        STOPPED,

        /** Ego vehicle collided with the object. */
        COLLISION,

        /** Ego vehicle was removed from the simulation (e.g. due to an error). */
        REMOVED;
    }

    /**
     * Monitored ego vehicle.
     */
    public final class Ego
    {

        /** Ego vehicle. */
        private final LaneBasedGtu gtu;

        /** Lane of the ego vehicle and its object. */
        private final Lane lane;

        /** Test condition attributes. */
        private final Map<String, Object> attributes;

        /** Short label of the test condition. */
        private final String condition;

        /** Range within which the object can be detected [m]. */
        private final double detectionRange;

        /** Object. */
        private LaneBasedGtu object;

        /** Time the object was placed [s]. */
        private double tObject = Double.NaN;

        /** Gap when the object was placed [m]. */
        private double gapAtObject = Double.NaN;

        /** Time the object came within detection range [s]. */
        private double tDetect = Double.NaN;

        /** Gap when the object came within detection range [m]. */
        private double gapAtDetect = Double.NaN;

        /** Speed when the object came within detection range [m/s]. */
        private double vAtDetect = Double.NaN;

        /** Time of brake onset [s]. */
        private double tBrake = Double.NaN;

        /** Gap at brake onset [m]. */
        private double gapAtBrake = Double.NaN;

        /** Time of first TOC request [s]. */
        private double tToc = Double.NaN;

        /** Time of first high level TOC request [s]. */
        private double tTocHigh = Double.NaN;

        /** Time of driver takeover, i.e. DCAS switched off after a TOC request [s]. */
        private double tTakeover = Double.NaN;

        /** Number of TOC request episodes (a TOC request may last for only one DCAS step, and not lead to a takeover). */
        private int tocEpisodes = 0;

        /** Whether the last sample was in a TOC request episode. */
        private boolean inTocEpisode = false;

        /** Start time of the last TOC request episode [s]. */
        private double tTocEpisode = Double.NaN;

        /** Start time of the TOC request episode that preceded the takeover [s]. */
        private double tTakeoverToc = Double.NaN;

        /** Whether DCAS has been on. */
        private boolean dcasWasOn = false;

        /** Maximum deceleration while the object is present [m/s2]. */
        private double maxDeceleration = Double.NaN;

        /** Minimum gap [m]. */
        private double minGap = Double.NaN;

        /** Minimum time-to-collision [s]. */
        private double minTtc = Double.NaN;

        /** Outcome. */
        private volatile Outcome outcome = Outcome.RUNNING;

        /** Time of stop or collision [s]. */
        private double tEnd = Double.NaN;

        /** Impact speed [m/s]. */
        private double impactSpeed = Double.NaN;

        /** Gap when stopped [m]. */
        private double finalGap = Double.NaN;

        /** Time since which the ego vehicle stands still [s]. */
        private double standStillSince = Double.NaN;

        /** Time of previous sample [s]. */
        private double tPrevious = Double.NaN;

        /** Gap at previous sample [m]. */
        private double gapPrevious = Double.NaN;

        /** Speed at previous sample [m/s]. */
        private double vPrevious = Double.NaN;

        /**
         * Constructor.
         * @param gtu ego vehicle
         * @param lane lane of the ego vehicle and its object
         * @param attributes test condition attributes
         * @param detectionRange range within which the object can be detected [m]
         */
        private Ego(final LaneBasedGtu gtu, final Lane lane, final Map<String, Object> attributes, final double detectionRange)
        {
            this.gtu = gtu;
            this.lane = lane;
            this.attributes = attributes;
            this.condition = String.valueOf(attributes.getOrDefault("condition", gtu.getId()));
            this.detectionRange = detectionRange;
        }

        /**
         * Sets the object, at the moment it is placed.
         * @param object object
         */
        public void setObject(final LaneBasedGtu object)
        {
            this.object = object;
            this.tObject = this.gtu.getSimulator().getSimulatorTime().si;
            this.gapAtObject = gap(this.gtu.getPosition(this.lane, this.gtu.getFront()).si);
            Logger.ots().info(String.format(Locale.ROOT, "%s: object placed at %.1f m ahead (t = %.1f s, ego at %.1f km/h)",
                    this.condition, this.gapAtObject, this.tObject, this.gtu.getSpeed().si * 3.6));
        }

        /**
         * Returns the gap between the front of the ego vehicle and the rear of the object.
         * @param egoFront front position of the ego vehicle on the lane [m]
         * @return gap [m]
         */
        private double gap(final double egoFront)
        {
            return this.object.getPosition(this.lane, this.object.getRear()).si - egoFront;
        }

        /**
         * Returns the reference time from which latencies are measured: when the object was both present and within detection
         * range.
         * @return reference time [s]
         */
        private double reference()
        {
            return Double.isNaN(this.tDetect) ? this.tObject : Math.max(this.tObject, this.tDetect);
        }

        /**
         * Returns whether the ego vehicle is done (stopped, collided or removed).
         * @return whether the ego vehicle is done
         */
        public boolean isDone()
        {
            return this.outcome != Outcome.RUNNING;
        }

        /**
         * Returns a textual outcome.
         * @return textual outcome
         */
        private String outcomeText()
        {
            return switch (this.outcome)
            {
                case STOPPED -> String.format(Locale.ROOT, "stopped, %.1f m before object", this.finalGap);
                case COLLISION -> String.format(Locale.ROOT, "COLLISION at %.1f km/h", this.impactSpeed * 3.6);
                case REMOVED -> "REMOVED (error, see log)";
                default -> this.object == null ? "running (no object yet)" : "running";
            };
        }

        /**
         * Samples the ego vehicle.
         * @param t time [s]
         */
        private void sample(final double t)
        {
            if (isDone())
            {
                return;
            }
            if (this.gtu.isDestroyed())
            {
                this.outcome = Outcome.REMOVED;
                this.tEnd = t;
                return;
            }
            double v = this.gtu.getSpeed().si;
            double a = this.gtu.getAcceleration().si;
            double x = this.gtu.getPosition(this.lane, this.gtu.getFront()).si;

            // DCAS state
            String state = "MANUAL";
            String toc = "";
            if (this.gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
            {
                DcasState dcasState = planner.getState();
                TocRequestLevel level = planner.getTransitionOfControlRequest(this.gtu.getSimulator().getSimulatorTime());
                state = dcasState.name();
                toc = level.name();
                this.dcasWasOn |= !DcasState.OFF.equals(dcasState);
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
                if (DcasState.OFF.equals(dcasState) && this.dcasWasOn && !Double.isNaN(this.tToc)
                        && Double.isNaN(this.tTakeover))
                {
                    this.tTakeover = t;
                    this.tTakeoverToc = this.tTocEpisode;
                }
            }

            // relation to object
            double gap = Double.NaN;
            double ttc = Double.NaN;
            if (this.object != null)
            {
                gap = gap(x);
                ttc = v > STAND_STILL_SPEED && gap > 0.0 ? gap / v : Double.NaN;
                if (Double.isNaN(this.tDetect) && gap <= this.detectionRange)
                {
                    this.tDetect = t;
                    this.gapAtDetect = gap;
                    this.vAtDetect = v;
                }
                if (Double.isNaN(this.tBrake) && a <= -BRAKE_DECELERATION)
                {
                    this.tBrake = t;
                    this.gapAtBrake = gap;
                }
                this.maxDeceleration = Double.isNaN(this.maxDeceleration) ? Math.max(0.0, -a)
                        : Math.max(this.maxDeceleration, -a);
                if (gap > 0.0)
                {
                    this.minGap = Double.isNaN(this.minGap) ? gap : Math.min(this.minGap, gap);
                    if (!Double.isNaN(ttc))
                    {
                        this.minTtc = Double.isNaN(this.minTtc) ? ttc : Math.min(this.minTtc, ttc);
                    }
                }
                if (gap <= 0.0)
                {
                    // collision, interpolate the moment the gap became zero between the previous and this sample
                    double f = this.gapPrevious > 0.0 ? this.gapPrevious / (this.gapPrevious - gap) : 1.0;
                    this.impactSpeed = Double.isNaN(this.vPrevious) ? v : this.vPrevious + f * (v - this.vPrevious);
                    this.tEnd = Double.isNaN(this.tPrevious) ? t : this.tPrevious + f * (t - this.tPrevious);
                    this.minGap = 0.0;
                    this.outcome = Outcome.COLLISION;
                    this.gtu.stop();
                    Logger.ots().info(String.format(Locale.ROOT, "%s: COLLISION with the object at %.1f km/h (t = %.1f s)",
                            this.condition, this.impactSpeed * 3.6, this.tEnd));
                }
                else if (v < STAND_STILL_SPEED)
                {
                    if (Double.isNaN(this.standStillSince))
                    {
                        this.standStillSince = t;
                    }
                    if (t - this.standStillSince >= STOP_DURATION - 1e-9)
                    {
                        this.outcome = Outcome.STOPPED;
                        this.tEnd = this.standStillSince;
                        this.finalGap = gap;
                    }
                }
                else
                {
                    this.standStillSince = Double.NaN;
                }
            }

            EgoMonitor.this.timeSeries.append(String.join(",", num(t, 2, ""), this.condition, num(x, 2, ""), num(v * 3.6, 2, ""),
                    num(a, 3, ""), num(gap, 2, ""), num(ttc, 3, ""), state, toc)).append('\n');
            this.tPrevious = t;
            this.gapPrevious = gap;
            this.vPrevious = v;
        }

    }

}
