package org.opentrafficsim.dcas.scenario;

import java.nio.file.Path;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.function.Supplier;

import org.djunits.unit.DurationUnit;
import org.djunits.unit.FrequencyUnit;
import org.djunits.unit.SpeedUnit;
import org.djunits.value.vdouble.scalar.Acceleration;
import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Frequency;
import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.scalar.Speed;
import org.djunits.value.vdouble.vector.DurationVector;
import org.djunits.value.vdouble.vector.FrequencyVector;
import org.djutils.cli.CliUtil;
import org.djutils.exceptions.Throw;
import org.djutils.immutablecollections.ImmutableMap;
import org.opentrafficsim.core.definitions.Definitions;
import org.opentrafficsim.core.dsol.OtsSimulatorInterface;
import org.opentrafficsim.core.gtu.GtuCharacteristics;
import org.opentrafficsim.core.gtu.GtuErrorHandler;
import org.opentrafficsim.core.gtu.GtuType;
import org.opentrafficsim.core.idgenerator.IdSupplier;
import org.opentrafficsim.core.network.Node;
import org.opentrafficsim.core.network.route.Route;
import org.opentrafficsim.dcas.scenario.tools.CutOutMonitor;
import org.opentrafficsim.dcas.scenario.tools.CutOutPlanner;
import org.opentrafficsim.dcas.scenario.tools.ModelSetup;
import org.opentrafficsim.dcas.scenario.tools.PoissonHeadways;
import org.opentrafficsim.dcas.scenario.tools.ScenarioColorer;
import org.opentrafficsim.dcas.scenario.tools.ScenarioUtil;
import org.opentrafficsim.dcas.tactical.Dcas;
import org.opentrafficsim.road.gtu.LaneBookkeeping;
import org.opentrafficsim.road.gtu.VehicleModel;
import org.opentrafficsim.road.gtu.generator.CfBaRoomChecker;
import org.opentrafficsim.road.gtu.generator.GeneratorPositions;
import org.opentrafficsim.road.gtu.generator.LaneBasedGtuGenerator;
import org.opentrafficsim.road.gtu.generator.characteristics.LaneBasedGtuCharacteristics;
import org.opentrafficsim.road.gtu.generator.characteristics.LaneBasedGtuCharacteristicsGenerator;
import org.opentrafficsim.road.gtu.strategical.LaneBasedStrategicalRoutePlannerFactory;
import org.opentrafficsim.road.network.CrossSectionLink;
import org.opentrafficsim.road.network.Lane;
import org.opentrafficsim.road.network.LanePosition;
import org.opentrafficsim.road.network.RoadNetwork;
import org.opentrafficsim.road.network.factory.xml.parser.XmlParser;
import org.opentrafficsim.road.od.Categorization;
import org.opentrafficsim.road.od.Category;
import org.opentrafficsim.road.od.Interpolation;
import org.opentrafficsim.road.od.OdMatrix;
import org.opentrafficsim.swing.gui.OtsSimulationPanelDecorator;
import org.opentrafficsim.swing.script.AbstractSimulationScript;

import nl.tudelft.simulation.jstats.streams.MersenneTwister;
import nl.tudelft.simulation.jstats.streams.StreamInterface;
import picocli.CommandLine.Option;

/**
 * Cut-out scenario: mixed traffic of human drivers, DCAS vehicles and trucks on a 3-lane highway of 5 km, with cut-out
 * vehicles. A cut-out vehicle drives in its lane until, within a zone, it has an ego vehicle (DCAS vehicle with DCAS on, or a
 * human driver without DCAS) directly behind at a short time headway, free road ahead and an acceptable gap in an adjacent lane.
 * It then changes lane at the last moment, revealing a stopped vehicle (e.g. broken down, or the tail of a jam) in front of the
 * ego vehicle, at a random time-to-collision of the cut-out vehicle. The stopped vehicle is placed when the cut-out vehicle
 * leaves the lane (after about 70% of the lateral movement), at the position fixed at the start of the cut-out. As OTS has no
 * occlusion, a stopped vehicle that is already there would be perceived through the cut-out vehicle, by human drivers and by the
 * driver of a DCAS vehicle (whose lane change desire leads to lane change requests to DCAS).
 * <p>
 * Randomness: the traffic, the arrival of cut-out vehicles (Poisson), their lane and desired speed, the time-to-collision at which
 * they cut out, the duration of the lateral movement, the direction (if both adjacent lanes are acceptable), whether they use
 * the indicator, and which vehicle is the ego vehicle. All randomness depends on {@code --seed}. Criticality: the cut-out is
 * late, so the ego vehicle has to brake hard; whether DCAS (maximum deceleration 4 m/s2) can handle it alone, or needs the
 * driver to take over, follows from the time-to-collision at the reveal.
 * <p>
 * Every cut-out is printed when it starts and when the outcome for the ego vehicle is known (stopped, collision, evaded by
 * changing lane). All collisions are recorded; vehicles that collide are stopped, and removed after {@code --clearTime}, as is
 * the stopped vehicle after the outcome. A summary is printed at the end of the simulation (600s by default), and
 * {@code events.csv}, {@code collisions.csv} and {@code timeseries.csv} are written to {@code --outputDir}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class CutOut extends AbstractSimulationScript
{

    /** Simulation time if not specified on the command line. */
    private static final String DEFAULT_SIMULATION_TIME = "600s";

    /** Offset on the seed for the random stream of cut-out vehicles, so their draws do not change the draws of the traffic. */
    private static final long CUT_OUT_SEED_OFFSET = 4242L;

    /** Time before the cut-out vehicle would reach the stopped vehicle, at which it should be out of the lane [s]. */
    private static final double LEAVE_MARGIN = 0.5;

    /**
     * Fraction of the duration of the lateral movement after which a cut-out vehicle with EDGE lane bookkeeping leaves the lane
     * (OTS re-plans the lateral path every time step, which makes the lateral movement slower towards the end than half-way).
     */
    private static final double LEAVE_FRACTION = 0.7;

    /** Minimum duration of the lateral movement [s]. */
    private static final double MIN_LANE_CHANGE_DURATION = 1.0;

    /** Length of a cut-out vehicle (as the CAR template). */
    private static final Length LENGTH = Length.ofSI(4.19);

    /** Width of a cut-out vehicle (as the CAR template). */
    private static final Length WIDTH = Length.ofSI(1.7);

    /** Maximum speed of a cut-out vehicle. */
    private static final Speed MAX_SPEED = new Speed(180.0, SpeedUnit.KM_PER_HOUR);

    /** Maximum acceleration of a cut-out vehicle. */
    private static final Acceleration MAX_ACCELERATION = Acceleration.ofSI(3.0);

    /** Maximum deceleration of a cut-out vehicle. */
    private static final Acceleration MAX_DECELERATION = Acceleration.ofSI(-8.0);

    /** Distance over which a generated cut-out vehicle does not change lane. */
    private static final Length NO_LANE_CHANGE_DISTANCE = Length.ofSI(50.0);

    /** Demand. */
    @Option(names = "--demand", description = "Demand on all lanes together, excluding cut-out vehicles", defaultValue = "3600/h")
    private Frequency demand;

    /** Fraction of cars with DCAS. */
    @Option(names = "--fDcas", description = "Fraction of cars with DCAS: 0 <= fDcas <= 1", defaultValue = "0.5")
    private double fDcas;

    /** Truck fraction. */
    @Option(names = "--fTruck", description = "Truck fraction: 0 <= fTruck <= 1", defaultValue = "0.1")
    private double fTruck;

    /** Rate of cut-out vehicles. */
    @Option(names = "--cutOutRate", description = "Number of cut-out vehicles that enter per hour (Poisson arrivals)",
            defaultValue = "180/h")
    private Frequency cutOutRate;

    /** Time from which cut-out vehicles enter. */
    @Option(names = "--cutOutStart", description = "Time from which cut-out vehicles enter", defaultValue = "60s")
    private Duration cutOutStart;

    /** Lanes in which cut-out vehicles enter. */
    @Option(names = "--lanes", split = ",", description = "Lanes in which cut-out vehicles enter (and cut out from): LEFT, "
            + "MIDDLE and/or RIGHT", defaultValue = "LEFT,MIDDLE")
    private String[] lanes;

    /** Start of the zone where cut-outs may start. */
    @Option(names = "--zoneStart", description = "Start of the zone where cut-outs may start", defaultValue = "1500m")
    private Length zoneStart;

    /** End of the zone where cut-outs may start. */
    @Option(names = "--zoneEnd", description = "End of the zone where cut-outs may start", defaultValue = "4000m")
    private Length zoneEnd;

    /** Types of ego vehicles. */
    @Option(names = "--egos", split = ",", description = "Ego vehicles: DCAS (DCAS vehicle with DCAS on) and/or HUMAN (car "
            + "without DCAS, note that the LMRS of OTS 1.8.1 does not bound its deceleration)", defaultValue = "DCAS,HUMAN")
    private Ego[] egos;

    /** Range of the time headway of the ego vehicle. */
    @Option(names = "--thw", split = ",", description = "Range of the time headway [s] of the ego vehicle to the cut-out "
            + "vehicle, at which a cut-out may start", defaultValue = "0.5,2.5")
    private double[] thw;

    /** Range of the time-to-collision of the cut-out vehicle to the stopped vehicle. */
    @Option(names = "--ttc", split = ",", description = "Range of the time-to-collision [s] of the cut-out vehicle to the "
            + "stopped vehicle at the start of the cut-out", defaultValue = "1.5,3.0")
    private double[] ttc;

    /** Range of the duration of the lateral movement. */
    @Option(names = "--laneChangeDuration", split = ",", description = "Range of the duration [s] of the lateral movement, "
            + "limited to (ttc - 0.5s) / 0.7 (and at least 1s) as the cut-out vehicle leaves the lane after about 70% of the "
            + "lateral movement, which should be before it reaches the stopped vehicle", defaultValue = "1.5,3.0")
    private double[] laneChangeDuration;

    /** Probability that the driver of a cut-out vehicle uses the indicator. */
    @Option(names = "--indicatorProbability", description = "Probability that the cut-out vehicle indicates during the "
            + "lateral movement", defaultValue = "0.5")
    private double indicatorProbability;

    /** Range of the desired speed of cut-out vehicles. */
    @Option(names = "--speed", split = ",", description = "Range of the desired speed of cut-out vehicles, as factor on the "
            + "speed limit", defaultValue = "0.9,1.05")
    private double[] speed;

    /** Minimum speed of the cut-out vehicle and the ego vehicle. */
    @Option(names = "--minSpeed", description = "Minimum speed of the cut-out vehicle and the ego vehicle at the start of a "
            + "cut-out", defaultValue = "60km/h")
    private Speed minSpeed;

    /** Lane bookkeeping of cut-out vehicles. */
    @Option(names = "--bookkeeping", description = "Lane bookkeeping of cut-out vehicles: EDGE (leaves the lane half-way the "
            + "lateral movement, revealing the stopped vehicle to DCAS) or START (at the start)", defaultValue = "EDGE")
    private LaneBookkeeping bookkeeping;

    /** Clearing time. */
    @Option(names = "--clearTime", description = "Time after which vehicles that collided, and the stopped vehicle after the "
            + "outcome of the ego vehicle, are removed (short, so that a blocked lane does not cause a jam that affects later "
            + "cut-outs)", defaultValue = "5s")
    private Duration clearTime;

    /** Time-out of an event. */
    @Option(names = "--eventTimeout", description = "Time after the start of a cut-out after which it ends without outcome",
            defaultValue = "60s")
    private Duration eventTimeout;

    /** DCAS sensor range. */
    @Option(names = "--sensorRange", description = "DCAS sensor range (default as in assumptions.json)")
    private Length sensorRange;

    /** Output directory. */
    @Option(names = "--outputDir", description = "Output directory for events.csv, collisions.csv and timeseries.csv",
            defaultValue = "output/cut-out")
    private String outputDir;

    /** GTU types mapped from ID to object. */
    private ImmutableMap<String, GtuType> gtuTypes;

    /** Monitor. */
    private CutOutMonitor monitor;

    /**
     * Constructor.
     */
    protected CutOut()
    {
        super("CutOut", "Mixed traffic with DCAS on a 3-lane highway, with vehicles that cut out at the last moment, revealing "
                + "a stopped vehicle");
    }

    /**
     * Main method.
     * @param args String[] command line arguments
     * @throws Exception any exception
     */
    public static void main(final String[] args) throws Exception
    {
        CutOut scenario = new CutOut();
        CliUtil.execute(scenario, ScenarioUtil.withDefaultSimulationTime(args, DEFAULT_SIMULATION_TIME));
        scenario.start();
    }

    @Override
    public void check() throws Exception
    {
        super.check();
        checkFraction("fDcas", this.fDcas);
        checkFraction("fTruck", this.fTruck);
        checkFraction("indicatorProbability", this.indicatorProbability);
        checkRange("thw", this.thw);
        checkRange("ttc", this.ttc);
        checkRange("laneChangeDuration", this.laneChangeDuration);
        checkRange("speed", this.speed);
        Throw.when(this.ttc[0] < LEAVE_MARGIN + LEAVE_FRACTION * MIN_LANE_CHANGE_DURATION, IllegalArgumentException.class,
                "ttc should be at least %.1f s.", LEAVE_MARGIN + LEAVE_FRACTION * MIN_LANE_CHANGE_DURATION);
        Throw.when(this.zoneStart.ge(this.zoneEnd), IllegalArgumentException.class, "zoneStart should be < zoneEnd.");
        Throw.when(this.egos.length == 0, IllegalArgumentException.class, "Specify at least one type of ego vehicle.");
        Throw.when(this.lanes.length == 0, IllegalArgumentException.class, "Specify at least one lane.");
        for (String lane : this.lanes)
        {
            Throw.when(!List.of("LEFT", "MIDDLE", "RIGHT").contains(lane.trim()), IllegalArgumentException.class,
                    "Lane %s is not LEFT, MIDDLE or RIGHT.", lane);
        }
        Throw.when(!this.bookkeeping.equals(LaneBookkeeping.START) && !this.bookkeeping.equals(LaneBookkeeping.EDGE),
                IllegalArgumentException.class, "Bookkeeping should be START or EDGE.");
        Throw.when(this.cutOutStart.si < 0.0, IllegalArgumentException.class, "cutOutStart should not be negative.");
        Throw.when(this.clearTime.si < 0.0, IllegalArgumentException.class, "clearTime should not be negative.");
        Throw.when(this.eventTimeout.si <= 0.0, IllegalArgumentException.class, "eventTimeout should be positive.");
    }

    /**
     * Checks that a value is in the range [0...1].
     * @param name name of the option
     * @param value value
     * @throws IllegalArgumentException when the value is not in the range [0...1]
     */
    private static void checkFraction(final String name, final double value)
    {
        Throw.when(value < 0.0 || value > 1.0, IllegalArgumentException.class, "%s should be in the range [0...1].", name);
    }

    /**
     * Checks that a range consists of a positive minimum and maximum value, with minimum <= maximum.
     * @param name name of the option
     * @param range range
     * @throws IllegalArgumentException when the range is not valid
     */
    private static void checkRange(final String name, final double[] range)
    {
        Throw.when(range.length != 2 || range[0] > range[1] || range[0] <= 0.0, IllegalArgumentException.class,
                "%s should be given as min,max with 0 < min <= max.", name);
    }

    @Override
    protected OtsSimulationPanelDecorator getDecorator()
    {
        return ModelSetup.getDecorator(this.gtuTypes, new ScenarioColorer("Cut-out scenario")
                .setCollided(this.monitor::isCollided)
                .setObjects(this.monitor::isObject, "stopped vehicle", "stopped vehicle revealed by a cut-out")
                .setActors(this.monitor::isCutOutVehicle, "cut-out vehicle",
                        "vehicle that cuts out, revealing a stopped vehicle")
                .setManualEgos(this.monitor::isRunningEgo, "manual driver, ego of cut-out",
                        "vehicle without DCAS behind an ongoing cut-out")
                .setTrucks(this.gtuTypes.get("TRUCK")));
    }

    @Override
    protected void onSimulationEnd()
    {
        if (this.monitor != null)
        {
            this.monitor.finish();
        }
    }

    @Override
    protected RoadNetwork setupSimulation(final OtsSimulatorInterface sim) throws Exception
    {
        RoadNetwork network = new RoadNetwork("CutOut", sim);
        XmlParser xmlParser = new XmlParser(network).setResource("/resources/xml/highway3.xml");
        Definitions definitions = xmlParser.build().definitions();
        this.gtuTypes = definitions.getAll(GtuType.class);
        GtuType cutOutType = getGtuType("CUTOUT");
        Node nodeA = network.getNode("A").orElseThrow();
        Node nodeB = network.getNode("B").orElseThrow();
        CrossSectionLink link = (CrossSectionLink) network.getLink("A-B").orElseThrow();

        // monitor, before any GTU is generated so its collision detector sees all GTUs
        List<Ego> egoList = Arrays.asList(this.egos);
        String title = String.format(Locale.ROOT, "CutOut (seed %d, %.0f veh/h, %.0f%% of cars with DCAS, %s lane bookkeeping "
                + "of cut-out vehicles)", getSeed(), this.demand.si * 3600.0, this.fDcas * 100.0, this.bookkeeping);
        this.monitor = new CutOutMonitor(network,
                new CutOutMonitor.Settings(title, egoList.contains(Ego.DCAS), egoList.contains(Ego.HUMAN), this.zoneStart.si,
                        this.zoneEnd.si, this.minSpeed.si, this.thw[0], this.thw[1], this.clearTime.si,
                        this.eventTimeout.si),
                Path.of(this.outputDir), getGtuType("CAR"), getGtuType("OBSTACLE"), nodeA, nodeB);

        // traffic: constant demand of human drivers, DCAS vehicles and trucks
        Categorization categorization = new Categorization("categorization", GtuType.class);
        // note: OdMatrix checks contains(null), which List.of(...) does not support
        OdMatrix odMatrix = new OdMatrix("od", Collections.singletonList(nodeA), Collections.singletonList(nodeB),
                categorization, new DurationVector(new double[] {0.0, 24.0}, DurationUnit.HOUR), Interpolation.STEPWISE);
        FrequencyVector demandVector = new FrequencyVector(new double[] {this.demand.si, this.demand.si}, FrequencyUnit.SI);
        double[] fractions = {(1.0 - this.fTruck) * (1.0 - this.fDcas), (1.0 - this.fTruck) * this.fDcas, this.fTruck};
        String[] types = {"CAR", "DCAS1", "TRUCK"};
        for (int i = 0; i < types.length; i++)
        {
            if (fractions[i] > 0.0)
            {
                odMatrix.putDemandVector(nodeA, nodeB, new Category(categorization, getGtuType(types[i])), demandVector,
                        fractions[i]);
            }
        }
        ModelSetup.applyOd(network, xmlParser, definitions, odMatrix, (settings) ->
        {
            if (this.sensorRange != null)
            {
                settings.addParameter(Dcas.SENSOR_RANGE, this.sensorRange);
            }
        });

        // cut-out vehicles, with their own random stream
        StreamInterface stream = new MersenneTwister(getSeed() + CUT_OUT_SEED_OFFSET);
        Supplier<CutOutPlanner.Maneuver> maneuvers = () ->
        {
            double timeToCollision = draw(stream, this.ttc);
            // the cut-out vehicle should leave the lane before it reaches the stopped vehicle
            double maxDuration = Math.max(MIN_LANE_CHANGE_DURATION, (timeToCollision - LEAVE_MARGIN) / LEAVE_FRACTION);
            double duration = Math.min(draw(stream, this.laneChangeDuration), maxDuration);
            boolean indicator = stream.nextDouble() < this.indicatorProbability;
            return new CutOutPlanner.Maneuver(timeToCollision, duration, indicator);
        };
        LaneBasedStrategicalRoutePlannerFactory strategicalPlannerFactory = new LaneBasedStrategicalRoutePlannerFactory(
                new CutOutPlanner.Factory(this.monitor, maneuvers, () -> draw(stream, this.speed), stream));
        Route route = new Route("A-B", cutOutType, Arrays.asList(nodeA, nodeB));
        GtuCharacteristics characteristics = new GtuCharacteristics(cutOutType, LENGTH, WIDTH, MAX_SPEED, MAX_ACCELERATION,
                MAX_DECELERATION, LENGTH.times(0.75));
        LaneBasedGtuCharacteristicsGenerator cutOutVehicles = () -> new LaneBasedGtuCharacteristics(characteristics,
                strategicalPlannerFactory, route, nodeA, nodeB, VehicleModel.MINMAX);
        Set<LanePosition> positions = new LinkedHashSet<>();
        for (String id : this.lanes)
        {
            Lane lane = link.getLanes().stream().filter((l) -> l.getId().equals(id.trim())).findFirst()
                    .orElseThrow(() -> new IllegalStateException("Lane " + id + " not found on link A-B."));
            positions.add(new LanePosition(lane, Length.ZERO));
        }
        LaneBasedGtuGenerator generator = new LaneBasedGtuGenerator("cut-out",
                new PoissonHeadways(stream, this.cutOutRate, this.cutOutStart), cutOutVehicles,
                GeneratorPositions.create(positions, stream), network, sim, new CfBaRoomChecker(), new IdSupplier("cutout"));
        generator.setNoLaneChangeDistance(NO_LANE_CHANGE_DISTANCE);
        generator.setBookkeeping(this.bookkeeping);
        generator.setErrorHandler(GtuErrorHandler.THROW);

        System.out.println(String.format(Locale.ROOT,
                "%nCutOut: 3-lane highway of %.1f km, %.0f veh/h (%.0f%% trucks, %.0f%% of cars with DCAS), %.0f cut-out "
                        + "vehicles/h from t = %.0f s in lanes %s (seed %d)%n"
                        + "  cut-outs between %.0f and %.0f m in front of %s at a time headway of %.1f-%.1f s; stopped vehicle "
                        + "at a TTC of %.1f-%.1f s, lateral movement %.1f-%.1f s, indicator in %.0f%%; %s lane bookkeeping%n",
                link.getLength().si / 1000.0, this.demand.si * 3600.0, 100.0 * this.fTruck, 100.0 * this.fDcas,
                this.cutOutRate.si * 3600.0, this.cutOutStart.si, Arrays.toString(this.lanes), getSeed(), this.zoneStart.si,
                this.zoneEnd.si, egoList, this.thw[0], this.thw[1], this.ttc[0], this.ttc[1], this.laneChangeDuration[0],
                this.laneChangeDuration[1], 100.0 * this.indicatorProbability, this.bookkeeping));
        this.monitor.start();
        return network;
    }

    /**
     * Draws a value from a uniform distribution.
     * @param stream random stream
     * @param range minimum and maximum value
     * @return drawn value
     */
    private static double draw(final StreamInterface stream, final double[] range)
    {
        return range[0] + stream.nextDouble() * (range[1] - range[0]);
    }

    /**
     * Returns the GTU type with given id.
     * @param id id
     * @return GTU type with given id
     * @throws IllegalArgumentException when the GTU type is not defined
     */
    private GtuType getGtuType(final String id)
    {
        Throw.when(!this.gtuTypes.containsKey(id), IllegalArgumentException.class, "GTU type %s is not defined.", id);
        return this.gtuTypes.get(id);
    }

    /**
     * Type of ego vehicle.
     */
    public enum Ego
    {
        /** DCAS vehicle with DCAS on. */
        DCAS,

        /** Human driver, i.e. a car without DCAS. */
        HUMAN;
    }

}
