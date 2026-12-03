package org.opentrafficsim.dcas.scenario;

import java.nio.file.Path;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.function.Consumer;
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
import org.djutils.event.EventListener;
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
import org.opentrafficsim.core.parameters.ParameterFactoryByType;
import org.opentrafficsim.dcas.scenario.tools.CutInMonitor;
import org.opentrafficsim.dcas.scenario.tools.CutInPlanner;
import org.opentrafficsim.dcas.scenario.tools.ModelSetup;
import org.opentrafficsim.dcas.scenario.tools.PoissonHeadways;
import org.opentrafficsim.dcas.scenario.tools.ScenarioColorer;
import org.opentrafficsim.dcas.scenario.tools.ScenarioUtil;
import org.opentrafficsim.dcas.tactical.Dcas;
import org.opentrafficsim.road.gtu.CollisionDetector;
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
 * Cut-in scenario: mixed traffic of human drivers, DCAS vehicles (DCAS1 and DCAS2) and trucks on a straight 3-lane highway of 5
 * km (100 km/h), in which aggressive drivers cut in, closely in front of other vehicles. The cutting-in vehicles enter in the
 * right and middle lane ({@code --cutInRate} per hour, from {@code --cutInStart}), drive slower than the speed limit, and wait
 * for a target in an adjacent lane: by default a DCAS vehicle with DCAS on ({@code --targets}). Once the target closes in
 * below a drawn time headway, the driver cuts in, in the zone from {@code --zoneStart} to {@code --zoneEnd}. Hence, cut-ins
 * happen at random moments and places, in front of random targets, but are critical by design.
 * <p>
 * Randomness: the traffic (arrivals, vehicle types, drivers), and the maneuver of each cutting-in driver. Each maneuver is drawn
 * from uniform distributions:
 * <ul>
 * <li>time headway of the target when the cutting-in vehicle enters its lane ({@code --thw}, default 0.3-1.2s), the main
 * criticality. The driver starts the maneuver when this is the expected time headway, assuming constant speeds;</li>
 * <li>indicator: with probability {@code --indicatorProbability} the driver indicates for {@code --indicatorTime} before the
 * lane change, and during the lane change. Otherwise it gives no signal at all;</li>
 * <li>duration of the lateral movement ({@code --laneChangeDuration});</li>
 * <li>braking after entering the target lane, with probability {@code --brakeProbability}, at {@code --brakeDeceleration} for
 * {@code --brakeDuration};</li>
 * <li>desired speed before ({@code --cutterSpeed}) and after ({@code --cutterSpeedAfter}) the cut-in, as factor on the speed
 * limit.</li>
 * </ul>
 * The target lane is entered at the start of the lateral movement ({@code --bookkeeping START}), or half-way
 * ({@code --bookkeeping EDGE}, default). Only from then on, vehicles in the target lane respond to the cutting-in vehicle as
 * their leader, except to an indicator. All randomness depends on {@code --seed}.
 * <p>
 * Every cut-in is printed when it starts and when its observation ends ({@code --observeTime}). Vehicles that collide stop, and
 * are removed after {@code --clearTime}. Results are summarized when the simulation ends (1800s by default) and written to
 * {@code --outputDir}: {@code events.csv} (one row per cut-in), {@code timeseries.csv} (10Hz per running cut-in) and
 * {@code collisions.csv}.
 * <p>
 * Note: in OTS 1.8.1 the human driver model (LMRS) does not bound deceleration to the capabilities of the vehicle, and detects a
 * new leader instantly (perception delay only applies to its speed and distance). Results for human targets
 * ({@code --targets DCAS,HUMAN}) are therefore optimistic. DCAS vehicles, including their driver after a takeover, are bounded.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class CutIn extends AbstractSimulationScript
{

    /** Simulation time if not specified on the command line. */
    private static final String DEFAULT_SIMULATION_TIME = "1800s";

    /** Offset on the seed for the stream of the cut-ins, so it differs from the streams of the traffic. */
    private static final long CUT_IN_SEED_OFFSET = 1000L;

    /** Length of a cutting-in vehicle, as the CAR template. */
    private static final Length CUTTER_LENGTH = Length.ofSI(4.19);

    /** Width of a cutting-in vehicle, as the CAR template. */
    private static final Length CUTTER_WIDTH = Length.ofSI(1.7);

    /** Maximum speed of a cutting-in vehicle, as the CAR template. */
    private static final Speed CUTTER_MAX_SPEED = new Speed(180.0, SpeedUnit.KM_PER_HOUR);

    /** Maximum acceleration of a cutting-in vehicle, as other cars. */
    private static final Acceleration CUTTER_MAX_ACCELERATION = Acceleration.ofSI(3.0);

    /** Maximum deceleration of a cutting-in vehicle, as other cars. */
    private static final Acceleration CUTTER_MAX_DECELERATION = Acceleration.ofSI(-8.0);

    /** Lanes in which cutting-in vehicles enter. */
    private static final Set<String> CUTTER_LANES = Set.of("RIGHT", "MIDDLE");

    /** Distance over which a generated vehicle does not change lane. */
    private static final Length NO_LANE_CHANGE_DISTANCE = Length.ofSI(50.0);

    /** Total demand. */
    @Option(names = "--demand", description = "Total traffic demand", defaultValue = "3600/h")
    private Frequency demand;

    /** Truck fraction. */
    @Option(names = "--fTruck", description = "Truck fraction: 0 <= fTruck <= 1", defaultValue = "0.1")
    private double fTruck;

    /** DCAS fraction. */
    @Option(names = "--fDcas", description = "DCAS fraction (of cars): 0 <= fDcas <= 1", defaultValue = "0.3")
    private double fDcas;

    /** Fraction of DCAS being DCAS1. */
    @Option(names = "--f1Dcas", description = "Fraction of DCAS being DCAS1: 0 <= f1 <= 1", defaultValue = "0.5")
    private double f1Dcas;

    /** Rate of cutting-in vehicles. */
    @Option(names = "--cutInRate", description = "Number of cutting-in vehicles that enter per hour (Poisson arrivals)",
            defaultValue = "120/h")
    private Frequency cutInRate;

    /** Time from which cutting-in vehicles enter. */
    @Option(names = "--cutInStart", description = "Time from which cutting-in vehicles enter", defaultValue = "120s")
    private Duration cutInStart;

    /** Start of the zone where cut-ins may start. */
    @Option(names = "--zoneStart", description = "Start of the zone where cut-ins may start", defaultValue = "1000m")
    private Length zoneStart;

    /** End of the zone where cut-ins may start. */
    @Option(names = "--zoneEnd", description = "End of the zone where cut-ins may start", defaultValue = "4000m")
    private Length zoneEnd;

    /** Types of targets. */
    @Option(names = "--targets", split = ",", description = "Targets: DCAS (DCAS vehicle with DCAS on) and/or HUMAN (car "
            + "without DCAS, note that the LMRS of OTS 1.8.1 does not bound its deceleration)", defaultValue = "DCAS")
    private Target[] targets;

    /** Range of the time headway when entering the target lane. */
    @Option(names = "--thw", split = ",", description = "Range of the time headway [s] of the target when the cutting-in "
            + "vehicle enters its lane", defaultValue = "0.3,1.2")
    private double[] thw;

    /** Minimum closing speed of the target. */
    @Option(names = "--minClosingSpeed", description = "Minimum speed difference of the target to the cutting-in vehicle",
            defaultValue = "0km/h")
    private Speed minClosingSpeed;

    /** Probability of using the indicator. */
    @Option(names = "--indicatorProbability", description = "Probability that the driver indicates before the lane change",
            defaultValue = "0.5")
    private double indicatorProbability;

    /** Range of the indicator time. */
    @Option(names = "--indicatorTime", split = ",", description = "Range of the indicator time [s] before the lane change",
            defaultValue = "0.5,1.5")
    private double[] indicatorTime;

    /** Range of the lane change duration. */
    @Option(names = "--laneChangeDuration", split = ",", description = "Range of the duration [s] of the lateral movement",
            defaultValue = "1.5,3.0")
    private double[] laneChangeDuration;

    /** Probability of braking after the cut-in. */
    @Option(names = "--brakeProbability", description = "Probability that the driver brakes after entering the target lane",
            defaultValue = "0.3")
    private double brakeProbability;

    /** Range of the deceleration after the cut-in. */
    @Option(names = "--brakeDeceleration", split = ",", description = "Range of the deceleration [m/s2] after entering the "
            + "target lane", defaultValue = "2.0,4.0")
    private double[] brakeDeceleration;

    /** Range of the braking duration after the cut-in. */
    @Option(names = "--brakeDuration", split = ",", description = "Range of the duration [s] of braking after entering the "
            + "target lane", defaultValue = "1.0,2.5")
    private double[] brakeDuration;

    /** Range of the desired speed factor before the cut-in. */
    @Option(names = "--cutterSpeed", split = ",", description = "Range of the desired speed of the cutting-in vehicle before "
            + "the cut-in, as factor on the speed limit", defaultValue = "0.75,0.95")
    private double[] cutterSpeed;

    /** Range of the desired speed factor after the cut-in. */
    @Option(names = "--cutterSpeedAfter", split = ",", description = "Range of the desired speed of the cutting-in vehicle "
            + "after the cut-in, as factor on the speed limit", defaultValue = "0.95,1.05")
    private double[] cutterSpeedAfter;

    /** Lane bookkeeping of cutting-in vehicles. */
    @Option(names = "--bookkeeping", description = "Lane bookkeeping of cutting-in vehicles: START (target lane entered at the "
            + "start of the lateral movement) or EDGE (half-way)", defaultValue = "EDGE")
    private LaneBookkeeping bookkeeping;

    /** Observation time of a cut-in. */
    @Option(names = "--observeTime", description = "Observation time of a cut-in", defaultValue = "15s")
    private Duration observeTime;

    /** Clearance time of vehicles that collided. */
    @Option(names = "--clearTime", description = "Time after which vehicles that collided are removed", defaultValue = "30s")
    private Duration clearTime;

    /** DCAS sensor range. */
    @Option(names = "--sensorRange", description = "DCAS sensor range (default as in assumptions.json)")
    private Length sensorRange;

    /** Output directory. */
    @Option(names = "--outputDir", description = "Output directory for events.csv, timeseries.csv and collisions.csv",
            defaultValue = "output/cut-in")
    private String outputDir;

    /** GTU types mapped from ID to object. */
    private ImmutableMap<String, GtuType> gtuTypes;

    /** Monitor of the cut-ins. */
    private CutInMonitor monitor;

    /** Collision detector, kept to keep it, and its listener, alive. */
    private CollisionDetector collisionDetector;

    /** Listener of the collision detector. */
    private EventListener collisionListener;

    /**
     * Constructor.
     */
    protected CutIn()
    {
        super("CutIn", "Critical cut-ins of aggressive drivers in mixed traffic of DCAS and human drivers on a 3-lane highway");
    }

    /**
     * Main method.
     * @param args String[] command line arguments
     * @throws Exception any exception
     */
    public static void main(final String[] args) throws Exception
    {
        CutIn scenario = new CutIn();
        CliUtil.execute(scenario, ScenarioUtil.withDefaultSimulationTime(args, DEFAULT_SIMULATION_TIME));
        scenario.start();
    }

    @Override
    public void check() throws Exception
    {
        super.check();
        Throw.when(this.demand.si < 0.0 || this.cutInRate.si < 0.0, IllegalArgumentException.class,
                "Demand and cut-in rate should not be negative.");
        checkFraction("fTruck", this.fTruck);
        checkFraction("fDcas", this.fDcas);
        checkFraction("f1Dcas", this.f1Dcas);
        checkFraction("indicatorProbability", this.indicatorProbability);
        checkFraction("brakeProbability", this.brakeProbability);
        checkRange("thw", this.thw, true);
        checkRange("indicatorTime", this.indicatorTime, true);
        checkRange("laneChangeDuration", this.laneChangeDuration, true);
        checkRange("brakeDeceleration", this.brakeDeceleration, true);
        checkRange("brakeDuration", this.brakeDuration, true);
        checkRange("cutterSpeed", this.cutterSpeed, true);
        checkRange("cutterSpeedAfter", this.cutterSpeedAfter, true);
        Throw.when(this.zoneStart.si < 0.0 || this.zoneEnd.si <= this.zoneStart.si, IllegalArgumentException.class,
                "The zone should start at a non-negative position and end after it starts.");
        Throw.when(this.targets.length == 0, IllegalArgumentException.class, "At least one type of target is required.");
        Throw.when(!this.bookkeeping.equals(LaneBookkeeping.START) && !this.bookkeeping.equals(LaneBookkeeping.EDGE),
                IllegalArgumentException.class, "Bookkeeping should be START or EDGE.");
        Throw.when(this.observeTime.si <= 0.0 || this.clearTime.si < 0.0 || this.cutInStart.si < 0.0,
                IllegalArgumentException.class, "Observation time should be positive, clearance and start time not negative.");
        Throw.when(this.sensorRange != null && this.sensorRange.si <= 0.0, IllegalArgumentException.class,
                "sensorRange should be positive.");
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
     * Checks that a range consists of a minimum and maximum value, with minimum <= maximum.
     * @param name name of the option
     * @param range range
     * @param positive whether the values should be positive
     * @throws IllegalArgumentException when the range is not valid
     */
    private static void checkRange(final String name, final double[] range, final boolean positive)
    {
        Throw.when(range.length != 2 || range[0] > range[1], IllegalArgumentException.class,
                "%s should be given as min,max with min <= max.", name);
        Throw.when(positive && range[0] <= 0.0, IllegalArgumentException.class, "%s should be positive.", name);
    }

    @Override
    protected OtsSimulationPanelDecorator getDecorator()
    {
        return ModelSetup.getDecorator(this.gtuTypes, new ScenarioColorer("Cut-in").setCollided(this.monitor::isCollided)
                .setActors((gtu) -> gtu.getTacticalPlanner() instanceof CutInPlanner, "cutting-in vehicle",
                        "vehicle that cuts in, or did so")
                .setManualEgos(this.monitor::isTarget, "manual driver, cut-in target",
                        "car without DCAS, target of a running cut-in")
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
        RoadNetwork network = new RoadNetwork("CutIn", sim);
        XmlParser xmlParser = new XmlParser(network).setResource("/resources/xml/highway3.xml");
        Definitions definitions = xmlParser.build().definitions();
        this.gtuTypes = definitions.getAll(GtuType.class);
        GtuType car = getGtuType("CAR");
        GtuType cutInType = getGtuType("CUTIN");
        Node nodeA = network.getNode("A").orElseThrow();
        Node nodeB = network.getNode("B").orElseThrow();
        CrossSectionLink link = (CrossSectionLink) network.getLink("A-B").orElseThrow();

        // traffic: constant demand of human drivers, DCAS vehicles and trucks, with the DCAS model as in RoadWorks
        Categorization categorization = new Categorization("type", GtuType.class);
        double demandEnd = getSimulationTime().si + 3600.0;
        // note: OdMatrix requires lists that support contains(null), which List.of() does not
        OdMatrix odMatrix = new OdMatrix("od", Collections.singletonList(nodeA), Collections.singletonList(nodeB),
                categorization, new DurationVector(new double[] {0.0, demandEnd}, DurationUnit.SECOND), Interpolation.STEPWISE);
        FrequencyVector demandVector = new FrequencyVector(new double[] {this.demand.si, this.demand.si}, FrequencyUnit.SI);
        putDemand(odMatrix, nodeA, nodeB, categorization, car, demandVector, (1.0 - this.fTruck) * (1.0 - this.fDcas));
        putDemand(odMatrix, nodeA, nodeB, categorization, getGtuType("DCAS1"), demandVector,
                (1.0 - this.fTruck) * this.fDcas * this.f1Dcas);
        putDemand(odMatrix, nodeA, nodeB, categorization, getGtuType("DCAS2"), demandVector,
                (1.0 - this.fTruck) * this.fDcas * (1.0 - this.f1Dcas));
        putDemand(odMatrix, nodeA, nodeB, categorization, getGtuType("TRUCK"), demandVector, this.fTruck);
        Consumer<ParameterFactoryByType> scenarioDcasSettings = (settings) ->
        {
            if (this.sensorRange != null)
            {
                settings.addParameter(Dcas.SENSOR_RANGE, this.sensorRange);
            }
        };
        ModelSetup.applyOd(network, xmlParser, definitions, odMatrix, scenarioDcasSettings);

        // monitor
        List<Target> targetList = Arrays.asList(this.targets);
        String title = String.format(Locale.ROOT, "CutIn (seed %d, %s lane bookkeeping of cutting-in vehicles)", getSeed(),
                this.bookkeeping);
        this.monitor = new CutInMonitor(sim,
                new CutInMonitor.Settings(title, targetList.contains(Target.DCAS), targetList.contains(Target.HUMAN),
                        this.zoneStart.si, this.zoneEnd.si, this.minClosingSpeed.si, this.observeTime.si, this.clearTime.si),
                Path.of(this.outputDir), car);

        // cutting-in vehicles, with their own random stream
        StreamInterface stream = new MersenneTwister(getSeed() + CUT_IN_SEED_OFFSET);
        Supplier<CutInPlanner.Maneuver> maneuvers = () ->
        {
            double timeHeadway = draw(stream, this.thw);
            double indicator = stream.nextDouble() < this.indicatorProbability ? draw(stream, this.indicatorTime) : 0.0;
            double lateralDuration = draw(stream, this.laneChangeDuration);
            boolean brake = stream.nextDouble() < this.brakeProbability;
            double deceleration = brake ? draw(stream, this.brakeDeceleration) : 0.0;
            double duration = brake ? draw(stream, this.brakeDuration) : 0.0;
            return new CutInPlanner.Maneuver(timeHeadway, indicator, lateralDuration, deceleration, duration,
                    draw(stream, this.cutterSpeedAfter));
        };
        LaneBasedStrategicalRoutePlannerFactory strategicalPlannerFactory = new LaneBasedStrategicalRoutePlannerFactory(
                new CutInPlanner.Factory(this.monitor, maneuvers, () -> draw(stream, this.cutterSpeed)));
        Route route = new Route("A-B", cutInType, Arrays.asList(nodeA, nodeB));
        GtuCharacteristics cutterCharacteristics = new GtuCharacteristics(cutInType, CUTTER_LENGTH, CUTTER_WIDTH,
                CUTTER_MAX_SPEED, CUTTER_MAX_ACCELERATION, CUTTER_MAX_DECELERATION, CUTTER_LENGTH.times(0.75));
        LaneBasedGtuCharacteristicsGenerator cutters = () -> new LaneBasedGtuCharacteristics(cutterCharacteristics,
                strategicalPlannerFactory, route, nodeA, nodeB, VehicleModel.MINMAX);
        Set<LanePosition> positions = new LinkedHashSet<>();
        for (Lane lane : link.getLanes())
        {
            if (CUTTER_LANES.contains(lane.getId()))
            {
                positions.add(new LanePosition(lane, Length.ZERO));
            }
        }
        Throw.when(positions.size() != CUTTER_LANES.size(), IllegalStateException.class,
                "Lanes %s for cutting-in vehicles not found on link A-B.", CUTTER_LANES);
        LaneBasedGtuGenerator generator = new LaneBasedGtuGenerator("cut-in",
                new PoissonHeadways(stream, this.cutInRate, this.cutInStart), cutters,
                GeneratorPositions.create(positions, stream), network, sim, new CfBaRoomChecker(), new IdSupplier("cut"));
        generator.setNoLaneChangeDistance(NO_LANE_CHANGE_DISTANCE);
        generator.setBookkeeping(this.bookkeeping);
        generator.setErrorHandler(GtuErrorHandler.THROW);

        // collisions anywhere
        this.collisionDetector = new CollisionDetector(network);
        this.collisionListener = this.monitor::notifyCollision;
        this.collisionDetector.addListener(this.collisionListener, CollisionDetector.COLLISION);

        System.out.println(String.format(Locale.ROOT,
                "%nCutIn: 3-lane highway of %.1f km, %.0f veh/h (%.0f%% trucks, %.0f%% of cars with DCAS), "
                        + "%.0f cutting-in vehicles/h from t = %.0f s (seed %d)%n"
                        + "  cut-ins between %.0f and %.0f m in front of %s, entering at a time headway of %.2f-%.2f s; "
                        + "indicator in %.0f%%, braking after the cut-in in %.0f%%; %s lane bookkeeping%n",
                link.getLength().si / 1000.0, this.demand.si * 3600.0, 100.0 * this.fTruck, 100.0 * this.fDcas,
                this.cutInRate.si * 3600.0, this.cutInStart.si, getSeed(), this.zoneStart.si, this.zoneEnd.si, targetList,
                this.thw[0], this.thw[1], 100.0 * this.indicatorProbability, 100.0 * this.brakeProbability,
                this.bookkeeping));
        this.monitor.start();
        return network;
    }

    /**
     * Adds demand for a GTU type, if its fraction is positive.
     * @param odMatrix OD matrix
     * @param origin origin
     * @param destination destination
     * @param categorization categorization
     * @param gtuType GTU type
     * @param demandVector demand vector
     * @param fraction fraction of the demand
     */
    private static void putDemand(final OdMatrix odMatrix, final Node origin, final Node destination,
            final Categorization categorization, final GtuType gtuType, final FrequencyVector demandVector,
            final double fraction)
    {
        if (fraction > 0.0)
        {
            odMatrix.putDemandVector(origin, destination, new Category(categorization, gtuType), demandVector, fraction);
        }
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
     * Type of target.
     */
    public enum Target
    {
        /** DCAS vehicle with DCAS on. */
        DCAS,

        /** Human driver, i.e. a car without DCAS. */
        HUMAN;
    }

}
