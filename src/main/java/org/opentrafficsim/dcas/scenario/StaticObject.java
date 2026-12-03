package org.opentrafficsim.dcas.scenario;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.function.Consumer;

import org.djunits.unit.SpeedUnit;
import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.scalar.Speed;
import org.djutils.cli.CliUtil;
import org.djutils.exceptions.Throw;
import org.djutils.immutablecollections.ImmutableMap;
import org.opentrafficsim.base.OtsRuntimeException;
import org.opentrafficsim.base.parameters.ParameterTypes;
import org.opentrafficsim.core.definitions.Definitions;
import org.opentrafficsim.core.dsol.OtsSimulatorInterface;
import org.opentrafficsim.core.gtu.GtuException;
import org.opentrafficsim.core.gtu.GtuType;
import org.opentrafficsim.core.network.NetworkException;
import org.opentrafficsim.core.parameters.ParameterFactoryByType;
import org.opentrafficsim.dcas.scenario.tools.EgoMonitor;
import org.opentrafficsim.dcas.scenario.tools.ModelSetup;
import org.opentrafficsim.dcas.scenario.tools.ScenarioColorer;
import org.opentrafficsim.dcas.scenario.tools.ScenarioUtil;
import org.opentrafficsim.dcas.scenario.tools.TestBench;
import org.opentrafficsim.dcas.tactical.Dcas;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.generator.characteristics.LaneBasedGtuCharacteristics;
import org.opentrafficsim.road.gtu.generator.characteristics.LaneBasedGtuCharacteristicsGeneratorOd;
import org.opentrafficsim.road.network.CrossSectionLink;
import org.opentrafficsim.road.network.Lane;
import org.opentrafficsim.road.network.LanePosition;
import org.opentrafficsim.road.network.RoadNetwork;
import org.opentrafficsim.road.network.factory.xml.parser.XmlParser;
import org.opentrafficsim.road.od.Categorization;
import org.opentrafficsim.road.od.Category;
import org.opentrafficsim.swing.gui.OtsSimulationPanelDecorator;
import org.opentrafficsim.swing.script.AbstractSimulationScript;

import nl.tudelft.simulation.dsol.experiment.StreamInformation;
import nl.tudelft.simulation.jstats.streams.StreamInterface;
import picocli.CommandLine.Option;

/**
 * Static object scenario: an ego vehicle approaches a static object (a stopped car) in its lane. The network is a test bench of
 * parallel single-lane roads, each hosting one test condition (one ego vehicle and one object), so that all conditions run, and
 * can be watched, side by side. There is no other traffic, and the ego vehicle can only brake.
 * <ul>
 * <li>{@code --mode PRESENT}: the object is on the road from the start, beyond the DCAS sensor range and the look-ahead of a
 * human driver. Varied: ego speed (default 80, 100, 120 and 130 km/h).</li>
 * <li>{@code --mode SUDDEN}: the object appears at {@code --appearTime} at a given distance ahead of the front of the ego vehicle.
 * Varied: that distance (default 150, 120, 100, 75, 50 and 25 m, at 100 km/h).</li>
 * </ul>
 * Each condition runs for each ego type in {@code --egoTypes}: by default DCAS1 (DCAS vehicle) and, in mode PRESENT only, CAR
 * (manual driver as reference). Every ego vehicle gets the same simulated driver (same draw of stochastic parameters, change
 * it with {@code --seed}), and drives at exactly the condition speed. Results are printed when all ego vehicles stopped or
 * collided, and written to {@code --outputDir}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class StaticObject extends AbstractSimulationScript
{

    /** Number of parallel roads in the network. */
    private static final int ROADS = 12;

    /** Position of the reference point of the ego vehicle at the start of its road. */
    private static final Length EGO_START = Length.ofSI(50.0);

    /** Default ego speeds in mode PRESENT [km/h]. */
    private static final double[] PRESENT_SPEEDS = {80.0, 100.0, 120.0, 130.0};

    /** Default ego speeds in mode SUDDEN [km/h]. */
    private static final double[] SUDDEN_SPEEDS = {100.0};

    /** Default ego types in mode PRESENT: DCAS, and a manual driver as reference. */
    private static final String[] PRESENT_EGO_TYPES = {"DCAS1", "CAR"};

    /**
     * Default ego types in mode SUDDEN: DCAS only. In OTS 1.8.1 a human driver perceives a GTU that is created at once, without
     * perception delay (the delay applies to the history of the GTU, which it has not yet got). Moreover, the human model of
     * OTS (LMRS) does not bound its deceleration to the capabilities of the vehicle. Both make a manual driver unrealistically
     * good at avoiding a suddenly appearing object.
     */
    private static final String[] SUDDEN_EGO_TYPES = {"DCAS1"};

    /** Allowed ego types. */
    private static final Set<String> EGO_TYPES = Set.of("DCAS1", "DCAS2", "CAR");

    /** Simulation time if not specified on the command line. */
    private static final String DEFAULT_SIMULATION_TIME = "120s";

    /** Mode. */
    @Option(names = "--mode", description = "PRESENT: object on the road from the start; SUDDEN: object appears ahead of the "
            + "ego vehicle", defaultValue = "PRESENT")
    private Mode mode;

    /** Ego speeds. */
    @Option(names = "--speeds", split = ",", description = "Ego speeds in km/h (default PRESENT: 80,100,120,130; SUDDEN: 100)")
    private double[] speeds;

    /** Distances at which the object appears. */
    @Option(names = "--distances", split = ",", description = "SUDDEN: distances in m between ego front and object rear at "
            + "which the object appears", defaultValue = "150,120,100,75,50,25")
    private double[] distances;

    /** Ego types. */
    @Option(names = "--egoTypes", split = ",", description = "Ego GTU types: DCAS1 (DCAS), DCAS2 (DCAS) and/or CAR (manual) "
            + "(default PRESENT: DCAS1,CAR; SUDDEN: DCAS1, as a human driver detects a suddenly appearing object instantly)")
    private String[] egoTypes;

    /** Time at which the objects appear. */
    @Option(names = "--appearTime", description = "SUDDEN: time at which the objects appear", defaultValue = "20s")
    private Duration appearTime;

    /** Position of the object. */
    @Option(names = "--objectPosition", description = "PRESENT: position of the rear of the object along the road",
            defaultValue = "1000m")
    private Length objectPosition;

    /** DCAS sensor range. */
    @Option(names = "--sensorRange", description = "DCAS sensor range (default as in assumptions.json)")
    private Length sensorRange;

    /** Output directory. */
    @Option(names = "--outputDir", description = "Output directory for summary.csv and timeseries.csv",
            defaultValue = "output/static-object")
    private String outputDir;

    /** GTU types mapped from ID to object. */
    private ImmutableMap<String, GtuType> gtuTypes;

    /** Monitor of the ego vehicles. */
    private EgoMonitor monitor;

    /**
     * Constructor.
     */
    protected StaticObject()
    {
        super("StaticObject", "DCAS approaching a static object that is on the road (PRESENT) or appears suddenly (SUDDEN)");
    }

    /**
     * Main method.
     * @param args String[] command line arguments
     * @throws Exception any exception
     */
    public static void main(final String[] args) throws Exception
    {
        StaticObject scenario = new StaticObject();
        CliUtil.execute(scenario, ScenarioUtil.withDefaultSimulationTime(args, DEFAULT_SIMULATION_TIME));
        scenario.start();
    }

    @Override
    public void check() throws Exception
    {
        super.check();
        Throw.when(this.speeds != null && Arrays.stream(this.speeds).anyMatch((v) -> v <= 0.0),
                IllegalArgumentException.class, "Speeds should be positive.");
        Throw.when(Arrays.stream(this.distances).anyMatch((d) -> d <= 0.0), IllegalArgumentException.class,
                "Distances should be positive.");
        Throw.when(this.appearTime.si < 0.0, IllegalArgumentException.class, "Appear time should not be negative.");
        // only these types have a model of their own in ModelSetup, other types (e.g. DCAS) get the model of their parent
        Throw.when(this.egoTypes != null && Arrays.stream(this.egoTypes).anyMatch((type) -> !EGO_TYPES.contains(type.trim())),
                IllegalArgumentException.class, "Ego types should be DCAS1, DCAS2 and/or CAR.");
    }

    @Override
    protected OtsSimulationPanelDecorator getDecorator()
    {
        return ModelSetup.getDecorator(this.gtuTypes,
                new ScenarioColorer("DCAS test bench").setCollided(this.monitor::isCollided).setObjects(
                        (gtu) -> !this.monitor.isEgo(gtu), "static object", "stopped car in the lane of an ego vehicle"));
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
        RoadNetwork network = new RoadNetwork("StaticObject", sim);
        XmlParser xmlParser = new XmlParser(network).setResource("/resources/xml/staticobject.xml");
        Definitions definitions = xmlParser.build().definitions();
        this.gtuTypes = definitions.getAll(GtuType.class);

        // model as in RoadWorks, with optionally a different DCAS sensor range
        Consumer<ParameterFactoryByType> scenarioDcasSettings = (settings) ->
        {
            if (this.sensorRange != null)
            {
                settings.addParameter(Dcas.SENSOR_RANGE, this.sensorRange);
            }
        };
        StreamInformation streams = sim.getModel().getStreamInformation();
        // generator of the objects, each ego vehicle gets a model and generator of its own (see below)
        LaneBasedGtuCharacteristicsGeneratorOd objectGenerator = ModelSetup.createCharacteristicsGenerator(xmlParser,
                definitions, streams, ModelSetup.createLmrsFactory(network, definitions, scenarioDcasSettings));
        StreamInterface stream = streams.getStream("generation");
        Categorization categorization = new Categorization("type", GtuType.class);
        GtuType dcasType = getGtuType("DCAS");
        GtuType objectType = getGtuType("OBSTACLE");
        Length dcasSensorRange = this.sensorRange != null ? this.sensorRange : Dcas.SENSOR_RANGE.getDefaultValue();

        List<Condition> conditions = getConditions();
        Throw.when(conditions.size() > ROADS, IllegalArgumentException.class,
                "There are %d conditions, but only %d roads. Use fewer --speeds, --distances or --egoTypes.", conditions.size(),
                ROADS);

        this.monitor = new EgoMonitor(sim, "Static object (" + this.mode + ")", Path.of(this.outputDir));
        StringBuilder overview = new StringBuilder(
                String.format(Locale.ROOT, "%nStaticObject %s: %d conditions, road R1 is at the top%n", this.mode,
                        conditions.size()));
        for (int i = 0; i < conditions.size(); i++)
        {
            Condition condition = conditions.get(i);
            CrossSectionLink road = (CrossSectionLink) network.getLink("R" + (i + 1)).orElseThrow();
            Lane lane = road.getLanes().get(0);
            GtuType egoType = getGtuType(condition.egoType());
            Speed speed = new Speed(condition.speed(), SpeedUnit.KM_PER_HOUR);

            // every ego vehicle gets the same simulated driver: restart the random stream before its parameters are drawn, and
            // draw them with a new model, as distributions keep a state of their own (a normal distribution draws two values at
            // once and keeps the second for its next draw), with which restarting the stream alone gives alternating drivers
            stream.setSeed(getSeed());
            LaneBasedGtuCharacteristics egoCharacteristics = ModelSetup
                    .createCharacteristicsGenerator(xmlParser, definitions, streams,
                            ModelSetup.createLmrsFactory(network, definitions, scenarioDcasSettings))
                    .draw(road.getStartNode(), road.getEndNode(), new Category(categorization, egoType), stream);
            // desired speed (which DCAS takes as its set speed) is the speed limit times FSPEED: drive at the condition speed
            // (FSPEED is the base value of behavioral adaptation, which lowers the desired speed only under high task demand)
            double fSpeed = speed.si / lane.getSpeedLimit().orElseThrow().speed().si;
            LaneBasedGtu ego = TestBench.spawn(condition.id(), egoCharacteristics, network,
                    new LanePosition(lane, EGO_START), speed,
                    (parameters) -> parameters.setParameter(ParameterTypes.FSPEED, fSpeed));

            boolean dcas = egoType.isOfType(dcasType);
            Length detectionRange = dcas ? dcasSensorRange : ego.getParameters().getParameter(ParameterTypes.LOOKAHEAD);
            EgoMonitor.Ego monitoredEgo =
                    this.monitor.addEgo(ego, lane, condition.attributes(this.mode, this.objectPosition), detectionRange);

            LaneBasedGtuCharacteristics objectCharacteristics = objectGenerator.draw(road.getStartNode(), road.getEndNode(),
                    new Category(categorization, objectType), stream);
            String objectId = "object-" + condition.id();
            if (this.mode.equals(Mode.PRESENT))
            {
                Throw.when(this.objectPosition.le(ego.getPosition(lane, ego.getFront()))
                        || this.objectPosition.plus(objectCharacteristics.getLength()).gt(lane.getLength()),
                        IllegalArgumentException.class,
                        "Object position %s is not on the road between the front of the ego vehicle and the road end (%s).",
                        this.objectPosition, lane.getLength());
                monitoredEgo.setObject(
                        TestBench.spawnStaticObject(objectId, objectCharacteristics, network, lane, this.objectPosition));
                overview.append(String.format(Locale.ROOT, "  %-4s %-9s %-5s at %3.0f km/h, object at %.0f m (%s %.0f m)%n",
                        road.getId(), condition.id(), condition.egoType(), condition.speed(), this.objectPosition.si,
                        dcas ? "DCAS sensor range" : "driver look-ahead", detectionRange.si));
            }
            else
            {
                Length distance = Length.ofSI(condition.distance());
                // the ego vehicle drives at constant speed until the object appears
                Length objectFront = ego.getPosition(lane, ego.getFront()).plus(Length.ofSI(speed.si * this.appearTime.si))
                        .plus(distance).plus(objectCharacteristics.getLength());
                Throw.when(objectFront.gt(lane.getLength()), IllegalArgumentException.class,
                        "Condition %s: the object would appear beyond the end of the road (%s). Use a shorter --appearTime.",
                        condition.id(), lane.getLength());
                sim.scheduleEventAbs(this.appearTime, () ->
                {
                    try
                    {
                        Length egoFront = ego.getPosition(lane, ego.getFront());
                        monitoredEgo.setObject(TestBench.spawnStaticObject(objectId, objectCharacteristics, network, lane,
                                egoFront.plus(distance)));
                    }
                    catch (GtuException | NetworkException ex)
                    {
                        throw new OtsRuntimeException("Unable to place object " + objectId, ex);
                    }
                });
                overview.append(String.format(Locale.ROOT, "  %-4s %-9s %-5s at %3.0f km/h, object appears %.0f m ahead at "
                        + "t = %.1f s (TTC %.1f s)%n", road.getId(), condition.id(), condition.egoType(), condition.speed(),
                        distance.si, this.appearTime.si, distance.si / speed.si));
            }
        }
        System.out.println(overview);
        this.monitor.start();
        return network;
    }

    /**
     * Returns the GTU type with given id.
     * @param id id
     * @return GTU type with given id
     * @throws IllegalArgumentException when the GTU type is not defined
     */
    private GtuType getGtuType(final String id)
    {
        Throw.when(!this.gtuTypes.containsKey(id), IllegalArgumentException.class, "GTU type %s is not defined, use one of %s.",
                id, this.gtuTypes.keySet());
        return this.gtuTypes.get(id);
    }

    /**
     * Returns all test conditions: ego types x speeds (x distances in mode SUDDEN).
     * @return test conditions
     */
    private List<Condition> getConditions()
    {
        boolean present = this.mode.equals(Mode.PRESENT);
        double[] egoSpeeds = this.speeds != null ? this.speeds : (present ? PRESENT_SPEEDS : SUDDEN_SPEEDS);
        String[] types = this.egoTypes != null ? this.egoTypes : (present ? PRESENT_EGO_TYPES : SUDDEN_EGO_TYPES);
        List<Condition> conditions = new ArrayList<>();
        for (String egoType : types)
        {
            for (double speed : egoSpeeds)
            {
                if (this.mode.equals(Mode.PRESENT))
                {
                    conditions.add(new Condition(egoType.trim(), speed, Double.NaN));
                }
                else
                {
                    for (double distance : this.distances)
                    {
                        conditions.add(new Condition(egoType.trim(), speed, distance));
                    }
                }
            }
        }
        return conditions;
    }

    /**
     * Mode of the scenario.
     */
    public enum Mode
    {
        /** The object is on the road from the start. */
        PRESENT,

        /** The object appears suddenly ahead of the ego vehicle. */
        SUDDEN;
    }

    /**
     * Test condition.
     * @param egoType ego GTU type id
     * @param speed ego speed [km/h]
     * @param distance distance at which the object appears [m], NaN if not applicable
     */
    private record Condition(String egoType, double speed, double distance)
    {

        /**
         * Returns a short id, e.g. D100-75 for DCAS1 at 100km/h with the object appearing at 75m, or M120 for a manual driver
         * (CAR) at 120km/h.
         * @return short id
         */
        String id()
        {
            String prefix = switch (this.egoType)
            {
                case "DCAS1" -> "D";
                case "CAR" -> "M";
                default -> this.egoType + "-";
            };
            String id = prefix + format(this.speed);
            return Double.isNaN(this.distance) ? id : id + "-" + format(this.distance);
        }

        /**
         * Returns the attributes of this condition, as written to the summary.
         * @param mode mode
         * @param objectPosition object position (mode PRESENT)
         * @return attributes of this condition
         */
        Map<String, Object> attributes(final Mode mode, final Length objectPosition)
        {
            Map<String, Object> attributes = new LinkedHashMap<>();
            attributes.put("condition", id());
            attributes.put("mode", mode);
            attributes.put("ego_type", this.egoType);
            attributes.put("speed_kmh", format(this.speed));
            attributes.put("appear_distance_m", Double.isNaN(this.distance) ? "" : format(this.distance));
            attributes.put("object_position_m", mode.equals(Mode.PRESENT) ? format(objectPosition.si) : "");
            return attributes;
        }

        /**
         * Formats a number without unnecessary decimals.
         * @param value value
         * @return formatted value
         */
        private static String format(final double value)
        {
            return value == Math.rint(value) ? String.format(Locale.ROOT, "%.0f", value)
                    : String.format(Locale.ROOT, "%.1f", value);
        }

    }

}
