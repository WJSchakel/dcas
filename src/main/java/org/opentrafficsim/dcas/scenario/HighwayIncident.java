package org.opentrafficsim.dcas.scenario;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Optional;

import org.djunits.unit.DurationUnit;
import org.djunits.unit.FrequencyUnit;
import org.djunits.value.vdouble.scalar.Acceleration;
import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Frequency;
import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.vector.DurationVector;
import org.djunits.value.vdouble.vector.FrequencyVector;
import org.djutils.cli.CliUtil;
import org.djutils.exceptions.Throw;
import org.djutils.immutablecollections.ImmutableMap;
import org.opentrafficsim.base.OtsRuntimeException;
import org.opentrafficsim.core.definitions.Definitions;
import org.opentrafficsim.core.dsol.OtsSimulatorInterface;
import org.opentrafficsim.core.gtu.GtuCharacteristics;
import org.opentrafficsim.core.gtu.GtuException;
import org.opentrafficsim.core.gtu.GtuType;
import org.opentrafficsim.core.gtu.RelativePosition;
import org.opentrafficsim.core.network.NetworkException;
import org.opentrafficsim.core.network.Node;
import org.opentrafficsim.dcas.scenario.tools.ModelSetup;
import org.opentrafficsim.dcas.scenario.tools.ScenarioColorer;
import org.opentrafficsim.dcas.scenario.tools.ScenarioUtil;
import org.opentrafficsim.dcas.scenario.tools.TestBench;
import org.opentrafficsim.dcas.scenario.tools.TrafficMonitor;
import org.opentrafficsim.dcas.scenario.tools.TrafficMonitor.CollisionHandling;
import org.opentrafficsim.dcas.tactical.EmergencyStop;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.generator.characteristics.LaneBasedGtuCharacteristics;
import org.opentrafficsim.road.gtu.generator.characteristics.LaneBasedGtuCharacteristicsGeneratorOd;
import org.opentrafficsim.road.network.CrossSectionLink;
import org.opentrafficsim.road.network.Lane;
import org.opentrafficsim.road.network.RoadNetwork;
import org.opentrafficsim.road.network.factory.xml.parser.XmlParser;
import org.opentrafficsim.road.od.Categorization;
import org.opentrafficsim.road.od.Category;
import org.opentrafficsim.road.od.Interpolation;
import org.opentrafficsim.road.od.OdMatrix;
import org.opentrafficsim.swing.gui.OtsSimulationPanelDecorator;
import org.opentrafficsim.swing.script.AbstractSimulationScript;

import nl.tudelft.simulation.dsol.experiment.StreamInformation;
import nl.tudelft.simulation.jstats.streams.StreamInterface;
import picocli.CommandLine.Option;

/**
 * Highway incident scenario: mixed traffic of human drivers, DCAS vehicles and trucks on a 3-lane highway of 5 km, in which an
 * incident blocks a lane.
 * <ul>
 * <li>{@code --event PRESENT}: a stopped vehicle (e.g. broken down) is in the lane from the start.</li>
 * <li>{@code --event BRAKE}: a random vehicle suddenly brakes hard to a stand-still, and stays there with hazard lights on.</li>
 * <li>{@code --event DROP}: an object (2.0m x 1.2m by default) suddenly drops on the road from the back of a random vehicle.
 * </li>
 * </ul>
 * The lane is the middle lane by default ({@code --lane}). For BRAKE and DROP the moment, the vehicle (between
 * {@code --zoneStart} and {@code --zoneEnd}), its deceleration and the drop distance are random. All randomness, including the
 * traffic, depends on {@code --seed}. There is exactly one incident per run, and only the incident vehicle is ordered to stop:
 * a vehicle that collides is removed from the simulation, so a collision never becomes a second incident elsewhere on the road
 * ({@code --onCollision STOP} lets both vehicles stop instead, allowing pile-ups). The incident, collisions and minimum risk
 * maneuvers are printed as they happen; together with DCAS takeover requests and takeovers they are summarized at the end of
 * the simulation (600s by default) and written to {@code --outputDir}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class HighwayIncident extends AbstractSimulationScript
{

    /** Simulation time if not specified on the command line. */
    private static final String DEFAULT_SIMULATION_TIME = "600s";

    /** Number of attempts (one per second) to find a suitable vehicle for the incident. */
    private static final int MAX_ATTEMPTS = 60;

    /** Minimum speed of the vehicle that brakes, or that an object drops from [m/s]. */
    private static final double MIN_SPEED = 10.0;

    /** Range of the distance between the vehicle and the object it drops [m]. */
    private static final double[] DROP_DISTANCE = {0.5, 2.0};

    /** Minimum space between the dropped object and the next vehicle behind it [m]. */
    private static final double DROP_SPACE = 5.0;

    /**
     * Maximum deviation from the lane center of a vehicle that is not changing lane [m]. With the lane bookkeeping of the OD
     * (START) a vehicle is on its target lane during the entire lane change, with a lateral deviation from its center.
     */
    private static final double MAX_DEVIATION = 0.5;

    /** Incident. */
    @Option(names = "--event", description = "PRESENT: stopped vehicle in the lane from the start; BRAKE: a random vehicle "
            + "brakes to a stand-still; DROP: an object drops from a random vehicle", defaultValue = "BRAKE")
    private Incident event;

    /** Lane of the incident. */
    @Option(names = "--lane", description = "Lane of the incident: LEFT, MIDDLE, RIGHT or RANDOM", defaultValue = "MIDDLE")
    private LaneChoice lane;

    /** Demand. */
    @Option(names = "--demand", description = "Demand on all lanes together", defaultValue = "3600/h")
    private Frequency demand;

    /** Fraction of cars with DCAS. */
    @Option(names = "--fDcas", description = "Fraction of cars with DCAS: 0 <= fDcas <= 1", defaultValue = "0.4")
    private double fDcas;

    /** Truck fraction. */
    @Option(names = "--fTruck", description = "Truck fraction: 0 <= fTruck <= 1", defaultValue = "0.1")
    private double fTruck;

    /** Earliest time of the incident. */
    @Option(names = "--eventStart", description = "BRAKE/DROP: earliest time of the incident", defaultValue = "150s")
    private Duration eventStart;

    /** Latest time of the incident. */
    @Option(names = "--eventEnd", description = "BRAKE/DROP: latest time of the incident", defaultValue = "210s")
    private Duration eventEnd;

    /** Start of the zone in which the vehicle of the incident is chosen. */
    @Option(names = "--zoneStart", description = "BRAKE/DROP: start of the zone in which the vehicle is chosen",
            defaultValue = "2000m")
    private Length zoneStart;

    /** End of the zone in which the vehicle of the incident is chosen. */
    @Option(names = "--zoneEnd", description = "BRAKE/DROP: end of the zone in which the vehicle is chosen",
            defaultValue = "3500m")
    private Length zoneEnd;

    /** Position of the stopped vehicle. */
    @Option(names = "--objectPosition", description = "PRESENT: position of the rear of the stopped vehicle",
            defaultValue = "3000m")
    private Length objectPosition;

    /** Minimum deceleration of the vehicle that brakes. */
    @Option(names = "--decelerationMin", description = "BRAKE: minimum deceleration in m/s2", defaultValue = "6.0")
    private double decelerationMin;

    /** Maximum deceleration of the vehicle that brakes. */
    @Option(names = "--decelerationMax", description = "BRAKE: maximum deceleration in m/s2", defaultValue = "8.0")
    private double decelerationMax;

    /** Types of vehicles from which an object can drop. */
    @Option(names = "--dropFrom", split = ",", description = "DROP: types of vehicles the object can drop from, e.g. VEHICLE "
            + "(any), TRUCK, CAR (includes DCAS), DCAS", defaultValue = "VEHICLE")
    private String[] dropFrom;

    /** What happens with vehicles that collide. */
    @Option(names = "--onCollision", description = "REMOVE: a vehicle that collides is removed, so no new blockage appears "
            + "elsewhere; STOP: both vehicles stop and stay (pile-ups)", defaultValue = "REMOVE")
    private CollisionHandling onCollision;

    /** Length of the dropped object. */
    @Option(names = "--debrisLength", description = "DROP: length of the dropped object (default as in gtu_templates.xml)")
    private Length debrisLength;

    /** Width of the dropped object. */
    @Option(names = "--debrisWidth", description = "DROP: width of the dropped object (default as in gtu_templates.xml)")
    private Length debrisWidth;

    /** Output directory. */
    @Option(names = "--outputDir", description = "Output directory for events.csv", defaultValue = "output/highway-incident")
    private String outputDir;

    /** GTU types mapped from ID to object. */
    private ImmutableMap<String, GtuType> gtuTypes;

    /** Highway link. */
    private CrossSectionLink highway;

    /** Random stream for the incident. */
    private StreamInterface random;

    /** Characteristics of a stopped vehicle (PRESENT). */
    private LaneBasedGtuCharacteristics stoppedVehicleCharacteristics;

    /** Characteristics of a dropped object (DROP). */
    private LaneBasedGtuCharacteristics debrisCharacteristics;

    /** Traffic monitor. */
    private TrafficMonitor monitor;

    /**
     * Constructor.
     */
    protected HighwayIncident()
    {
        super("HighwayIncident", "Mixed traffic with DCAS on a 3-lane highway, with a stopped vehicle, a vehicle that suddenly "
                + "brakes to a stop, or an object that drops from a vehicle");
    }

    /**
     * Main method.
     * @param args String[] command line arguments
     * @throws Exception any exception
     */
    public static void main(final String[] args) throws Exception
    {
        HighwayIncident scenario = new HighwayIncident();
        CliUtil.execute(scenario, ScenarioUtil.withDefaultSimulationTime(args, DEFAULT_SIMULATION_TIME));
        scenario.start();
    }

    @Override
    public void check() throws Exception
    {
        super.check();
        Throw.when(this.fDcas < 0.0 || this.fDcas > 1.0, IllegalArgumentException.class, "fDcas should be in [0, 1].");
        Throw.when(this.fTruck < 0.0 || this.fTruck > 1.0, IllegalArgumentException.class, "fTruck should be in [0, 1].");
        Throw.when(this.eventStart.gt(this.eventEnd), IllegalArgumentException.class, "eventStart should be <= eventEnd.");
        Throw.when(this.zoneStart.ge(this.zoneEnd), IllegalArgumentException.class, "zoneStart should be < zoneEnd.");
        Throw.when(this.decelerationMin <= 0.0 || this.decelerationMin > this.decelerationMax, IllegalArgumentException.class,
                "Decelerations should be positive, with decelerationMin <= decelerationMax.");
    }

    @Override
    protected OtsSimulationPanelDecorator getDecorator()
    {
        return ModelSetup.getDecorator(this.gtuTypes, new ScenarioColorer("DCAS scenario").setCollided(this.monitor::isCollided)
                .setObjects(this.monitor::isObject, "incident", "stopped vehicle, dropped object, or the vehicle that stops")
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
        RoadNetwork network = new RoadNetwork("HighwayIncident", sim);
        XmlParser xmlParser = new XmlParser(network).setResource("/resources/xml/highway3.xml");
        Definitions definitions = xmlParser.build().definitions();
        this.gtuTypes = definitions.getAll(GtuType.class);
        if (this.event.equals(Incident.DROP))
        {
            for (String id : this.dropFrom)
            {
                getGtuType(id.trim()); // fails now on an unknown type, rather than at the time of the incident
            }
        }
        this.highway = (CrossSectionLink) network.getLink("A-B").orElseThrow();
        StreamInformation streams = sim.getModel().getStreamInformation();
        this.random = streams.getStream("default");

        // monitor, before any GTU is generated so the collision detector sees all GTUs
        String title = String.format(Locale.ROOT, "Highway incident %s in lane %s, %.0f veh/h, %.0f%% of cars with DCAS, %.0f%%"
                + " trucks, seed %d", this.event, this.lane, this.demand.si * 3600.0, this.fDcas * 100.0, this.fTruck * 100.0,
                getSeed());
        this.monitor = new TrafficMonitor(network, title, Path.of(this.outputDir), this.onCollision);

        // traffic: constant demand of cars, DCAS cars and trucks
        Node nodeA = network.getNode("A").orElseThrow();
        Node nodeB = network.getNode("B").orElseThrow();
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
            // default DCAS settings
        });

        // objects of the incident, placed with a model (that is not used as objects never move)
        LaneBasedGtuCharacteristicsGeneratorOd objectGenerator = ModelSetup.createCharacteristicsGenerator(xmlParser,
                definitions, streams, ModelSetup.createLmrsFactory(network, definitions, (settings) ->
                {
                    // default DCAS settings
                }));
        StreamInterface generation = streams.getStream("generation");
        this.stoppedVehicleCharacteristics =
                objectGenerator.draw(nodeA, nodeB, new Category(categorization, getGtuType("OBSTACLE")), generation);
        this.debrisCharacteristics =
                objectGenerator.draw(nodeA, nodeB, new Category(categorization, getGtuType("DEBRIS")), generation);
        if (this.debrisLength != null || this.debrisWidth != null)
        {
            LaneBasedGtuCharacteristics c = this.debrisCharacteristics;
            Length length = this.debrisLength != null ? this.debrisLength : c.getLength();
            Length width = this.debrisWidth != null ? this.debrisWidth : c.getWidth();
            this.debrisCharacteristics = new LaneBasedGtuCharacteristics(
                    new GtuCharacteristics(c.getGtuType(), length, width, c.getMaximumSpeed(), c.getMaximumAcceleration(),
                            c.getMaximumDeceleration(), length.times(0.5)),
                    c.getStrategicalPlannerFactory(), c.getRoute(), c.getOrigin(), c.getDestination(), c.getVehicleModel());
        }

        // incident
        String when;
        if (this.event.equals(Incident.PRESENT))
        {
            Lane incidentLane = chooseLane();
            LaneBasedGtu stoppedVehicle = TestBench.spawnStaticObject("stopped-vehicle", this.stoppedVehicleCharacteristics,
                    network, incidentLane, this.objectPosition);
            this.monitor.setIncident(stoppedVehicle, String.format(Locale.ROOT, "stopped vehicle in lane %s at x = %.0f m",
                    incidentLane.getId(), this.objectPosition.si));
            when = "from the start";
        }
        else
        {
            double time = uniform(this.eventStart.si, this.eventEnd.si);
            sim.scheduleEventAbs(Duration.ofSI(time), () -> triggerIncident(network, 1));
            when = String.format(Locale.ROOT, "at t = %.1f s (random between %.0f and %.0f s), on a random vehicle between "
                    + "x = %.0f and %.0f m", time, this.eventStart.si, this.eventEnd.si, this.zoneStart.si, this.zoneEnd.si);
        }
        System.out.println(String.format(Locale.ROOT, "%n%s%nIncident %s.%n", title, when));
        this.monitor.start();
        return network;
    }

    /**
     * Starts the incident on a random suitable vehicle, or tries again 1s later if there is none.
     * @param network network
     * @param attempt attempt number
     */
    private void triggerIncident(final RoadNetwork network, final int attempt)
    {
        Lane incidentLane = chooseLane();
        List<LaneBasedGtu> candidates = getCandidates(incidentLane);
        if (candidates.isEmpty())
        {
            if (attempt < MAX_ATTEMPTS)
            {
                network.getSimulator().scheduleEventRel(Duration.ofSI(1.0), () -> triggerIncident(network, attempt + 1));
            }
            else
            {
                System.out.println("No incident: no suitable vehicle found in " + MAX_ATTEMPTS + " attempts.");
            }
            return;
        }
        LaneBasedGtu vehicle = candidates.get((int) (this.random.nextDouble() * candidates.size()));
        double x = vehicle.getPosition(incidentLane, vehicle.getFront()).si;
        try
        {
            if (this.event.equals(Incident.BRAKE))
            {
                double deceleration = uniform(this.decelerationMin, this.decelerationMax);
                ((EmergencyStop) vehicle.getTacticalPlanner()).startEmergencyStop(Acceleration.ofSI(deceleration));
                this.monitor.setIncident(vehicle,
                        String.format(Locale.ROOT, "vehicle %s (%s) brakes at %.1f m/s2 to a stand-still in lane %s at x = %.0f "
                                + "m, from %.0f km/h", vehicle.getId(), vehicle.getType().getId(), deceleration,
                                incidentLane.getId(), x, vehicle.getSpeed().si * 3.6));
            }
            else
            {
                double distance = uniform(DROP_DISTANCE[0], DROP_DISTANCE[1]);
                Length rear = vehicle.getPosition(incidentLane, vehicle.getRear());
                LaneBasedGtu debris = TestBench.spawnStaticObject("debris", this.debrisCharacteristics, network, incidentLane,
                        rear.minus(Length.ofSI(distance)).minus(this.debrisCharacteristics.getLength()));
                this.monitor.setIncident(debris,
                        String.format(Locale.ROOT, "an object drops from vehicle %s (%s) in lane %s at x = %.0f m, %.0f km/h",
                                vehicle.getId(), vehicle.getType().getId(), incidentLane.getId(), x,
                                vehicle.getSpeed().si * 3.6));
            }
        }
        catch (GtuException | NetworkException ex)
        {
            throw new OtsRuntimeException("Unable to start the incident.", ex);
        }
    }

    /**
     * Returns the vehicles on the lane that are suitable for the incident: in the zone, not changing lane, driving, and for DROP
     * of a matching type and with sufficient space behind.
     * @param incidentLane lane
     * @return vehicles on the lane that are suitable for the incident
     */
    private List<LaneBasedGtu> getCandidates(final Lane incidentLane)
    {
        List<LaneBasedGtu> candidates = new ArrayList<>();
        Duration now = incidentLane.getLink().getSimulator().getSimulatorTime();
        for (LaneBasedGtu gtu : incidentLane.getGtuList())
        {
            if (this.monitor.isObject(gtu) || this.monitor.isCollided(gtu)
                    || !(gtu.getTacticalPlanner() instanceof EmergencyStop) || gtu.getSpeed().si < MIN_SPEED
                    || !gtu.getLaneChangeDirection().isNone() || Math.abs(gtu.getDeviation().si) > MAX_DEVIATION)
            {
                continue;
            }
            double front = gtu.getPosition(incidentLane, gtu.getFront()).si;
            if (front < this.zoneStart.si || front > this.zoneEnd.si)
            {
                continue;
            }
            if (this.event.equals(Incident.DROP))
            {
                if (Arrays.stream(this.dropFrom).noneMatch((id) -> gtu.getType().isOfType(getGtuType(id.trim()))))
                {
                    continue;
                }
                Length rear = gtu.getPosition(incidentLane, gtu.getRear());
                Optional<LaneBasedGtu> follower = incidentLane.getGtuBehind(rear, RelativePosition.FRONT, now);
                if (follower.isPresent() && rear.si - follower.get().getPosition(incidentLane, follower.get().getFront())
                        .si < DROP_DISTANCE[1] + this.debrisCharacteristics.getLength().si + DROP_SPACE)
                {
                    continue;
                }
            }
            candidates.add(gtu);
        }
        return candidates;
    }

    /**
     * Returns the lane of the incident, a random lane if so chosen.
     * @return lane of the incident
     */
    private Lane chooseLane()
    {
        String id = this.lane.equals(LaneChoice.RANDOM) ? new String[] {"LEFT", "MIDDLE", "RIGHT"}[(int) (this.random
                .nextDouble() * 3.0)] : this.lane.name();
        return this.highway.getLanes().stream().filter((l) -> l.getId().equals(id)).findFirst().orElseThrow();
    }

    /**
     * Returns a uniformly distributed random value.
     * @param min minimum value
     * @param max maximum value
     * @return uniformly distributed random value
     */
    private double uniform(final double min, final double max)
    {
        return min + (max - min) * this.random.nextDouble();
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
     * Type of incident.
     */
    public enum Incident
    {
        /** A stopped vehicle is in the lane from the start. */
        PRESENT,

        /** A random vehicle suddenly brakes to a stand-still. */
        BRAKE,

        /** An object drops from a random vehicle. */
        DROP;
    }

    /**
     * Lane of the incident.
     */
    public enum LaneChoice
    {
        /** Left lane. */
        LEFT,

        /** Middle lane. */
        MIDDLE,

        /** Right lane. */
        RIGHT,

        /** Random lane. */
        RANDOM;
    }

}
