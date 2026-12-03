package org.opentrafficsim.dcas.scenario;

import java.io.ByteArrayInputStream;
import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.math.BigDecimal;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Locale;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import javax.xml.parsers.DocumentBuilderFactory;
import javax.xml.transform.TransformerFactory;
import javax.xml.transform.dom.DOMSource;
import javax.xml.transform.stream.StreamResult;

import org.djunits.unit.DurationUnit;
import org.djunits.unit.FrequencyUnit;
import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Frequency;
import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.vector.DurationVector;
import org.djunits.value.vdouble.vector.FrequencyVector;
import org.djutils.cli.CliUtil;
import org.djutils.exceptions.Throw;
import org.djutils.immutablecollections.ImmutableMap;
import org.djutils.io.ResourceResolver;
import org.opentrafficsim.core.definitions.Definitions;
import org.opentrafficsim.core.dsol.OtsSimulatorInterface;
import org.opentrafficsim.core.gtu.GtuType;
import org.opentrafficsim.core.network.Node;
import org.opentrafficsim.dcas.scenario.tools.ModelSetup;
import org.opentrafficsim.dcas.scenario.tools.ScenarioColorer;
import org.opentrafficsim.dcas.scenario.tools.ScenarioUtil;
import org.opentrafficsim.dcas.scenario.tools.WeavingColorer;
import org.opentrafficsim.dcas.scenario.tools.WeavingMonitor;
import org.opentrafficsim.dcas.tactical.Dcas;
import org.opentrafficsim.road.network.CrossSectionLink;
import org.opentrafficsim.road.network.RoadNetwork;
import org.opentrafficsim.road.network.factory.xml.parser.XmlParser;
import org.opentrafficsim.road.od.Categorization;
import org.opentrafficsim.road.od.Category;
import org.opentrafficsim.road.od.Interpolation;
import org.opentrafficsim.road.od.OdMatrix;
import org.opentrafficsim.swing.gui.OtsSimulationPanelDecorator;
import org.opentrafficsim.swing.script.AbstractSimulationScript;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.NodeList;

import picocli.CommandLine.Option;

/**
 * Weaving scenario: mixed traffic of human drivers, DCAS vehicles and trucks on a 3-lane highway (100 km/h) with a weaving
 * section. An on-ramp continues as an auxiliary lane, which leaves the highway again as an off-ramp at the end of the weaving
 * section ({@code --weavingLength}, 600 m by default). Traffic from the on-ramp to the highway has to leave the auxiliary lane
 * within the weaving section, and traffic from the highway to the off-ramp has to enter it, so these flows cross each other.
 * <p>
 * Demand is constant: {@code --demand} on the highway, of which a fraction {@code --fExit} takes the off-ramp, and
 * {@code --rampDemand} on the on-ramp, of which a fraction {@code --fRampExit} takes the off-ramp (ramp to ramp). Of all
 * vehicles a fraction {@code --fTruck} are trucks, and of the cars a fraction {@code --fDcas} has DCAS. DCAS changes lane for
 * the weaving itself if it can change lane ({@code --lcDcas}), and requests a Transition Of Control (TOC) when the lane change
 * is not done in time (see {@code DcasFunctionInfrastructure}). The network is {@code weaving.xml}.
 * <p>
 * The {@link WeavingMonitor} prints minimum risk maneuvers, collisions and vehicles removed before the end of the network as
 * they happen, and summarizes traffic and DCAS behavior per movement (highway or on-ramp, to highway or off-ramp) at the end of
 * the simulation (900s by default). All data is written to {@code --outputDir}. A vehicle that collides is removed from the
 * simulation. All randomness depends on {@code --seed}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class Weaving extends AbstractSimulationScript
{

    /** Simulation time if not specified on the command line. */
    private static final String DEFAULT_SIMULATION_TIME = "900s";

    /** Network. */
    private static final String NETWORK = "/resources/xml/weaving.xml";

    /** Namespace of OTS XML. */
    private static final String OTS_NAMESPACE = "http://www.opentrafficsim.org/ots";

    /** Length of the weaving section in the network file [m]. */
    private static final double NETWORK_WEAVING_LENGTH = 600.0;

    /** Nodes at and downstream of the end of the weaving section, which are moved along x for another weaving length. */
    private static final Set<String> DOWNSTREAM_NODES = Set.of("C", "D", "RAMP_OUT_CURVE", "RAMP_OUT");

    /** Coordinate in the network file, e.g. "(2600,0)". */
    private static final Pattern COORDINATE = Pattern.compile("\\(\\s*([-+0-9.eE]+)\\s*,\\s*([-+0-9.eE]+)\\s*\\)");

    /** Highway demand. */
    @Option(names = "--demand", description = "Highway demand upstream of the weaving section, all lanes together",
            defaultValue = "3600/h")
    private Frequency demand;

    /** On-ramp demand. */
    @Option(names = "--rampDemand", description = "On-ramp demand", defaultValue = "900/h")
    private Frequency rampDemand;

    /** Fraction of highway traffic that takes the off-ramp. */
    @Option(names = "--fExit", description = "Fraction of highway traffic that takes the off-ramp: 0 <= fExit <= 1",
            defaultValue = "0.2")
    private double fExit;

    /** Fraction of on-ramp traffic that takes the off-ramp. */
    @Option(names = "--fRampExit",
            description = "Fraction of on-ramp traffic that takes the off-ramp (ramp to ramp): 0 <= fRampExit <= 1",
            defaultValue = "0.1")
    private double fRampExit;

    /** Fraction of cars with DCAS. */
    @Option(names = "--fDcas", description = "Fraction of cars with DCAS: 0 <= fDcas <= 1", defaultValue = "0.4")
    private double fDcas;

    /** Truck fraction. */
    @Option(names = "--fTruck", description = "Truck fraction: 0 <= fTruck <= 1", defaultValue = "0.1")
    private double fTruck;

    /** Length of the weaving section. */
    @Option(names = "--weavingLength", description = "Length of the weaving section, from the end of the on-ramp to the start "
            + "of the off-ramp: 100m to 5000m", defaultValue = "600m")
    private Length weavingLength;

    /** Whether DCAS can change lane, {@code null} for the default in assumptions.json. */
    @Option(names = "--lcDcas", arity = "1", description = "Whether DCAS can change lane (true or false), if not the driver has "
            + "to take over for the weaving (default as in assumptions.json)")
    private Boolean lcDcas;

    /** Output directory. */
    @Option(names = "--outputDir", description = "Output directory for vehicles.csv, events.csv and summary.txt",
            defaultValue = "output/weaving")
    private String outputDir;

    /** GTU types mapped from ID to object. */
    private ImmutableMap<String, GtuType> gtuTypes;

    /** Monitor. */
    private WeavingMonitor monitor;

    /**
     * Constructor.
     */
    protected Weaving()
    {
        super("Weaving", "Mixed traffic with DCAS on a 3-lane highway with a weaving section between an on-ramp and an "
                + "off-ramp");
    }

    /**
     * Main method.
     * @param args String[] command line arguments
     * @throws Exception any exception
     */
    public static void main(final String[] args) throws Exception
    {
        Weaving scenario = new Weaving();
        CliUtil.execute(scenario, ScenarioUtil.withDefaultSimulationTime(args, DEFAULT_SIMULATION_TIME));
        scenario.start();
    }

    @Override
    public void check() throws Exception
    {
        super.check();
        Throw.when(this.demand.si < 0.0 || this.rampDemand.si < 0.0, IllegalArgumentException.class,
                "demand and rampDemand should be >= 0.");
        Throw.when(this.demand.si + this.rampDemand.si <= 0.0, IllegalArgumentException.class,
                "demand and rampDemand should not both be 0.");
        checkFraction(this.fExit, "fExit");
        checkFraction(this.fRampExit, "fRampExit");
        checkFraction(this.fDcas, "fDcas");
        checkFraction(this.fTruck, "fTruck");
        Throw.when(this.weavingLength.si < 100.0 || this.weavingLength.si > 5000.0, IllegalArgumentException.class,
                "weavingLength should be in [100m, 5000m].");
    }

    /**
     * Checks that a fraction is in [0, 1].
     * @param fraction fraction
     * @param name name of the option
     * @throws IllegalArgumentException when the fraction is not in [0, 1]
     */
    private static void checkFraction(final double fraction, final String name)
    {
        Throw.when(fraction < 0.0 || fraction > 1.0, IllegalArgumentException.class, "%s should be in [0, 1].", name);
    }

    @Override
    protected OtsSimulationPanelDecorator getDecorator()
    {
        return ModelSetup.getDecorator(this.gtuTypes,
                new ScenarioColorer("DCAS state (weaving)").setCollided(this.monitor::isCollided)
                        .setTrucks(this.gtuTypes.get("TRUCK")),
                WeavingColorer.byMovement(this.monitor));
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
        RoadNetwork network = new RoadNetwork("Weaving", sim);
        XmlParser xmlParser = new XmlParser(network).setStream(networkWithWeavingLength());
        Definitions definitions = xmlParser.build().definitions();
        this.gtuTypes = definitions.getAll(GtuType.class);
        CrossSectionLink weavingLink = link(network, "B-C");
        Throw.when(Math.abs(weavingLink.getLength().si - this.weavingLength.si) > 0.01, IllegalStateException.class,
                "Weaving section B-C is %.2f m instead of %.2f m, check the nodes in %s.", weavingLink.getLength().si,
                this.weavingLength.si, NETWORK);

        Node highwayIn = node(network, "A");
        Node rampIn = node(network, "RAMP_IN");
        Node highwayOut = node(network, "D");
        Node rampOut = node(network, "RAMP_OUT");

        // monitor, before any GTU is generated so the collision detector sees all GTUs
        String title = String.format(Locale.ROOT, "Weaving section of %.0f m: highway %.0f veh/h (%.0f%% to off-ramp), on-ramp "
                + "%.0f veh/h (%.0f%% to off-ramp), %.0f%% of cars with DCAS%s, %.0f%% trucks, seed %d",
                this.weavingLength.si, this.demand.si * 3600.0, this.fExit * 100.0, this.rampDemand.si * 3600.0,
                this.fRampExit * 100.0, this.fDcas * 100.0,
                this.lcDcas == null ? "" : (this.lcDcas ? " (lane change able)" : " (not lane change able)"),
                this.fTruck * 100.0, getSeed());
        this.monitor = new WeavingMonitor(network, weavingLink, highwayIn, rampIn, highwayOut, rampOut, title,
                Path.of(this.outputDir));

        // traffic: constant demand of cars, DCAS cars and trucks, from the highway and on-ramp, to the highway and off-ramp
        Categorization categorization = new Categorization("categorization", GtuType.class);
        // note: OdMatrix checks contains(null), which List.of(...) does not support
        OdMatrix odMatrix = new OdMatrix("od", Arrays.asList(highwayIn, rampIn), Arrays.asList(highwayOut, rampOut),
                categorization, new DurationVector(new double[] {0.0, 24.0}, DurationUnit.HOUR), Interpolation.STEPWISE);
        putDemand(odMatrix, categorization, highwayIn, highwayOut, this.demand.si * (1.0 - this.fExit));
        putDemand(odMatrix, categorization, highwayIn, rampOut, this.demand.si * this.fExit);
        putDemand(odMatrix, categorization, rampIn, highwayOut, this.rampDemand.si * (1.0 - this.fRampExit));
        putDemand(odMatrix, categorization, rampIn, rampOut, this.rampDemand.si * this.fRampExit);
        ModelSetup.applyOd(network, xmlParser, definitions, odMatrix, (settings) ->
        {
            if (this.lcDcas != null)
            {
                settings.addParameter(Dcas.LC_DCAS, this.lcDcas);
            }
        });

        System.out.println(String.format(Locale.ROOT, "%n%s%n", title));
        this.monitor.start();
        // summary just before the end of the simulation, so also when it runs in the GUI
        sim.scheduleEventRel(getSimulationTime().minus(Duration.ofSI(0.01)), this.monitor::finish);
        return network;
    }

    /**
     * Adds constant demand from origin to destination, split in cars, DCAS cars and trucks.
     * @param odMatrix OD matrix
     * @param categorization categorization (by GTU type)
     * @param origin origin
     * @param destination destination
     * @param demand demand [veh/s]
     */
    private void putDemand(final OdMatrix odMatrix, final Categorization categorization, final Node origin,
            final Node destination, final double demand)
    {
        if (demand <= 0.0)
        {
            return;
        }
        FrequencyVector demandVector = new FrequencyVector(new double[] {demand, demand}, FrequencyUnit.SI);
        double[] fractions = {(1.0 - this.fTruck) * (1.0 - this.fDcas), (1.0 - this.fTruck) * this.fDcas, this.fTruck};
        String[] types = {"CAR", "DCAS1", "TRUCK"};
        for (int i = 0; i < types.length; i++)
        {
            if (fractions[i] > 0.0)
            {
                odMatrix.putDemandVector(origin, destination, new Category(categorization, getGtuType(types[i])),
                        demandVector, fractions[i]);
            }
        }
    }

    /**
     * Returns the network XML, with the nodes at and downstream of the end of the weaving section moved along x such that the
     * weaving section has the length of {@code --weavingLength}.
     * @return network XML
     * @throws Exception when the XML cannot be read, or does not have the expected nodes
     */
    private InputStream networkWithWeavingLength() throws Exception
    {
        DocumentBuilderFactory factory = DocumentBuilderFactory.newInstance();
        factory.setNamespaceAware(true); // XInclude is not processed here, but by the XmlParser
        Document document;
        try (InputStream stream = ResourceResolver.resolve(NETWORK).openStream())
        {
            document = factory.newDocumentBuilder().parse(stream);
        }
        double shift = this.weavingLength.si - NETWORK_WEAVING_LENGTH;
        NodeList nodes = document.getElementsByTagNameNS(OTS_NAMESPACE, "Node");
        int moved = 0;
        for (int i = 0; i < nodes.getLength(); i++)
        {
            Element node = (Element) nodes.item(i);
            if (DOWNSTREAM_NODES.contains(node.getAttribute("Id")))
            {
                Matcher coordinate = COORDINATE.matcher(node.getAttribute("Coordinate"));
                Throw.when(!coordinate.matches(), IllegalStateException.class, "Unexpected coordinate %s of node %s in %s.",
                        node.getAttribute("Coordinate"), node.getAttribute("Id"), NETWORK);
                double x = Double.parseDouble(coordinate.group(1)) + shift;
                node.setAttribute("Coordinate",
                        "(" + BigDecimal.valueOf(x).stripTrailingZeros().toPlainString() + "," + coordinate.group(2) + ")");
                moved++;
            }
        }
        Throw.when(moved != DOWNSTREAM_NODES.size(), IllegalStateException.class, "Nodes %s expected in %s.", DOWNSTREAM_NODES,
                NETWORK);
        ByteArrayOutputStream xml = new ByteArrayOutputStream();
        TransformerFactory.newInstance().newTransformer().transform(new DOMSource(document), new StreamResult(xml));
        return new ByteArrayInputStream(xml.toByteArray());
    }

    /**
     * Returns the link with given id.
     * @param network network
     * @param id id
     * @return link with given id
     * @throws IllegalStateException when the link is not in the network
     */
    private static CrossSectionLink link(final RoadNetwork network, final String id)
    {
        return (CrossSectionLink) network.getLink(id)
                .orElseThrow(() -> new IllegalStateException("Link " + id + " not found in " + NETWORK));
    }

    /**
     * Returns the node with given id.
     * @param network network
     * @param id id
     * @return node with given id
     * @throws IllegalStateException when the node is not in the network
     */
    private static Node node(final RoadNetwork network, final String id)
    {
        return network.getNode(id).orElseThrow(() -> new IllegalStateException("Node " + id + " not found in " + NETWORK));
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

}
