package org.opentrafficsim.dcas.scenario.tools;

import java.awt.Color;
import java.util.List;

import org.opentrafficsim.animation.colorer.LegendColorer;
import org.opentrafficsim.core.gtu.Gtu;

/**
 * Colorer for the weaving scenario by movement through the weaving section ({@link #byMovement}). Vehicles that collided are
 * magenta, as in {@code ScenarioColorer}, which colors this scenario by DCAS state.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public final class WeavingColorer implements LegendColorer<Gtu>
{

    /** Vehicle that collided. */
    private static final Color COLLISION = Color.MAGENTA;

    /** From the highway to the highway. */
    private static final Color HIGHWAY_TO_HIGHWAY = new Color(190, 190, 190);

    /** From the highway to the off-ramp. */
    private static final Color HIGHWAY_TO_RAMP = new Color(255, 140, 0);

    /** From the on-ramp to the highway. */
    private static final Color RAMP_TO_HIGHWAY = new Color(30, 144, 255);

    /** From the on-ramp to the off-ramp. */
    private static final Color RAMP_TO_RAMP = new Color(255, 215, 0);

    /** Movement not known. */
    private static final Color UNKNOWN = Color.BLACK;

    /** Legend. */
    private static final List<LegendEntry> LEGEND = List.of(
            new LegendEntry(HIGHWAY_TO_HIGHWAY, "highway -> highway", "from the highway to the highway"),
            new LegendEntry(HIGHWAY_TO_RAMP, "highway -> off-ramp",
                    "from the highway to the off-ramp, enters the auxiliary lane"),
            new LegendEntry(RAMP_TO_HIGHWAY, "on-ramp -> highway",
                    "from the on-ramp to the highway, leaves the auxiliary lane"),
            new LegendEntry(RAMP_TO_RAMP, "on-ramp -> off-ramp", "from the on-ramp to the off-ramp"),
            new LegendEntry(COLLISION, "collision", "vehicle that collided"));

    /** Monitor. */
    private final WeavingMonitor monitor;

    /**
     * Constructor.
     * @param monitor monitor
     */
    private WeavingColorer(final WeavingMonitor monitor)
    {
        this.monitor = monitor;
    }

    /**
     * Returns a colorer by movement through the weaving section.
     * @param monitor monitor
     * @return colorer by movement through the weaving section
     */
    public static WeavingColorer byMovement(final WeavingMonitor monitor)
    {
        return new WeavingColorer(monitor);
    }

    @Override
    public Color getColor(final Gtu gtu)
    {
        if (this.monitor.isCollided(gtu))
        {
            return COLLISION;
        }
        return switch (this.monitor.getMovement(gtu))
        {
            case HIGHWAY_TO_HIGHWAY -> HIGHWAY_TO_HIGHWAY;
            case HIGHWAY_TO_RAMP -> HIGHWAY_TO_RAMP;
            case RAMP_TO_HIGHWAY -> RAMP_TO_HIGHWAY;
            case RAMP_TO_RAMP -> RAMP_TO_RAMP;
            case UNKNOWN -> UNKNOWN;
        };
    }

    @Override
    public List<LegendEntry> getLegend()
    {
        return LEGEND;
    }

    @Override
    public String getName()
    {
        return "Weaving movement";
    }

}
