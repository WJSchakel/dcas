package org.opentrafficsim.dcas.scenario.tools;

import java.awt.Color;
import java.util.ArrayList;
import java.util.List;

import org.opentrafficsim.animation.Colors;
import org.opentrafficsim.animation.colorer.LegendColorer;
import org.opentrafficsim.core.gtu.Gtu;
import org.opentrafficsim.dcas.tactical.DcasTacticalPlanner;

/**
 * Colorer for the DCAS state.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class DcasStateColorer implements LegendColorer<Gtu>
{

    /** Off. */
    static final Color OFF = Colors.OTS_BLUE;

    /** On. */
    static final Color ON = Color.GREEN.darker();

    /** Transition Of Control request. */
    static final Color SYNC = Color.YELLOW;

    /** Transition Of Control request. */
    static final Color TOC = Color.ORANGE;

    /** Transition Of Control request, escalated. */
    static final Color TOC_ESC = Color.ORANGE.darker();

    /** Minimum Risk Maneuver - seek. */
    static final Color MRM_SEEK = Color.MAGENTA.darker();

    /** Minimum Risk Maneuver - next to shoulder. */
    static final Color MRM_NEXT_TO_SHOULDER = Color.MAGENTA;

    /** Minimum Risk Maneuver - stopping. */
    static final Color MRM_STOP = Color.RED;

    /** Not available. */
    static final Color NA = Color.WHITE;

    /** Legend. */
    static final List<LegendEntry> LEGEND;

    static
    {
        LEGEND = new ArrayList<>();
        LEGEND.add(new LegendEntry(OFF, "off", "off"));
        LEGEND.add(new LegendEntry(ON, "on", "on, normal operations"));
        LEGEND.add(new LegendEntry(SYNC, "synchronizing", "synchronizing"));
        LEGEND.add(new LegendEntry(TOC, "TOC", "transition of control"));
        LEGEND.add(new LegendEntry(TOC_ESC, "TOC escalated", "transition of control, escalated"));
        LEGEND.add(new LegendEntry(MRM_SEEK, "MRM seek", "minimum risk maneuver - stopping"));
        LEGEND.add(new LegendEntry(MRM_NEXT_TO_SHOULDER, "MRM next", "minimum risk maneuver - next to shoulder"));
        LEGEND.add(new LegendEntry(MRM_STOP, "MRM stop", "minimum risk maneuver - stopping"));
        LEGEND.add(new LegendEntry(NA, "N/A", "N/A"));
    }

    @Override
    public Color getColor(final Gtu object)
    {
        if (object.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
        {
            return switch (planner.getState())
            {
                case OFF -> OFF;
                case ON -> ON;
                case SYNC -> SYNC;
                case TOC -> TOC;
                case TOC_ESC -> TOC_ESC;
                case MRM_SEEK -> MRM_SEEK;
                case MRM_NEXT_TO_SHOULDER -> MRM_NEXT_TO_SHOULDER;
                case MRM_STOP -> MRM_STOP;
                default -> NA;
            };
        }
        return NA;
    }

    @Override
    public List<LegendEntry> getLegend()
    {
        return LEGEND;
    }

    @Override
    public String getName()
    {
        return "DCAS activation";
    }

}
