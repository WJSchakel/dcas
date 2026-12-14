package org.opentrafficsim.dcas.scenario.tools;

import java.util.Optional;

import org.opentrafficsim.dcas.tactical.DcasTacticalPlanner;
import org.opentrafficsim.kpi.sampling.data.ExtendedDataString;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.network.sampling.GtuDataRoad;

/**
 * DCAS state in sampler data.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class ExtendedDataDcasState extends ExtendedDataString<GtuDataRoad>
{

    /**
     * Constructor.
     */
    public ExtendedDataDcasState()
    {
        super("dcasState", "DCAS state");
    }

    @Override
    public Optional<String> getValue(final GtuDataRoad gtu)
    {
        LaneBasedGtu gtuObj = gtu.getGtu();
        if (gtuObj.getTacticalPlanner() instanceof DcasTacticalPlanner dcas)
        {
            return Optional.of(dcas.getState().toString());
        }
        return Optional.of("");
    }

}
