package org.opentrafficsim.dcas.scenario.tools;

import java.util.Arrays;

/**
 * Utilities for scenario scripts.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public final class ScenarioUtil
{

    /**
     * Constructor.
     */
    private ScenarioUtil()
    {
        //
    }

    /**
     * Adds a simulation time to the command line arguments, unless a simulation time is given. The default simulation time of
     * {@code AbstractSimulationScript} (1h) cannot be changed by a sub class, and is long for scenarios that are over in a few
     * minutes, in particular in a headless run. Use as
     * {@code CliUtil.execute(scenario, ScenarioUtil.withDefaultSimulationTime(args, "600s"))}.
     * @param args command line arguments
     * @param simulationTime simulation time, e.g. "600s"
     * @return command line arguments with simulation time
     */
    public static String[] withDefaultSimulationTime(final String[] args, final String simulationTime)
    {
        for (String arg : args)
        {
            if (arg.startsWith("-t") || arg.startsWith("--simulationTime"))
            {
                return args;
            }
        }
        String[] result = Arrays.copyOf(args, args.length + 1);
        result[args.length] = "--simulationTime=" + simulationTime;
        return result;
    }

}
