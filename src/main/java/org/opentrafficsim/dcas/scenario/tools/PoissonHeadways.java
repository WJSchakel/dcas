package org.opentrafficsim.dcas.scenario.tools;

import java.util.function.Supplier;

import org.djunits.value.vdouble.scalar.Duration;
import org.djunits.value.vdouble.scalar.Frequency;

import nl.tudelft.simulation.jstats.streams.StreamInterface;

/**
 * Exponentially distributed headways (Poisson arrivals) at a fixed rate, for a {@code LaneBasedGtuGenerator} of scripted
 * vehicles. The first headway is counted from a start time.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class PoissonHeadways implements Supplier<Duration>
{

    /** Random stream. */
    private final StreamInterface stream;

    /** Arrival rate. */
    private final Frequency rate;

    /** Start time, the first headway is counted from here. */
    private final Duration start;

    /** Whether the next headway is the first. */
    private boolean first = true;

    /**
     * Constructor.
     * @param stream random stream
     * @param rate arrival rate, zero or negative for no arrivals
     * @param start start time, the first headway is counted from here
     */
    public PoissonHeadways(final StreamInterface stream, final Frequency rate, final Duration start)
    {
        this.stream = stream;
        this.rate = rate;
        this.start = start;
    }

    @Override
    public Duration get()
    {
        double r = this.rate.si;
        if (r <= 0.0)
        {
            return null; // no arrivals
        }
        double headway = -Math.log(1.0 - this.stream.nextDouble()) / r;
        if (this.first)
        {
            this.first = false;
            return Duration.ofSI(this.start.si + headway);
        }
        return Duration.ofSI(headway);
    }

}
