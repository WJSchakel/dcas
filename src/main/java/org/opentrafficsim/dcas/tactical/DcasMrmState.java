package org.opentrafficsim.dcas.tactical;

/**
 * DcasMrmState describes different phases of a Minimum Risk Maneuver. The following transitions apply:
 * <ul>
 * <li>Vehicle is not shoulder-able &rarr; {@link #STOP_IN_LANE}</li>
 * <li>Vehicle is shoulder-able and not adjacent to shoulder &rarr; {@link #SEEK_SHOULDER}</li>
 * <li>Vehicle is shoulder-able and adjacent to shoulder &rarr; {@link #NEXT_TO_SHOULDER}</li>
 * <li>Vehicle changes to lane adjacent to shoulder: {@link #SEEK_SHOULDER} &rarr; {@link #NEXT_TO_SHOULDER}</li>
 * <li>{@link #SEEK_SHOULDER} timeout: {@link #SEEK_SHOULDER} &rarr; {@link #STOP_IN_LANE}</li>
 * <li>Vehicle changes to shoulder: {@link #NEXT_TO_SHOULDER} &rarr; {@link #STOP_IN_LANE}</li>
 * <li>{@link #NEXT_TO_SHOULDER} timeout: {@link #NEXT_TO_SHOULDER} &rarr; {@link #STOP_IN_LANE}</li>
 * </ul>
 * The difference between {@link #SEEK_SHOULDER} and {@link #NEXT_TO_SHOULDER} is that in the latter the vehicle will slow down
 * to a low but non-zero speed. When not adjacent to the shoulder this low speed would be more dangerous and hamper the
 * opportunity to change lane.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public enum DcasMrmState
{

    /** Maintain normal speed, attempt lane change to the right. */
    SEEK_SHOULDER,

    /** Slow down to low speed, attempt lane change to shoulder. */
    NEXT_TO_SHOULDER,

    /** Stop in lane, either a shoulder or not. */
    STOP_IN_LANE;

}
