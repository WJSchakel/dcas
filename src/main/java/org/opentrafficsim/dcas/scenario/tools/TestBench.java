package org.opentrafficsim.dcas.scenario.tools;

import org.djunits.value.vdouble.scalar.Length;
import org.djunits.value.vdouble.scalar.Speed;
import org.opentrafficsim.base.parameters.ParameterException;
import org.opentrafficsim.base.parameters.Parameters;
import org.opentrafficsim.core.gtu.GtuErrorHandler;
import org.opentrafficsim.core.gtu.GtuException;
import org.opentrafficsim.core.network.NetworkException;
import org.opentrafficsim.road.gtu.LaneBasedGtu;
import org.opentrafficsim.road.gtu.LaneBookkeeping;
import org.opentrafficsim.road.gtu.generator.characteristics.LaneBasedGtuCharacteristics;
import org.opentrafficsim.road.gtu.strategical.LaneBasedStrategicalPlanner;
import org.opentrafficsim.road.network.Lane;
import org.opentrafficsim.road.network.LanePosition;
import org.opentrafficsim.road.network.RoadNetwork;

/**
 * Utilities to place individual GTUs in test bench scenarios, i.e. scenarios with controlled test conditions rather than
 * demand from an OD. GTUs are placed with the same settings as GTUs that an OD generates, and with the model of the given
 * characteristics, e.g. drawn from {@link ModelSetup#createCharacteristicsGenerator}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public final class TestBench
{

    /** Distance over which a placed GTU does not change lane (default of OdOptions.NO_LC_DIST). */
    private static final Length NO_LANE_CHANGE_DISTANCE = Length.ofSI(50.0);

    /**
     * Constructor.
     */
    private TestBench()
    {
        //
    }

    /**
     * Places a GTU, in the same way as the vehicle generator of an OD does.
     * @param id GTU id
     * @param characteristics GTU characteristics, including the model
     * @param network network
     * @param position position of the reference point of the GTU
     * @param speed initial speed
     * @return placed GTU
     * @throws GtuException when initial GTU values are not correct
     * @throws NetworkException when the GTU cannot be placed on the given lane
     */
    public static LaneBasedGtu spawn(final String id, final LaneBasedGtuCharacteristics characteristics,
            final RoadNetwork network, final LanePosition position, final Speed speed) throws GtuException, NetworkException
    {
        try
        {
            return spawn(id, characteristics, network, position, speed, null);
        }
        catch (ParameterException ex)
        {
            throw new GtuException(ex); // cannot happen without parameter adjustment
        }
    }

    /**
     * Places a GTU, in the same way as the vehicle generator of an OD does, and adjusts its parameters before its first plan.
     * Parameters that are claimed by behavioral adaptations, such as FSPEED, can only be set this way: the adaptation takes
     * the value at the first plan as base value, and claims the parameter from then on.
     * @param id GTU id
     * @param characteristics GTU characteristics, including the model
     * @param network network
     * @param position position of the reference point of the GTU
     * @param speed initial speed
     * @param adjustment adjustment of the drawn parameters, may be {@code null}
     * @return placed GTU
     * @throws GtuException when initial GTU values are not correct
     * @throws NetworkException when the GTU cannot be placed on the given lane
     * @throws ParameterException when the adjustment sets an invalid parameter value
     */
    public static LaneBasedGtu spawn(final String id, final LaneBasedGtuCharacteristics characteristics,
            final RoadNetwork network, final LanePosition position, final Speed speed, final ParameterAdjustment adjustment)
            throws GtuException, NetworkException, ParameterException
    {
        LaneBasedGtu gtu = new LaneBasedGtu(id, characteristics.getGtuType(), characteristics.getLength(),
                characteristics.getWidth(), characteristics.getMaximumSpeed(), characteristics.getFront(), network);
        gtu.setMaximumAcceleration(characteristics.getMaximumAcceleration());
        gtu.setMaximumDeceleration(characteristics.getMaximumDeceleration());
        gtu.setVehicleModel(characteristics.getVehicleModel());
        gtu.setNoLaneChangeDistance(NO_LANE_CHANGE_DISTANCE);
        gtu.setBookkeeping(LaneBookkeeping.START);
        gtu.setErrorHandler(GtuErrorHandler.THROW);
        // creating the strategical planner draws and sets the parameters, the first plan is made in init()
        LaneBasedStrategicalPlanner strategicalPlanner = characteristics.getStrategicalPlannerFactory().create(gtu,
                characteristics.getRoute(), characteristics.getOrigin(), characteristics.getDestination());
        if (adjustment != null)
        {
            adjustment.adjust(gtu.getParameters());
        }
        gtu.init(strategicalPlanner, position.getLocation(), speed);
        return gtu;
    }

    /**
     * Places a static object: a GTU standing still that will never move (stand-still operational plan of infinite duration).
     * Because it is a GTU, it is perceived as a leader by both the human driver model and DCAS, and DCAS applies its sensor
     * range to it.
     * @param id GTU id
     * @param characteristics GTU characteristics, e.g. of a car
     * @param network network
     * @param lane lane
     * @param rearPosition position of the rear of the object on the lane
     * @return placed static object
     * @throws GtuException when initial GTU values are not correct
     * @throws NetworkException when the GTU cannot be placed on the given lane
     */
    public static LaneBasedGtu spawnStaticObject(final String id, final LaneBasedGtuCharacteristics characteristics,
            final RoadNetwork network, final Lane lane, final Length rearPosition) throws GtuException, NetworkException
    {
        // the rear is at (front - length) relative to the reference point
        Length referencePosition = rearPosition.plus(characteristics.getLength()).minus(characteristics.getFront());
        LaneBasedGtu object = spawn(id, characteristics, network, new LanePosition(lane, referencePosition), Speed.ZERO);
        object.stop();
        return object;
    }

    /**
     * Adjustment of the parameters of a GTU, before its first plan.
     */
    @FunctionalInterface
    public interface ParameterAdjustment
    {
        /**
         * Adjusts parameters.
         * @param parameters parameters of the GTU
         * @throws ParameterException when a parameter value is invalid
         */
        void adjust(Parameters parameters) throws ParameterException;
    }

}
