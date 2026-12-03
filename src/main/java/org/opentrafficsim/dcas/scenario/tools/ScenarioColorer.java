package org.opentrafficsim.dcas.scenario.tools;

import java.awt.Color;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Predicate;

import org.opentrafficsim.animation.colorer.LegendColorer;
import org.opentrafficsim.core.gtu.Gtu;
import org.opentrafficsim.core.gtu.GtuType;
import org.opentrafficsim.dcas.tactical.DcasTacticalPlanner;

/**
 * Colorer for DCAS scenarios, with the same meaning of colors in all scenarios. Vehicles with DCAS are colored by DCAS state,
 * as in {@link DcasStateColorer}, and vehicles without DCAS (manual driver) are white. A scenario can add roles, which take
 * precedence in this order:
 * <ol>
 * <li>collision (magenta): vehicle that collided</li>
 * <li>object (black): static object, or the vehicle that causes an incident</li>
 * <li>actor (cyan): scripted vehicle that acts out the scenario, e.g. a cutting-in vehicle</li>
 * <li>DCAS state: vehicle with DCAS</li>
 * <li>manual ego (pink): vehicle without DCAS that is subject of the scenario, e.g. the target of a cut-in</li>
 * <li>truck (gray)</li>
 * <li>manual driver (white): vehicle without DCAS</li>
 * </ol>
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
public class ScenarioColorer implements LegendColorer<Gtu>
{

    /** Vehicle that collided. */
    static final Color COLLISION = Color.MAGENTA;

    /** Object, e.g. a static object. */
    static final Color OBJECT = Color.BLACK;

    /** Scripted vehicle that acts out the scenario. */
    static final Color ACTOR = Color.CYAN;

    /** Vehicle without DCAS that is subject of the scenario. */
    static final Color MANUAL_EGO = Color.PINK;

    /** Truck. */
    static final Color TRUCK = Color.GRAY;

    /** Vehicle without DCAS. */
    static final Color MANUAL = Color.WHITE;

    /** Name of the colorer. */
    private final String name;

    /** Whether a GTU collided. */
    private Predicate<Gtu> isCollided;

    /** Whether a GTU is an object. */
    private Predicate<Gtu> isObject;

    /** Whether a GTU is an actor. */
    private Predicate<Gtu> isActor;

    /** Whether a GTU is a manual ego. */
    private Predicate<Gtu> isManualEgo;

    /** Truck GTU type, may be {@code null}. */
    private GtuType truck;

    /** Legend entry of the collision role, {@code null} if not set. */
    private LegendEntry collisionEntry;

    /** Legend entry of the object role, {@code null} if not set. */
    private LegendEntry objectEntry;

    /** Legend entry of the actor role, {@code null} if not set. */
    private LegendEntry actorEntry;

    /** Legend entry of the manual ego role, {@code null} if not set. */
    private LegendEntry manualEgoEntry;

    /**
     * Constructor, coloring by DCAS state and manual driver only. Add roles with the set methods.
     * @param name name of the colorer, as shown in the GUI
     */
    public ScenarioColorer(final String name)
    {
        this.name = name;
    }

    /**
     * Sets which vehicles collided (magenta).
     * @param collided whether a GTU collided
     * @return this colorer for method chaining
     */
    public ScenarioColorer setCollided(final Predicate<Gtu> collided)
    {
        this.isCollided = collided;
        this.collisionEntry = new LegendEntry(COLLISION, "collision", "vehicle that collided");
        return this;
    }

    /**
     * Sets which GTUs are objects (black), e.g. a static object, or the vehicle that causes an incident.
     * @param object whether a GTU is an object
     * @param label legend label, e.g. "stopped vehicle"
     * @param description legend description
     * @return this colorer for method chaining
     */
    public ScenarioColorer setObjects(final Predicate<Gtu> object, final String label, final String description)
    {
        this.isObject = object;
        this.objectEntry = new LegendEntry(OBJECT, label, description);
        return this;
    }

    /**
     * Sets which vehicles are actors (cyan), i.e. scripted vehicles that act out the scenario, e.g. a cutting-in vehicle.
     * @param actor whether a GTU is an actor
     * @param label legend label, e.g. "cutting-in vehicle"
     * @param description legend description
     * @return this colorer for method chaining
     */
    public ScenarioColorer setActors(final Predicate<Gtu> actor, final String label, final String description)
    {
        this.isActor = actor;
        this.actorEntry = new LegendEntry(ACTOR, label, description);
        return this;
    }

    /**
     * Sets which vehicles without DCAS are subject of the scenario (pink), e.g. the target of a cut-in. Vehicles with DCAS keep
     * their DCAS state color.
     * @param manualEgo whether a GTU is a manual ego
     * @param label legend label, e.g. "manual driver, cut-in target"
     * @param description legend description
     * @return this colorer for method chaining
     */
    public ScenarioColorer setManualEgos(final Predicate<Gtu> manualEgo, final String label, final String description)
    {
        this.isManualEgo = manualEgo;
        this.manualEgoEntry = new LegendEntry(MANUAL_EGO, label, description);
        return this;
    }

    /**
     * Sets the truck GTU type, trucks without other role are gray.
     * @param truckType truck GTU type, may be {@code null} for no truck color
     * @return this colorer for method chaining
     */
    public ScenarioColorer setTrucks(final GtuType truckType)
    {
        this.truck = truckType;
        return this;
    }

    @Override
    public Color getColor(final Gtu gtu)
    {
        if (this.isCollided != null && this.isCollided.test(gtu))
        {
            return COLLISION;
        }
        if (this.isObject != null && this.isObject.test(gtu))
        {
            return OBJECT;
        }
        if (this.isActor != null && this.isActor.test(gtu))
        {
            return ACTOR;
        }
        if (gtu.getTacticalPlanner() instanceof DcasTacticalPlanner planner)
        {
            return switch (planner.getState())
            {
                case OFF -> DcasStateColorer.OFF;
                case ON -> DcasStateColorer.ON;
                case SYNC -> DcasStateColorer.SYNC;
                case TOC -> DcasStateColorer.TOC;
                case MRM -> DcasStateColorer.MRM;
            };
        }
        if (this.isManualEgo != null && this.isManualEgo.test(gtu))
        {
            return MANUAL_EGO;
        }
        if (this.truck != null && gtu.getType().isOfType(this.truck))
        {
            return TRUCK;
        }
        return MANUAL;
    }

    @Override
    public List<LegendEntry> getLegend()
    {
        List<LegendEntry> legend = new ArrayList<>();
        legend.add(new LegendEntry(DcasStateColorer.ON, "DCAS on", "vehicle with DCAS, DCAS on"));
        legend.add(new LegendEntry(DcasStateColorer.TOC, "DCAS takeover request",
                "vehicle with DCAS, DCAS requests transition of control"));
        legend.add(new LegendEntry(DcasStateColorer.OFF, "DCAS off, driver in control",
                "vehicle with DCAS, DCAS switched off (e.g. driver took over)"));
        legend.add(new LegendEntry(DcasStateColorer.SYNC, "DCAS synchronizing",
                "vehicle with DCAS, DCAS synchronizing for a lane change"));
        legend.add(new LegendEntry(DcasStateColorer.MRM, "DCAS minimum risk maneuver",
                "vehicle with DCAS, minimum risk maneuver"));
        legend.add(new LegendEntry(MANUAL, "manual driver", "vehicle without DCAS"));
        for (LegendEntry entry : new LegendEntry[] {this.manualEgoEntry, this.actorEntry, this.objectEntry,
                this.collisionEntry})
        {
            if (entry != null)
            {
                legend.add(entry);
            }
        }
        if (this.truck != null)
        {
            legend.add(new LegendEntry(TRUCK, "truck", "truck without DCAS"));
        }
        return legend;
    }

    @Override
    public String getName()
    {
        return this.name;
    }

}
