/**
 * This package contains scenario definition files.
 * <p>
 * Each scenario is a class in this package that extends {@code AbstractSimulationScript}, as {@code RoadWorks}. Its network is
 * in {@code resources/xml} and includes the shared definitions in {@code resources/xml/definitions}, which also define the GTU
 * types of scenario objects and scripted vehicles. Supporting classes are in {@code scenario.tools}: shared ones such as
 * {@code ModelSetup} (model, demand and GUI decorator), {@code TestBench} (placing individual GTUs and static objects) and
 * {@code ScenarioColorer}, and those of one scenario, named after it, such as {@code CutInPlanner} and {@code CutInMonitor}.
 * Components of the driver and DCAS models are in {@code tactical}, and objects on the road in {@code object}.
 * <p>
 * Copyright (c) 2026-2026 Delft University of Technology, PO Box 5, 2600 AA, Delft, the Netherlands. All rights reserved.<br>
 * BSD-style license. See <a href="https://opentrafficsim.org/docs/license.html">OpenTrafficSim License</a>.
 * @author Wouter Schakel
 * @author Saeed Rahmani
 */
package org.opentrafficsim.dcas.scenario;
