/*
# Multi-Agent Pathfinding (MAPF) Warehouse Simulator

## What it is

A concurrent spatial reservation system utilizing Java 21 Virtual Threads to
solve Multi-Agent Pathfinding (MAPF) without localized deadlocks:

- **Dynamic warehouse topology** - Grid dimensions, AGV fleet size, and static
    shelf/obstacle coordinates are supplied at runtime (CLI or Swing controls);
    no fixed layout is baked into the binary.
- **One virtual thread per robot** - Every AGV runs an infinite cooperative
    loop on `Executors.newVirtualThreadPerTaskExecutor()`, independently
    planning, reserving, moving, delivering, and replanning.
- **Time-space A\*** - Paths are planned in `(x, y, t)` space so robots reason
    about *when* a cell is free, not only *whether* it is walkable.
- **Atomic Reservation Table** - A `ConcurrentHashMap` maps
    `(x, y, timestamp) → robotId`. Before a hop, a robot claims the target
    cell for a future tick with `putIfAbsent`; predicted collisions trigger a
    wait or full path recalculation instead of physical overlap.

## What it is used for

Swarm robotics, automated fulfillment centers, and autonomous vehicle fleet
routing:

- **Swarm robotics** - Coordinate many AGVs that share corridors without a
  centralized stop-the-world planner on every step.
- **Automated fulfillment centers** - Prototype shelf-aisle layouts, pick/drop
  cycles, and delivery throughput under contention.
- **Autonomous vehicle fleets** - Illustrate space-time slot reservation as a
  lightweight alternative to priority-based local resolution that deadlocks
  in narrow passages.

Compile and run (JDK 21+):

    javac --release 21 MapfWarehouseSimulator.java
    java MapfWarehouseSimulator --width 50 --height 50 --robots 24 --tick-ms 120
    java MapfWarehouseSimulator --width 40 --height 30 --robots 12 \
         --obstacles "5,5;5,6;5,7;10,10;10,11"
*/

import java.awt.BasicStroke;
import java.awt.BorderLayout;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.Insets;
import java.awt.RenderingHints;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;
import java.awt.geom.Ellipse2D;
import java.awt.geom.Line2D;
import java.awt.geom.Rectangle2D;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Objects;
import java.util.PriorityQueue;
import java.util.Random;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.ThreadLocalRandom;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.LongAdder;

import javax.swing.BorderFactory;
import javax.swing.JButton;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JPanel;
import javax.swing.JSpinner;
import javax.swing.JTextField;
import javax.swing.SpinnerNumberModel;
import javax.swing.SwingUtilities;
import javax.swing.Timer;
import javax.swing.UIManager;
import javax.swing.WindowConstants;
import javax.swing.border.EmptyBorder;

/**
 * Self-contained Multi-Agent Pathfinding warehouse simulator driven by
 * virtual threads and a concurrent space-time reservation table.
 */
public class MapfWarehouseSimulator {

    // -------------------------------------------------------------------------
    // Configuration
    // -------------------------------------------------------------------------

    public record SimulationConfig(
            int width,
            int height,
            int robotCount,
            List<Cell> obstacles,
            long tickMillis,
            long seed
    ) {
        public static final SimulationConfig DEFAULTS = new SimulationConfig(
                40,
                30,
                16,
                List.of(),
                120L,
                42L
        );

        public SimulationConfig {
            if (width < 8 || height < 8) {
                throw new IllegalArgumentException("width and height must be >= 8");
            }
            if (width > 120 || height > 120) {
                throw new IllegalArgumentException("width and height must be <= 120");
            }
            if (robotCount < 1) {
                throw new IllegalArgumentException("robotCount must be >= 1");
            }
            if (robotCount > width * height / 4) {
                throw new IllegalArgumentException("robotCount too large for grid size");
            }
            if (tickMillis < 40) {
                throw new IllegalArgumentException("tickMillis must be >= 40");
            }
            obstacles = List.copyOf(obstacles == null ? List.of() : obstacles);
            for (Cell obstacle : obstacles) {
                Objects.requireNonNull(obstacle, "obstacle");
                if (obstacle.x() < 0 || obstacle.y() < 0
                        || obstacle.x() >= width || obstacle.y() >= height) {
                    throw new IllegalArgumentException(
                            "obstacle out of bounds: " + obstacle);
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // Domain primitives
    // -------------------------------------------------------------------------

    public record Cell(int x, int y) {
        public int manhattan(Cell other) {
            return Math.abs(x - other.x) + Math.abs(y - other.y);
        }

        public List<Cell> neighbors4(int width, int height) {
            List<Cell> out = new ArrayList<>(4);
            if (x > 0) {
                out.add(new Cell(x - 1, y));
            }
            if (x + 1 < width) {
                out.add(new Cell(x + 1, y));
            }
            if (y > 0) {
                out.add(new Cell(x, y - 1));
            }
            if (y + 1 < height) {
                out.add(new Cell(x, y + 1));
            }
            return out;
        }

        @Override
        public String toString() {
            return x + "," + y;
        }

        public static Cell parse(String token) {
            String[] parts = token.trim().split(",");
            if (parts.length != 2) {
                throw new IllegalArgumentException("Expected x,y but got: " + token);
            }
            return new Cell(Integer.parseInt(parts[0].trim()), Integer.parseInt(parts[1].trim()));
        }
    }

    /** Space-time reservation key: cell occupancy at discrete timestamp {@code t}. */
    public record TimedCell(int x, int y, long t) {
        public TimedCell(Cell cell, long t) {
            this(cell.x(), cell.y(), t);
        }

        public Cell cell() {
            return new Cell(x, y);
        }
    }

    /**
     * Undirected edge occupancy at time {@code t} used to block head-on swaps
     * (A→B and B→A in the same tick).
     */
    public record EdgeReservation(int x1, int y1, int x2, int y2, long t) {
        public static EdgeReservation of(Cell a, Cell b, long t) {
            if (a.x() < b.x() || (a.x() == b.x() && a.y() <= b.y())) {
                return new EdgeReservation(a.x(), a.y(), b.x(), b.y(), t);
            }
            return new EdgeReservation(b.x(), b.y(), a.x(), a.y(), t);
        }
    }

    public record PathStep(Cell cell, long time) {
    }

    // -------------------------------------------------------------------------
    // Warehouse grid
    // -------------------------------------------------------------------------

    static final class WarehouseGrid {
        private final int width;
        private final int height;
        private final boolean[][] blocked;
        private final List<Cell> freeCells;
        private final List<Cell> pickStations;
        private final List<Cell> dropStations;

        WarehouseGrid(SimulationConfig config) {
            this.width = config.width();
            this.height = config.height();
            this.blocked = new boolean[width][height];

            Set<Cell> obstacleSet = new HashSet<>(config.obstacles());
            if (obstacleSet.isEmpty()) {
                obstacleSet.addAll(generateAisleShelves(width, height, config.seed()));
            }
            for (Cell obstacle : obstacleSet) {
                if (inBounds(obstacle)) {
                    blocked[obstacle.x()][obstacle.y()] = true;
                }
            }

            // Keep a clear perimeter so AGVs can always circulate.
            for (int x = 0; x < width; x++) {
                blocked[x][0] = false;
                blocked[x][height - 1] = false;
            }
            for (int y = 0; y < height; y++) {
                blocked[0][y] = false;
                blocked[width - 1][y] = false;
            }

            List<Cell> free = new ArrayList<>();
            for (int y = 0; y < height; y++) {
                for (int x = 0; x < width; x++) {
                    if (!blocked[x][y]) {
                        free.add(new Cell(x, y));
                    }
                }
            }
            if (free.size() < config.robotCount() + 4) {
                throw new IllegalArgumentException(
                        "Not enough free cells for robots and stations after placing obstacles");
            }
            this.freeCells = List.copyOf(free);

            List<Cell> picks = new ArrayList<>();
            List<Cell> drops = new ArrayList<>();
            for (Cell cell : freeCells) {
                if (cell.y() == 1 && cell.x() % 3 == 1) {
                    picks.add(cell);
                }
                if (cell.y() == height - 2 && cell.x() % 3 == 2) {
                    drops.add(cell);
                }
            }
            if (picks.isEmpty() || drops.isEmpty()) {
                for (int i = 0; i < freeCells.size(); i++) {
                    if (i % 2 == 0) {
                        picks.add(freeCells.get(i));
                    } else {
                        drops.add(freeCells.get(i));
                    }
                }
            }
            this.pickStations = List.copyOf(picks);
            this.dropStations = List.copyOf(drops);
        }

        static List<Cell> generateAisleShelves(int width, int height, long seed) {
            Random rng = new Random(seed);
            List<Cell> shelves = new ArrayList<>();
            int aislePitch = 3 + rng.nextInt(2); // 3 or 4
            for (int y = 2; y < height - 2; y++) {
                if (y % aislePitch == 0) {
                    continue; // horizontal aisle
                }
                for (int x = 2; x < width - 2; x++) {
                    if (x % aislePitch == 0) {
                        continue; // vertical aisle / cross-cut
                    }
                    // Occasional gap so corridors stay connected.
                    if (rng.nextInt(12) == 0) {
                        continue;
                    }
                    shelves.add(new Cell(x, y));
                }
            }
            return shelves;
        }

        int width() {
            return width;
        }

        int height() {
            return height;
        }

        boolean inBounds(Cell cell) {
            return cell.x() >= 0 && cell.y() >= 0 && cell.x() < width && cell.y() < height;
        }

        boolean isBlocked(Cell cell) {
            return !inBounds(cell) || blocked[cell.x()][cell.y()];
        }

        boolean isBlocked(int x, int y) {
            return x < 0 || y < 0 || x >= width || y >= height || blocked[x][y];
        }

        boolean[][] blockedSnapshot() {
            boolean[][] copy = new boolean[width][height];
            for (int x = 0; x < width; x++) {
                System.arraycopy(blocked[x], 0, copy[x], 0, height);
            }
            return copy;
        }

        List<Cell> freeCells() {
            return freeCells;
        }

        Cell randomPick(Random rng) {
            return pickStations.get(rng.nextInt(pickStations.size()));
        }

        Cell randomDrop(Random rng) {
            return dropStations.get(rng.nextInt(dropStations.size()));
        }

        Cell randomFree(Random rng) {
            return freeCells.get(rng.nextInt(freeCells.size()));
        }
    }

    // -------------------------------------------------------------------------
    // Reservation table
    // -------------------------------------------------------------------------

    static final class ReservationTable {
        private final ConcurrentHashMap<TimedCell, Integer> vertexReservations = new ConcurrentHashMap<>();
        private final ConcurrentHashMap<EdgeReservation, Integer> edgeReservations = new ConcurrentHashMap<>();

        boolean isVertexFree(TimedCell key, int robotId) {
            Integer owner = vertexReservations.get(key);
            return owner == null || owner == robotId;
        }

        boolean isEdgeFree(EdgeReservation key, int robotId) {
            Integer owner = edgeReservations.get(key);
            return owner == null || owner == robotId;
        }

        /**
         * Atomically claims every vertex (and inter-step edge) for {@code robotId}.
         * On any conflict the already-claimed keys for this attempt are rolled back.
         */
        boolean tryReservePath(int robotId, List<PathStep> path) {
            if (path == null || path.isEmpty()) {
                return false;
            }
            List<TimedCell> claimedVertices = new ArrayList<>(path.size());
            List<EdgeReservation> claimedEdges = new ArrayList<>(Math.max(0, path.size() - 1));

            for (int i = 0; i < path.size(); i++) {
                PathStep step = path.get(i);
                TimedCell key = new TimedCell(step.cell(), step.time());
                Integer previous = vertexReservations.putIfAbsent(key, robotId);
                if (previous != null && previous != robotId) {
                    rollback(robotId, claimedVertices, claimedEdges);
                    return false;
                }
                if (previous == null) {
                    claimedVertices.add(key);
                }

                if (i > 0) {
                    PathStep prev = path.get(i - 1);
                    // Edge reservation covers movement across the tick interval [prev.time, step.time).
                    EdgeReservation edge = EdgeReservation.of(prev.cell(), step.cell(), prev.time());
                    Integer edgePrev = edgeReservations.putIfAbsent(edge, robotId);
                    if (edgePrev != null && edgePrev != robotId) {
                        rollback(robotId, claimedVertices, claimedEdges);
                        return false;
                    }
                    if (edgePrev == null) {
                        claimedEdges.add(edge);
                    }
                }
            }
            return true;
        }

        void releaseRobot(int robotId) {
            vertexReservations.entrySet().removeIf(e -> e.getValue() == robotId);
            edgeReservations.entrySet().removeIf(e -> e.getValue() == robotId);
        }

        void releaseFromTime(int robotId, long fromInclusive) {
            vertexReservations.entrySet().removeIf(
                    e -> e.getValue() == robotId && e.getKey().t() >= fromInclusive);
            edgeReservations.entrySet().removeIf(
                    e -> e.getValue() == robotId && e.getKey().t() >= fromInclusive);
        }

        private void rollback(
                int robotId,
                List<TimedCell> claimedVertices,
                List<EdgeReservation> claimedEdges
        ) {
            for (TimedCell key : claimedVertices) {
                vertexReservations.remove(key, robotId);
            }
            for (EdgeReservation key : claimedEdges) {
                edgeReservations.remove(key, robotId);
            }
        }

        int reservationCount() {
            return vertexReservations.size();
        }
    }

    // -------------------------------------------------------------------------
    // Time-space A*
    // -------------------------------------------------------------------------

    /**
     * Cooperative A* over (x, y, t). Expands into free neighbors or a one-tick
     * wait when the reservation table reports the target slot as free for this
     * robot (or unowned).
     */
    static List<PathStep> planPath(
            WarehouseGrid grid,
            ReservationTable table,
            int robotId,
            Cell start,
            Cell goal,
            long startTime
    ) {
        if (start.equals(goal)) {
            return List.of(new PathStep(start, startTime));
        }

        final class SearchNode {
            final Cell cell;
            final long time;
            final int g;
            final int f;
            final SearchNode parent;

            SearchNode(Cell cell, long time, int g, int f, SearchNode parent) {
                this.cell = cell;
                this.time = time;
                this.g = g;
                this.f = f;
                this.parent = parent;
            }
        }

        PriorityQueue<SearchNode> open = new PriorityQueue<>(Comparator.comparingInt(n -> n.f));
        Set<TimedCell> closed = new HashSet<>();
        open.add(new SearchNode(start, startTime, 0, start.manhattan(goal), null));

        int expansions = 0;
        final int maxExpansions = 80_000;
        while (!open.isEmpty() && expansions < maxExpansions) {
            SearchNode current = open.poll();
            expansions++;
            TimedCell stateKey = new TimedCell(current.cell, current.time);
            if (!closed.add(stateKey)) {
                continue;
            }
            if (current.cell.equals(goal)) {
                List<PathStep> path = new ArrayList<>();
                for (SearchNode n = current; n != null; n = n.parent) {
                    path.add(new PathStep(n.cell, n.time));
                }
                Collections.reverse(path);
                return densifyWaits(path);
            }

            long waitT = current.time + 1;
            if (table.isVertexFree(new TimedCell(current.cell, waitT), robotId)) {
                int g = current.g + 1;
                open.add(new SearchNode(current.cell, waitT, g, g + current.cell.manhattan(goal), current));
            }

            for (Cell neighbor : current.cell.neighbors4(grid.width(), grid.height())) {
                if (grid.isBlocked(neighbor)) {
                    continue;
                }
                long nextT = current.time + 1;
                if (!table.isVertexFree(new TimedCell(neighbor, nextT), robotId)) {
                    continue;
                }
                EdgeReservation edge = EdgeReservation.of(current.cell, neighbor, current.time);
                if (!table.isEdgeFree(edge, robotId)) {
                    continue;
                }
                int g = current.g + 1;
                open.add(new SearchNode(neighbor, nextT, g, g + neighbor.manhattan(goal), current));
            }
        }
        return List.of();
    }

    /** Ensure consecutive path times differ by exactly 1 for reservation windows. */
    private static List<PathStep> densifyWaits(List<PathStep> path) {
        if (path.size() < 2) {
            return path;
        }
        List<PathStep> dense = new ArrayList<>();
        dense.add(path.get(0));
        for (int i = 1; i < path.size(); i++) {
            PathStep prev = dense.get(dense.size() - 1);
            PathStep next = path.get(i);
            long t = prev.time() + 1;
            while (t < next.time()) {
                dense.add(new PathStep(prev.cell(), t));
                t++;
            }
            dense.add(new PathStep(next.cell(), next.time()));
        }
        return dense;
    }

    // -------------------------------------------------------------------------
    // AGV robot state
    // -------------------------------------------------------------------------

    enum RobotPhase {
        TO_PICKUP,
        TO_DROPOFF,
        WAITING
    }

    static final class AgvRobot {
        final int id;
        final Color color;

        private volatile Cell cell;
        private volatile Cell goal;
        private volatile RobotPhase phase = RobotPhase.TO_PICKUP;
        private volatile List<PathStep> intention = List.of();
        private volatile double renderX;
        private volatile double renderY;
        private volatile double hopProgress; // 0..1 between tile centers
        private volatile Cell hopFrom;
        private volatile Cell hopTo;
        private volatile boolean carrying;

        AgvRobot(int id, Color color, Cell start) {
            this.id = id;
            this.color = color;
            this.cell = start;
            this.goal = start;
            this.renderX = start.x();
            this.renderY = start.y();
            this.hopFrom = start;
            this.hopTo = start;
            this.hopProgress = 1.0;
        }

        Cell cell() {
            return cell;
        }

        Cell goal() {
            return goal;
        }

        RobotPhase phase() {
            return phase;
        }

        List<PathStep> intention() {
            return intention;
        }

        double renderX() {
            return renderX;
        }

        double renderY() {
            return renderY;
        }

        boolean carrying() {
            return carrying;
        }

        void setGoal(Cell goal, RobotPhase phase) {
            this.goal = goal;
            this.phase = phase;
        }

        void setIntention(List<PathStep> path) {
            this.intention = List.copyOf(path);
        }

        void beginHop(Cell from, Cell to) {
            this.hopFrom = from;
            this.hopTo = to;
            this.hopProgress = 0.0;
            this.cell = from;
        }

        void advanceHop(double progress) {
            this.hopProgress = Math.min(1.0, Math.max(0.0, progress));
            this.renderX = hopFrom.x() + (hopTo.x() - hopFrom.x()) * hopProgress;
            this.renderY = hopFrom.y() + (hopTo.y() - hopFrom.y()) * hopProgress;
            if (hopProgress >= 1.0) {
                this.cell = hopTo;
                this.renderX = hopTo.x();
                this.renderY = hopTo.y();
            }
        }

        void snapTo(Cell c) {
            this.cell = c;
            this.hopFrom = c;
            this.hopTo = c;
            this.hopProgress = 1.0;
            this.renderX = c.x();
            this.renderY = c.y();
        }

        void setCarrying(boolean carrying) {
            this.carrying = carrying;
        }
    }

    // -------------------------------------------------------------------------
    // Engine
    // -------------------------------------------------------------------------

    static final class WarehouseEngine {
        private final SimulationConfig config;
        private final WarehouseGrid grid;
        private final ReservationTable table = new ReservationTable();
        private final List<AgvRobot> robots;
        private final AtomicBoolean running = new AtomicBoolean(false);
        private final AtomicInteger activeVirtualThreads = new AtomicInteger(0);
        private final LongAdder deliveries = new LongAdder();
        private final LongAdder replans = new LongAdder();
        private final LongAdder conflicts = new LongAdder();
        private final AtomicLong globalTick = new AtomicLong(0);
        private final AtomicLong startedAtNanos = new AtomicLong(0);

        private ExecutorService executor;
        private List<Future<?>> futures = List.of();

        private static final Color[] PALETTE = {
                new Color(0xE74C3C), new Color(0x3498DB), new Color(0x2ECC71), new Color(0xF39C12),
                new Color(0x9B59B6), new Color(0x1ABC9C), new Color(0xE67E22), new Color(0x2980B9),
                new Color(0x27AE60), new Color(0xD35400), new Color(0x8E44AD), new Color(0x16A085),
                new Color(0xC0392B), new Color(0x2471A3), new Color(0xF1C40F), new Color(0x7D3C98)
        };

        WarehouseEngine(SimulationConfig config) {
            this.config = config;
            this.grid = new WarehouseGrid(config);
            Random rng = new Random(config.seed());
            List<Cell> spawnPool = new ArrayList<>(grid.freeCells());
            Collections.shuffle(spawnPool, rng);
            List<AgvRobot> built = new ArrayList<>(config.robotCount());
            for (int i = 0; i < config.robotCount(); i++) {
                Cell start = spawnPool.get(i % spawnPool.size());
                // Prefer unique starts when possible.
                if (i < spawnPool.size()) {
                    start = spawnPool.get(i);
                }
                Color color = PALETTE[i % PALETTE.length];
                AgvRobot robot = new AgvRobot(i, color, start);
                robot.setGoal(grid.randomPick(rng), RobotPhase.TO_PICKUP);
                built.add(robot);
            }
            this.robots = List.copyOf(built);
        }

        SimulationConfig config() {
            return config;
        }

        WarehouseGrid grid() {
            return grid;
        }

        List<AgvRobot> robots() {
            return robots;
        }

        boolean isRunning() {
            return running.get();
        }

        int activeVirtualThreads() {
            return activeVirtualThreads.get();
        }

        long deliveries() {
            return deliveries.sum();
        }

        long replans() {
            return replans.sum();
        }

        long conflicts() {
            return conflicts.sum();
        }

        long reservationCount() {
            return table.reservationCount();
        }

        long globalTick() {
            return globalTick.get();
        }

        double deliveriesPerSecond() {
            long started = startedAtNanos.get();
            if (started == 0L) {
                return 0.0;
            }
            double seconds = (System.nanoTime() - started) / 1_000_000_000.0;
            if (seconds <= 0.01) {
                return 0.0;
            }
            return deliveries.sum() / seconds;
        }

        synchronized void start() {
            if (running.get()) {
                return;
            }
            running.set(true);
            startedAtNanos.set(System.nanoTime());
            globalTick.set(0);
            executor = Executors.newVirtualThreadPerTaskExecutor();
            List<Future<?>> submitted = new ArrayList<>(robots.size());
            for (AgvRobot robot : robots) {
                submitted.add(executor.submit(() -> robotLoop(robot)));
            }
            futures = List.copyOf(submitted);
        }

        synchronized void stop() {
            running.set(false);
            if (executor != null) {
                executor.shutdownNow();
                try {
                    executor.awaitTermination(2, TimeUnit.SECONDS);
                } catch (InterruptedException ie) {
                    Thread.currentThread().interrupt();
                }
                executor = null;
            }
            for (AgvRobot robot : robots) {
                table.releaseRobot(robot.id);
                robot.setIntention(List.of());
            }
            futures = List.of();
            activeVirtualThreads.set(0);
        }

        private void robotLoop(AgvRobot robot) {
            activeVirtualThreads.incrementAndGet();
            try {
                Random rng = ThreadLocalRandom.current();
                while (running.get() && !Thread.currentThread().isInterrupted()) {
                    long now = globalTick.get();
                    Cell goal = robot.goal();
                    if (robot.cell().equals(goal)) {
                        onGoalReached(robot, rng);
                        continue;
                    }

                    table.releaseFromTime(robot.id, now);
                    List<PathStep> path = planPath(grid, table, robot.id, robot.cell(), goal, now);
                    if (path.isEmpty()) {
                        conflicts.increment();
                        robot.setGoal(robot.goal(), RobotPhase.WAITING);
                        robot.setIntention(List.of());
                        sleepTick();
                        globalTick.compareAndSet(now, now + 1);
                        continue;
                    }

                    if (!table.tryReservePath(robot.id, path)) {
                        conflicts.increment();
                        replans.increment();
                        robot.setIntention(List.of());
                        sleepTick();
                        continue;
                    }

                    robot.setIntention(path);
                    if (!executePath(robot, path)) {
                        table.releaseRobot(robot.id);
                        replans.increment();
                        sleepTick();
                    }
                }
            } finally {
                table.releaseRobot(robot.id);
                activeVirtualThreads.decrementAndGet();
            }
        }

        private void onGoalReached(AgvRobot robot, Random rng) {
            if (robot.phase() == RobotPhase.TO_PICKUP) {
                robot.setCarrying(true);
                robot.setGoal(grid.randomDrop(rng), RobotPhase.TO_DROPOFF);
            } else {
                if (robot.carrying()) {
                    deliveries.increment();
                }
                robot.setCarrying(false);
                robot.setGoal(grid.randomPick(rng), RobotPhase.TO_PICKUP);
            }
            robot.setIntention(List.of());
            table.releaseRobot(robot.id);
        }

        /**
         * Walk the reserved path hop-by-hop with smooth interpolation. Returns
         * false if a future reservation was stolen (should not happen under our
         * ownership rules) or the engine stopped mid-path.
         */
        private boolean executePath(AgvRobot robot, List<PathStep> path) {
            for (int i = 1; i < path.size(); i++) {
                if (!running.get() || Thread.currentThread().isInterrupted()) {
                    return false;
                }
                PathStep next = path.get(i);
                Cell from = robot.cell();
                Cell to = next.cell();
                robot.beginHop(from, to);

                long hopStart = System.nanoTime();
                long durationNs = config.tickMillis() * 1_000_000L;
                while (true) {
                    if (!running.get() || Thread.currentThread().isInterrupted()) {
                        return false;
                    }
                    long elapsed = System.nanoTime() - hopStart;
                    double progress = Math.min(1.0, (double) elapsed / durationNs);
                    robot.advanceHop(progress);
                    if (progress >= 1.0) {
                        break;
                    }
                    try {
                        Thread.sleep(Math.min(16, Math.max(1, config.tickMillis() / 8)));
                    } catch (InterruptedException ie) {
                        Thread.currentThread().interrupt();
                        return false;
                    }
                }
                robot.snapTo(to);
                globalTick.updateAndGet(t -> Math.max(t, next.time()));

                // Trim past intention for the canvas trail.
                int remaining = path.size() - i;
                if (remaining > 0) {
                    robot.setIntention(path.subList(i, path.size()));
                }
            }
            table.releaseFromTime(robot.id, Long.MAX_VALUE);
            table.releaseRobot(robot.id);
            robot.setIntention(List.of());
            return true;
        }

        private void sleepTick() {
            try {
                Thread.sleep(config.tickMillis());
            } catch (InterruptedException ie) {
                Thread.currentThread().interrupt();
            }
        }
    }

    // -------------------------------------------------------------------------
    // Canvas
    // -------------------------------------------------------------------------

    static final class WarehouseCanvas extends JPanel {
        private static final Color FLOOR = new Color(0x2B3140);
        private static final Color GRID_LINE = new Color(0x3A4254);
        private static final Color SHELF = new Color(0x3A3A3A);
        private static final Color OVERLAY_BG = new Color(0, 0, 0, 150);
        private static final Color OVERLAY_FG = new Color(0xE8EEF5);
        private static final Color PICK_ZONE = new Color(0x2E5A3C);
        private static final Color DROP_ZONE = new Color(0x5A3A2E);

        private WarehouseEngine engine;
        private boolean[][] blocked;
        private int gridW;
        private int gridH;
        private final Timer repaintTimer;

        WarehouseCanvas() {
            setPreferredSize(new Dimension(900, 640));
            setBackground(FLOOR);
            repaintTimer = new Timer(33, e -> repaint());
            repaintTimer.start();
        }

        void bind(WarehouseEngine engine) {
            this.engine = engine;
            if (engine != null) {
                this.blocked = engine.grid().blockedSnapshot();
                this.gridW = engine.grid().width();
                this.gridH = engine.grid().height();
            } else {
                this.blocked = null;
            }
            repaint();
        }

        void disposeTimer() {
            repaintTimer.stop();
        }

        @Override
        protected void paintComponent(Graphics g) {
            super.paintComponent(g);
            Graphics2D g2 = (Graphics2D) g.create();
            try {
                g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
                g2.setRenderingHint(RenderingHints.KEY_STROKE_CONTROL, RenderingHints.VALUE_STROKE_PURE);

                if (engine == null || blocked == null) {
                    g2.setColor(OVERLAY_FG);
                    g2.drawString("Configure parameters and press Start.", 24, 32);
                    return;
                }

                int pad = 8;
                int cw = getWidth() - pad * 2;
                int ch = getHeight() - pad * 2;
                double cellW = (double) cw / gridW;
                double cellH = (double) ch / gridH;
                double originX = pad;
                double originY = pad;

                // Floor + shelves
                for (int y = 0; y < gridH; y++) {
                    for (int x = 0; x < gridW; x++) {
                        double px = originX + x * cellW;
                        double py = originY + y * cellH;
                        if (blocked[x][y]) {
                            g2.setColor(SHELF);
                            g2.fill(new Rectangle2D.Double(px, py, cellW + 0.5, cellH + 0.5));
                        } else if (y == 1) {
                            g2.setColor(PICK_ZONE);
                            g2.fill(new Rectangle2D.Double(px, py, cellW + 0.5, cellH + 0.5));
                        } else if (y == gridH - 2) {
                            g2.setColor(DROP_ZONE);
                            g2.fill(new Rectangle2D.Double(px, py, cellW + 0.5, cellH + 0.5));
                        } else {
                            g2.setColor(FLOOR);
                            g2.fill(new Rectangle2D.Double(px, py, cellW + 0.5, cellH + 0.5));
                        }
                    }
                }

                // Light grid
                if (cellW > 6 && cellH > 6) {
                    g2.setStroke(new BasicStroke(1f));
                    g2.setColor(GRID_LINE);
                    for (int x = 0; x <= gridW; x++) {
                        double px = originX + x * cellW;
                        g2.draw(new Line2D.Double(px, originY, px, originY + gridH * cellH));
                    }
                    for (int y = 0; y <= gridH; y++) {
                        double py = originY + y * cellH;
                        g2.draw(new Line2D.Double(originX, py, originX + gridW * cellW, py));
                    }
                }

                // Path intentions (faint colored vectors)
                for (AgvRobot robot : engine.robots()) {
                    List<PathStep> path = robot.intention();
                    if (path == null || path.size() < 2) {
                        continue;
                    }
                    Color faint = new Color(
                            robot.color.getRed(),
                            robot.color.getGreen(),
                            robot.color.getBlue(),
                            90
                    );
                    g2.setColor(faint);
                    g2.setStroke(new BasicStroke(Math.max(1.5f, (float) (Math.min(cellW, cellH) * 0.18f)),
                            BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
                    double prevX = originX + (robot.renderX() + 0.5) * cellW;
                    double prevY = originY + (robot.renderY() + 0.5) * cellH;
                    // Skip steps already behind current cell time-wise; draw remaining cells.
                    for (PathStep step : path) {
                        double sx = originX + (step.cell().x() + 0.5) * cellW;
                        double sy = originY + (step.cell().y() + 0.5) * cellH;
                        g2.draw(new Line2D.Double(prevX, prevY, sx, sy));
                        prevX = sx;
                        prevY = sy;
                    }
                }

                // Robots
                double radius = Math.max(3.0, Math.min(cellW, cellH) * 0.38);
                for (AgvRobot robot : engine.robots()) {
                    double cx = originX + (robot.renderX() + 0.5) * cellW;
                    double cy = originY + (robot.renderY() + 0.5) * cellH;
                    g2.setColor(robot.color);
                    g2.fill(new Ellipse2D.Double(cx - radius, cy - radius, radius * 2, radius * 2));
                    g2.setColor(Color.WHITE);
                    g2.setStroke(new BasicStroke(1.2f));
                    g2.draw(new Ellipse2D.Double(cx - radius, cy - radius, radius * 2, radius * 2));
                    if (robot.carrying()) {
                        double cargo = radius * 0.45;
                        g2.setColor(new Color(0xF5F5DC));
                        g2.fill(new Rectangle2D.Double(cx - cargo / 2, cy - cargo / 2, cargo, cargo));
                    }
                }

                drawStatsOverlay(g2);
            } finally {
                g2.dispose();
            }
        }

        private void drawStatsOverlay(Graphics2D g2) {
            String line1 = String.format(Locale.US,
                    "Virtual threads: %d   Deliveries: %d",
                    engine.activeVirtualThreads(),
                    engine.deliveries());
            String line2 = String.format(Locale.US,
                    "Replans: %d   Conflicts: %d   Reservations: %d   Tick: %d   Rate: %.1f/s",
                    engine.replans(),
                    engine.conflicts(),
                    engine.reservationCount(),
                    engine.globalTick(),
                    engine.deliveriesPerSecond());

            Font font = getFont().deriveFont(Font.BOLD, 13f);
            g2.setFont(font);
            int padX = 12;
            int padY = 10;
            int textW = Math.max(g2.getFontMetrics().stringWidth(line1),
                    g2.getFontMetrics().stringWidth(line2));
            int boxW = textW + padX * 2;
            int boxH = 48;
            int boxX = 12;
            int boxY = 12;

            g2.setColor(OVERLAY_BG);
            g2.fillRoundRect(boxX, boxY, boxW, boxH, 10, 10);
            g2.setColor(OVERLAY_FG);
            g2.drawString(line1, boxX + padX, boxY + padY + 12);
            g2.drawString(line2, boxX + padX, boxY + padY + 30);
        }
    }

    // -------------------------------------------------------------------------
    // Main window
    // -------------------------------------------------------------------------

    static final class WarehouseFrame extends JFrame {
        private final JSpinner widthSpinner;
        private final JSpinner heightSpinner;
        private final JSpinner robotsSpinner;
        private final JSpinner tickSpinner;
        private final JSpinner seedSpinner;
        private final JTextField obstaclesField;
        private final JLabel vtLabel = metricValue("0");
        private final JLabel deliveriesLabel = metricValue("0");
        private final JLabel rateLabel = metricValue("0.0/s");
        private final JLabel statusLabel = new JLabel("Ready");
        private final JButton startButton = new JButton("Start");
        private final JButton stopButton = new JButton("Stop");
        private final WarehouseCanvas canvas = new WarehouseCanvas();
        private final Timer statsTimer;

        private WarehouseEngine engine;

        WarehouseFrame(SimulationConfig config) {
            super("MAPF Warehouse Simulator - Virtual Thread AGVs");

            widthSpinner = new JSpinner(new SpinnerNumberModel(config.width(), 8, 120, 1));
            heightSpinner = new JSpinner(new SpinnerNumberModel(config.height(), 8, 120, 1));
            robotsSpinner = new JSpinner(new SpinnerNumberModel(config.robotCount(), 1, 200, 1));
            tickSpinner = new JSpinner(new SpinnerNumberModel(
                    (int) Math.min(Integer.MAX_VALUE, config.tickMillis()), 40, 2000, 10));
            seedSpinner = new JSpinner(new SpinnerNumberModel(
                    (int) Math.min(Integer.MAX_VALUE, config.seed()), 0, Integer.MAX_VALUE, 1));
            obstaclesField = new JTextField(formatObstacles(config.obstacles()), 24);
            obstaclesField.setToolTipText("Semicolon-separated x,y pairs. Leave empty for procedural aisles.");

            setDefaultCloseOperation(WindowConstants.DISPOSE_ON_CLOSE);
            setLayout(new BorderLayout(8, 8));
            ((JPanel) getContentPane()).setBorder(new EmptyBorder(10, 10, 10, 10));

            add(buildControls(), BorderLayout.NORTH);
            add(canvas, BorderLayout.CENTER);
            add(buildScoreboard(), BorderLayout.SOUTH);

            stopButton.setEnabled(false);
            startButton.addActionListener(e -> startSimulation());
            stopButton.addActionListener(e -> stopSimulation());

            statsTimer = new Timer(250, e -> refreshScoreboard());
            statsTimer.start();

            addWindowListener(new WindowAdapter() {
                @Override
                public void windowClosing(WindowEvent e) {
                    stopSimulation();
                    statsTimer.stop();
                    canvas.disposeTimer();
                }
            });

            // Preview empty grid layout at launch.
            try {
                WarehouseEngine preview = new WarehouseEngine(config);
                canvas.bind(preview);
            } catch (RuntimeException ex) {
                statusLabel.setText("Config warning: " + ex.getMessage());
            }

            pack();
            setLocationRelativeTo(null);
            setMinimumSize(new Dimension(960, 720));
        }

        private JPanel buildControls() {
            JPanel panel = new JPanel(new GridBagLayout());
            panel.setBorder(BorderFactory.createTitledBorder("Warehouse Parameters"));
            GridBagConstraints c = new GridBagConstraints();
            c.insets = new Insets(4, 6, 4, 6);
            c.fill = GridBagConstraints.HORIZONTAL;
            c.gridy = 0;

            int col = 0;
            col = addLabeledSpinner(panel, c, col, "Width", widthSpinner);
            col = addLabeledSpinner(panel, c, col, "Height", heightSpinner);
            col = addLabeledSpinner(panel, c, col, "Robots", robotsSpinner);
            col = addLabeledSpinner(panel, c, col, "Tick (ms)", tickSpinner);

            c.gridy = 1;
            col = 0;
            col = addLabeledSpinner(panel, c, col, "Seed", seedSpinner);

            c.gridx = col;
            c.weightx = 0;
            panel.add(new JLabel("Obstacles"), c);
            c.gridx = col + 1;
            c.weightx = 1;
            c.gridwidth = 3;
            panel.add(obstaclesField, c);
            c.gridwidth = 1;

            c.gridx = col + 4;
            c.weightx = 0;
            panel.add(startButton, c);
            c.gridx = col + 5;
            panel.add(stopButton, c);
            c.gridx = col + 6;
            c.weightx = 1;
            statusLabel.setFont(statusLabel.getFont().deriveFont(Font.BOLD));
            panel.add(statusLabel, c);
            return panel;
        }

        private int addLabeledSpinner(
                JPanel panel,
                GridBagConstraints c,
                int col,
                String label,
                JSpinner spinner
        ) {
            c.gridx = col;
            c.weightx = 0;
            panel.add(new JLabel(label), c);
            c.gridx = col + 1;
            c.weightx = 0.4;
            panel.add(spinner, c);
            return col + 2;
        }

        private JPanel buildScoreboard() {
            JPanel panel = new JPanel(new GridBagLayout());
            panel.setBorder(BorderFactory.createTitledBorder("Live Fleet Scoreboard"));
            GridBagConstraints c = new GridBagConstraints();
            c.insets = new Insets(6, 12, 6, 12);
            c.gridy = 0;

            c.gridx = 0;
            panel.add(metricCaption("Active Virtual Threads"), c);
            c.gridx = 1;
            panel.add(vtLabel, c);
            c.gridx = 2;
            panel.add(metricCaption("Deliveries"), c);
            c.gridx = 3;
            panel.add(deliveriesLabel, c);
            c.gridx = 4;
            panel.add(metricCaption("Delivery Rate"), c);
            c.gridx = 5;
            panel.add(rateLabel, c);
            return panel;
        }

        private static JLabel metricCaption(String text) {
            JLabel label = new JLabel(text);
            label.setForeground(new Color(0x555555));
            return label;
        }

        private static JLabel metricValue(String text) {
            JLabel label = new JLabel(text);
            label.setFont(label.getFont().deriveFont(Font.BOLD, 18f));
            return label;
        }

        private SimulationConfig readConfigFromUi() {
            List<Cell> obstacles = parseObstacleList(obstaclesField.getText());
            return new SimulationConfig(
                    ((Number) widthSpinner.getValue()).intValue(),
                    ((Number) heightSpinner.getValue()).intValue(),
                    ((Number) robotsSpinner.getValue()).intValue(),
                    obstacles,
                    ((Number) tickSpinner.getValue()).longValue(),
                    ((Number) seedSpinner.getValue()).longValue()
            );
        }

        private void setControlsEnabled(boolean enabled) {
            widthSpinner.setEnabled(enabled);
            heightSpinner.setEnabled(enabled);
            robotsSpinner.setEnabled(enabled);
            tickSpinner.setEnabled(enabled);
            seedSpinner.setEnabled(enabled);
            obstaclesField.setEnabled(enabled);
            startButton.setEnabled(enabled);
            stopButton.setEnabled(!enabled);
        }

        private void startSimulation() {
            if (engine != null && engine.isRunning()) {
                return;
            }
            final SimulationConfig config;
            try {
                config = readConfigFromUi();
            } catch (RuntimeException ex) {
                statusLabel.setText("Invalid config: " + ex.getMessage());
                return;
            }

            stopSimulation();
            try {
                engine = new WarehouseEngine(config);
            } catch (RuntimeException ex) {
                statusLabel.setText("Failed to build warehouse: " + ex.getMessage());
                return;
            }
            canvas.bind(engine);
            engine.start();
            setControlsEnabled(false);
            statusLabel.setText("Running (" + config.robotCount() + " AGV virtual threads)");
            refreshScoreboard();
        }

        private void stopSimulation() {
            if (engine != null) {
                engine.stop();
            }
            setControlsEnabled(true);
            statusLabel.setText("Stopped");
            refreshScoreboard();
        }

        private void refreshScoreboard() {
            if (engine == null) {
                vtLabel.setText("0");
                deliveriesLabel.setText("0");
                rateLabel.setText("0.0/s");
                return;
            }
            vtLabel.setText(Long.toString(engine.activeVirtualThreads()));
            deliveriesLabel.setText(Long.toString(engine.deliveries()));
            rateLabel.setText(String.format(Locale.US, "%.1f/s", engine.deliveriesPerSecond()));
        }
    }

    // -------------------------------------------------------------------------
    // CLI parsing + main
    // -------------------------------------------------------------------------

    static List<Cell> parseObstacleList(String raw) {
        if (raw == null) {
            return List.of();
        }
        String trimmed = raw.trim();
        if (trimmed.isEmpty()) {
            return List.of();
        }
        String[] tokens = trimmed.split("[;|\\s]+");
        List<Cell> cells = new ArrayList<>();
        for (String token : tokens) {
            if (token.isBlank()) {
                continue;
            }
            cells.add(Cell.parse(token));
        }
        return cells;
    }

    static String formatObstacles(List<Cell> obstacles) {
        if (obstacles == null || obstacles.isEmpty()) {
            return "";
        }
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < obstacles.size(); i++) {
            if (i > 0) {
                sb.append(';');
            }
            sb.append(obstacles.get(i));
        }
        return sb.toString();
    }

    static SimulationConfig parseArgs(String[] args) {
        int width = SimulationConfig.DEFAULTS.width();
        int height = SimulationConfig.DEFAULTS.height();
        int robots = SimulationConfig.DEFAULTS.robotCount();
        List<Cell> obstacles = List.of();
        long tickMs = SimulationConfig.DEFAULTS.tickMillis();
        long seed = SimulationConfig.DEFAULTS.seed();

        for (int i = 0; i < args.length; i++) {
            String arg = args[i];
            switch (arg) {
                case "--width" -> width = Integer.parseInt(requireValue(args, ++i, arg));
                case "--height" -> height = Integer.parseInt(requireValue(args, ++i, arg));
                case "--robots" -> robots = Integer.parseInt(requireValue(args, ++i, arg));
                case "--obstacles" -> obstacles = parseObstacleList(requireValue(args, ++i, arg));
                case "--tick-ms" -> tickMs = Long.parseLong(requireValue(args, ++i, arg));
                case "--seed" -> seed = Long.parseLong(requireValue(args, ++i, arg));
                case "--help", "-h" -> {
                    printUsage();
                    System.exit(0);
                }
                default -> throw new IllegalArgumentException("Unknown argument: " + arg);
            }
        }

        return new SimulationConfig(width, height, robots, obstacles, tickMs, seed);
    }

    private static String requireValue(String[] args, int index, String flag) {
        if (index >= args.length) {
            throw new IllegalArgumentException("Missing value for " + flag);
        }
        return args[index];
    }

    private static void printUsage() {
        System.out.println("""
                Usage: java MapfWarehouseSimulator [options]

                  --width N             Grid width (default 40)
                  --height N            Grid height (default 30)
                  --robots N            Number of AGV virtual threads (default 16)
                  --obstacles LIST      Semicolon-separated shelf cells, e.g. 3,4;5,6
                                        (omit for procedural aisle shelves from --seed)
                  --tick-ms MS          Discrete hop / reservation tick (default 120)
                  --seed N              RNG seed for layout + spawns (default 42)
                  --help                Show this help
                """);
    }

    public static void main(String[] args) {
        final SimulationConfig config;
        try {
            config = parseArgs(args);
        } catch (RuntimeException ex) {
            System.err.println("Configuration error: " + ex.getMessage());
            printUsage();
            System.exit(1);
            return;
        }

        SwingUtilities.invokeLater(() -> {
            try {
                UIManager.setLookAndFeel(UIManager.getSystemLookAndFeelClassName());
            } catch (Exception ignored) {
                // Fall back to the default cross-platform L&F.
            }
            WarehouseFrame frame = new WarehouseFrame(config);
            frame.setVisible(true);
        });
    }
}
