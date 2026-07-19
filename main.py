"""
Robotic Garden Environment Simulation
======================================
Author  : Chuka Okafor
GitHub  : github.com/Chuka-Okafor
Course  : Robot Programming — Imo State University

A simulation of an autonomous robot navigating a garden environment.
The robot uses sensor inputs to detect plants, water sources, and obstacles,
then makes adaptive decisions about where to move and what actions to take.

Key Concepts Demonstrated
--------------------------
  Sensor Integration    : Robot reads environment in real-time
  Autonomous Navigation : Robot plans and executes movement independently
  Adaptive Control      : Robot behaviour changes based on internal state
  Environment Simulation: Garden state updates dynamically each step

Run
---
  python main.py
"""

import random
import time
import os
import logging
from datetime import datetime
from pathlib import Path
from collections import deque
from enum import Enum

# ─────────────────────────────────────────────────────────────
# LOGGING  (console + file)
# ─────────────────────────────────────────────────────────────
LOGS_DIR  = Path("logs")
LOGS_DIR.mkdir(exist_ok=True)
_stamp    = datetime.now().strftime("%Y%m%d_%H%M%S")

logging.basicConfig(
    level   = logging.INFO,
    format  = "%(asctime)s [%(levelname)s] %(message)s",
    handlers=[
        logging.FileHandler(LOGS_DIR / f"simulation_{_stamp}.log"),
    ]
)
logger = logging.getLogger(__name__)


# ─────────────────────────────────────────────────────────────
# CONFIGURATION
# ─────────────────────────────────────────────────────────────
GARDEN_W     = 14
GARDEN_H     = 10
NUM_PLANTS   = 10
NUM_OBSTACLE = 8
NUM_WATER    = 2

MAX_BATTERY  = 100
MAX_TANK     = 50
MOVE_COST    = 2      # battery per move
WATER_COST   = 5      # battery per watering action
REFILL_GAIN  = 50     # water added per refill
WATER_USE    = 5      # water used per plant watered


# ─────────────────────────────────────────────────────────────
# CELL TYPES
# ─────────────────────────────────────────────────────────────
class Cell(Enum):
    EMPTY     = "·"
    PLANT_DRY = "P"
    PLANT_WET = "v"
    WATER_SRC = "W"
    OBSTACLE  = "#"


DIRS = {
    "north": ( 0, -1),
    "south": ( 0,  1),
    "east" : ( 1,  0),
    "west" : (-1,  0),
}


# ─────────────────────────────────────────────────────────────
# GARDEN  (environment)
# ─────────────────────────────────────────────────────────────
class Garden:
    """
    The garden is a 2-D grid of cells.
    On creation it is randomly populated with plants,
    water sources, and obstacles.
    """

    def __init__(self, seed=42):
        random.seed(seed)
        self.grid = [
            [Cell.EMPTY] * GARDEN_W for _ in range(GARDEN_H)
        ]
        self._populate()

    # ── internal ─────────────────────────────────────────────

    def _place(self, cell_type, count, taken):
        placed = 0
        while placed < count:
            x = random.randint(0, GARDEN_W - 1)
            y = random.randint(0, GARDEN_H - 1)
            if (x, y) not in taken:
                self.grid[y][x] = cell_type
                taken.add((x, y))
                placed += 1

    def _populate(self):
        taken = set()
        # leave top-left corner for robot start
        taken.add((0, 0))
        self._place(Cell.OBSTACLE,  NUM_OBSTACLE, taken)
        self._place(Cell.WATER_SRC, NUM_WATER,    taken)
        self._place(Cell.PLANT_DRY, NUM_PLANTS,   taken)

    # ── queries ───────────────────────────────────────────────

    def at(self, x, y):
        return self.grid[y][x]

    def set(self, x, y, cell):
        self.grid[y][x] = cell

    def in_bounds(self, x, y):
        return 0 <= x < GARDEN_W and 0 <= y < GARDEN_H

    def walkable(self, x, y):
        return self.in_bounds(x, y) and self.grid[y][x] != Cell.OBSTACLE

    def count(self, cell_type):
        return sum(
            1 for row in self.grid for c in row if c == cell_type
        )

    def find_nearest(self, sx, sy, target_type):
        """
        BFS from (sx, sy) to nearest cell of target_type.
        Returns (tx, ty, path_list) or None if unreachable.
        """
        visited = {(sx, sy)}
        queue   = deque([(sx, sy, [])])

        while queue:
            x, y, path = queue.popleft()

            if self.grid[y][x] == target_type:
                return (x, y, path)

            for dx, dy in DIRS.values():
                nx, ny = x + dx, y + dy
                if (nx, ny) not in visited and self.walkable(nx, ny):
                    visited.add((nx, ny))
                    queue.append((nx, ny, path + [(nx, ny)]))

        return None

    # ── rendering ─────────────────────────────────────────────

    def render(self, rx, ry, step, battery, water, watered):
        """Return the garden grid as a printable string."""
        col_header = "     " + " ".join(
            str(i % 10) for i in range(GARDEN_W)
        )
        divider    = "    +" + "─" * (GARDEN_W * 2 - 1) + "+"

        lines = [
            "",
            "═" * 54,
            f"  ROBOTIC GARDEN SIMULATION  —  Step {step:04d}",
            "─" * 54,
            f"  Battery : {'█' * (battery // 10)}{'░' * (10 - battery // 10)}"
            f"  {battery:3d}%",
            f"  Water   : {'█' * (water    // 5)} {'░' * (10 - water // 5)}"
            f"  {water:3d}%",
            f"  Watered : {watered}/{NUM_PLANTS} plants",
            "═" * 54,
            col_header,
            divider,
        ]

        for y, row in enumerate(self.grid):
            row_str = f" {y:2d} |"
            for x, cell in enumerate(row):
                if x == rx and y == ry:
                    row_str += "R "
                else:
                    row_str += cell.value + " "
            lines.append(row_str.rstrip() + "|")

        lines.append(divider)
        lines.append(
            "  R=Robot  P=Dry plant  v=Watered  W=Water  #=Wall  ·=Empty"
        )
        return "\n".join(lines)


# ─────────────────────────────────────────────────────────────
# SENSORS
# ─────────────────────────────────────────────────────────────
class Sensors:
    """
    Simulates the robot's onboard sensor array.
    Reads adjacent cells and provides pathfinding assistance.
    """

    def __init__(self, garden: Garden):
        self.garden = garden

    def scan(self, x, y):
        """
        Return a dict mapping direction → Cell for all four
        adjacent tiles. Walls return Cell.OBSTACLE.
        """
        readings = {}
        for name, (dx, dy) in DIRS.items():
            nx, ny = x + dx, y + dy
            if self.garden.in_bounds(nx, ny):
                readings[name] = (self.garden.at(nx, ny), nx, ny)
            else:
                readings[name] = (Cell.OBSTACLE, nx, ny)
        return readings

    def telemetry(self, robot, garden):
        """Full sensor report for this tick."""
        return {
            "pos"       : (robot.x, robot.y),
            "battery"   : robot.battery,
            "water"     : robot.water,
            "adjacent"  : self.scan(robot.x, robot.y),
            "dry_plants": garden.count(Cell.PLANT_DRY),
        }


# ─────────────────────────────────────────────────────────────
# ADAPTIVE CONTROLLER
# ─────────────────────────────────────────────────────────────
class Controller:
    """
    Adaptive control logic.

    Decision priority:
      1. Halt if battery critical
      2. Refill immediately if adjacent to water AND tank low
      3. Water adjacent dry plant if tank non-empty
      4. Navigate to nearest dry plant (if water OK)
      5. Navigate to nearest water source (if tank low)
      6. Random valid move (exploration fallback)
      7. Halt if no moves exist
    """

    def decide(self, robot, garden, sensors):
        data    = sensors.telemetry(robot, garden)
        battery = data["battery"]
        water   = data["water"]
        adj     = data["adjacent"]
        dry     = data["dry_plants"]

        # 1. Critical battery
        if battery < MOVE_COST:
            return ("halt", None,
                    "Battery critical — shutting down")

        # 2. Refill if adjacent to water and tank low
        for name, (cell, nx, ny) in adj.items():
            if cell == Cell.WATER_SRC and water <= 15:
                return ("refill", (nx, ny),
                        f"Tank low ({water}%) — refilling at water source ({nx},{ny})")

        # 3. Water adjacent dry plant
        if water > 0:
            for name, (cell, nx, ny) in adj.items():
                if cell == Cell.PLANT_DRY:
                    return ("water", (nx, ny),
                            f"Watering dry plant at ({nx},{ny})")

        # 4. Navigate to nearest dry plant
        if dry > 0 and water > 0:
            result = garden.find_nearest(robot.x, robot.y, Cell.PLANT_DRY)
            if result:
                _, _, path = result
                if path:
                    return ("move", path[0],
                            f"Heading to dry plant — {dry} remaining")

        # 5. Navigate to water
        if water < 20:
            result = garden.find_nearest(robot.x, robot.y, Cell.WATER_SRC)
            if result:
                _, _, path = result
                if path:
                    return ("move", path[0],
                            f"Tank low ({water}%) — heading to refill")

        # 6. Explore
        options = [
            (nx, ny)
            for _, (dx, dy) in DIRS.items()
            for nx, ny in [(robot.x + dx, robot.y + dy)]
            if garden.walkable(nx, ny)
        ]
        if options:
            target = random.choice(options)
            return ("move", target, "Exploring — no immediate targets")

        # 7. Stuck
        return ("halt", None, "No valid moves — halting")


# ─────────────────────────────────────────────────────────────
# ROBOT
# ─────────────────────────────────────────────────────────────
class Robot:
    """
    The autonomous robot agent.
    Owns sensors, controller, and actuators.
    Executes one action per simulation step.
    """

    def __init__(self, garden: Garden):
        self.battery    = MAX_BATTERY
        self.water      = MAX_TANK
        self.x, self.y  = 0, 0
        self.steps      = 0
        self.log        = []

        self.sensors    = Sensors(garden)
        self.controller = Controller()

    # ── actuators ────────────────────────────────────────────

    def _move(self, tx, ty):
        self.x, self.y  = tx, ty
        self.battery   -= MOVE_COST

    def _refill(self):
        self.water   = min(MAX_TANK, self.water + REFILL_GAIN)
        self.battery -= MOVE_COST

    def _water_plant(self, garden, tx, ty):
        if garden.at(tx, ty) == Cell.PLANT_DRY:
            garden.set(tx, ty, Cell.PLANT_WET)
            self.water   -= WATER_USE
            self.battery -= WATER_COST

    # ── main step ────────────────────────────────────────────

    def step(self, garden):
        """
        Ask the controller for an action, execute it,
        log the result.  Returns False if simulation should stop.
        """
        self.steps += 1
        action, target, reason = self.controller.decide(
            self, garden, self.sensors
        )

        entry = {
            "step"  : self.steps,
            "action": action,
            "reason": reason,
            "pos"   : (self.x, self.y),
            "bat"   : self.battery,
            "water" : self.water,
        }

        if action == "halt":
            logger.info(f"[{self.steps:04d}] HALT     | {reason}")
            self.log.append(entry)
            return False

        elif action == "move":
            tx, ty = target
            self._move(tx, ty)
            logger.info(
                f"[{self.steps:04d}] MOVE → ({tx},{ty}) | bat={self.battery}% | {reason}"
            )

        elif action == "refill":
            self._refill()
            logger.info(
                f"[{self.steps:04d}] REFILL   | tank={self.water}% | {reason}"
            )

        elif action == "water":
            tx, ty = target
            self._water_plant(garden, tx, ty)
            logger.info(
                f"[{self.steps:04d}] WATER    | plant ({tx},{ty}) | tank={self.water}% | {reason}"
            )

        self.log.append(entry)
        return True


# ─────────────────────────────────────────────────────────────
# SIMULATION RUNNER
# ─────────────────────────────────────────────────────────────
def run(max_steps=300, delay=0.15):
    garden = Garden(seed=42)
    robot  = Robot(garden)

    logger.info(
        f"Simulation start | garden {GARDEN_W}x{GARDEN_H} | "
        f"plants={NUM_PLANTS} | obstacles={NUM_OBSTACLE}"
    )

    running = True
    step    = 0

    while running and step < max_steps:
        step += 1
        watered = garden.count(Cell.PLANT_WET)

        # ── render ──
        os.system("cls" if os.name == "nt" else "clear")
        print(garden.render(
            robot.x, robot.y, step,
            robot.battery, robot.water, watered
        ))

        # ── check win / lose ──
        if garden.count(Cell.PLANT_DRY) == 0:
            print(f"\n  ✅  MISSION COMPLETE — all {NUM_PLANTS} plants watered in {step} steps!\n")
            logger.info(f"MISSION COMPLETE — steps={step}")
            break

        if robot.battery < MOVE_COST:
            print(f"\n  🔋  BATTERY DEPLETED — simulation ended at step {step}\n")
            logger.info(f"BATTERY DEPLETED — steps={step}")
            break

        # ── tick ──
        running = robot.step(garden)
        time.sleep(delay)

    # ── final report ──
    watered  = garden.count(Cell.PLANT_WET)
    coverage = watered / NUM_PLANTS * 100
    report = (
        f"\n{'═'*54}\n"
        f"  FINAL REPORT\n"
        f"{'─'*54}\n"
        f"  Total steps      : {step}\n"
        f"  Plants watered   : {watered}/{NUM_PLANTS}  ({coverage:.0f}%)\n"
        f"  Battery used     : {MAX_BATTERY - robot.battery}%\n"
        f"  Battery remaining: {robot.battery}%\n"
        f"  Actions logged   : {len(robot.log)}\n"
        f"  Log file         : logs/\n"
        f"{'═'*54}\n"
    )
    print(report)
    logger.info(
        f"FINAL | steps={step} | watered={watered}/{NUM_PLANTS} | bat={robot.battery}%"
    )


# ─────────────────────────────────────────────────────────────
# ENTRY POINT
# ─────────────────────────────────────────────────────────────
if __name__ == "__main__":
    print("\n  Robotic Garden Environment Simulation")
    print("  Chuka Okafor | github.com/Chuka-Okafor\n")
    run(max_steps=300, delay=0.15)
