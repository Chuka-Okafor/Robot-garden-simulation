#  Robotic Garden Environment Simulation

> An autonomous robotic system that navigates, monitors, and manages a simulated garden environment built as part of Robot Programming coursework at Imo State University.

**Author:** Chuka Okafor | [github.com/Chuka-Okafor](https://github.com/Chuka-Okafor)  
**Course:** Robot Programming — Imo State University, 2025/2026  
**Language:** Python 3.8+

---

##  Project Overview

This project explores how a robot can be programmed to autonomously navigate, monitor, and respond to a simulated garden environment.

The robot integrates real time sensor inputs, adaptive control logic, and AI driven decision making to manage tasks like environmental monitoring and autonomous navigation across a defined space.

**The core challenge:** making a robot that doesn't just follow fixed rules but *adapts* based on what it senses in real time.

---

##  What It Does

- Simulates a structured 14×10 garden grid with defined zones
- Robot reads and responds to real time sensor data (adjacent cell detection)
- Uses BFS pathfinding for autonomous navigation to targets
- Applies adaptive control logic robot behaviour changes based on battery level, water tank, and nearby objects
- Logs every action to a timestamped file in `/logs`
- Displays a live ASCII visualisation in the terminal

---

##  Key Concepts Demonstrated

| Concept | Implementation |
|---------|---------------|
| **Sensor Integration** | Robot scans all 4 adjacent tiles every step |
| **Autonomous Navigation** | BFS (Breadth First Search) pathfinding to nearest plant or water |
| **Adaptive Control Logic** | 7-priority decision tree that changes behaviour based on state |
| **Environment Simulation** | Garden grid updates dynamically plants change state when watered |
| **Action Logging** | Every robot decision logged with timestamp and reasoning |

---

##  How the Simulation Works

The garden contains:
- `P` — Dry plants that need watering
- `v` — Watered plants (mission complete when all are `v`)
- `W` — Water sources for the robot to refill
- `#` — Obstacles the robot must navigate around
- `R` — The robot itself

The robot's decision priority each step:
1. Halt if battery critically low
2. Refill immediately if adjacent to water and tank is low
3. Water adjacent dry plant if tank is non empty
4. Navigate toward nearest dry plant
5. Navigate toward water source if tank is running low
6. Explore randomly if no immediate targets
7. Halt if completely stuck

---

##  How to Run

### 1. Clone the repo
```bash
git clone https://github.com/Chuka-Okafor/Robot-garden-simulation.git
cd Robot-garden-simulation
```

### 2. Run the simulation
```bash
python main.py
```

No external libraries required — uses Python standard library only.

---

##  Sample Output

```
══════════════════════════════════════════════════════
  ROBOTIC GARDEN SIMULATION  —  Step 0042
──────────────────────────────────────────────────────
  Battery : ████████░░   84%
  Water   : ██████████   50%
  Watered : 3/10 plants
══════════════════════════════════════════════════════
     0 1 2 3 4 5 6 7 8 9 0 1 2 3
    +───────────────────────────+
  0 |· · · # · · P · · · · W · ·|
  1 |· # · · · · · · · # · · · ·|
  2 |· · · · P · · · · · · · # ·|
  3 |· · # · · · · · W · · · · ·|
  4 |· · · · · R · · · · · · · ·|
  5 |· v · · · · · · · · P · · ·|
    +───────────────────────────+
  R=Robot  P=Dry plant  v=Watered  W=Water  #=Wall  ·=Empty
```

---

##  Project Structure

```
Robot-garden-simulation/
│
├── main.py            ← Full simulation (Garden, Robot, Sensors, Controller)
├── requirements.txt   ← No external dependencies needed
├── README.md          ← This file
└── logs/              ← Auto-created, stores timestamped action logs
```

---

##  Research Connection

This project directly informed my interest in **AI Security** — specifically the question of how autonomous systems behave when they encounter unexpected inputs or environmental conditions.

A robot that fails to handle an obstacle correctly, or makes wrong decisions when its sensors are unreliable, is a direct physical analogy to an AI model that behaves unpredictably under adversarial conditions.

---

##  Contact

**Chuka Okafor**  
📧 justindark13@gmail.com  
🔗 [github.com/Chuka-Okafor](https://github.com/Chuka-Okafor)
