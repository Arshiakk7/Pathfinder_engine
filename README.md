#  Heuristic Graph Pathfinding Agent Search Engine

> **Task 3 — Progree AI Internship**  
> A from-scratch implementation of A* Search and Dijkstra's Algorithm with performance metrics tracking across multiple grid maze configurations.

---

## 📌 What This Project Does

This project builds an **optimization search framework** that enables agents to navigate complex grid mazes efficiently using heuristic pathfinding algorithms. The engine:

- Generates random obstacle grid mazes with configurable density
- Runs **A\* Search** (Manhattan distance heuristic) and **Dijkstra's Algorithm** from scratch
- Tracks **step count, runtime (ms), and nodes expanded** per run
- Compares both algorithms across 4 different maze scenarios
- Visualizes the maze and path directly in the terminal

---

## 🧠 Algorithms Implemented

### A* Search
Uses a **Manhattan distance heuristic** to guide exploration toward the goal. Expands the most promising nodes first → finds the optimal path faster with fewer nodes explored.

```
f(n) = g(n) + h(n)
g(n) = cost from start to current node
h(n) = Manhattan distance to goal (heuristic)
```

### Dijkstra's Algorithm
Explores all reachable nodes by cost with **no heuristic**. Guaranteed optimal but explores more of the grid — acts as the baseline for comparison.

---

## 📁 Project Structure

```
task3/
└── pathfinding_engine.py    # Full engine — algorithms, metrics, visualizer, test runner
```

---

## ▶️ How to Run

**No external libraries required — pure Python stdlib!**

```bash
# Python 3.10+ recommended
python pathfinding_engine.py
```

---

## 🧪 Test Scenarios

| # | Grid Size | Obstacle Density | Route |
|---|-----------|-----------------|-------|
| S1 | 10 × 10 | 15% | (0,0) → (9,9) |
| S2 | 15 × 20 | 28% | (0,0) → (14,19) |
| S3 | 20 × 30 | 35% | (0,0) → (19,29) |
| S4 | 20 × 20 | 25% | (19,0) → (0,19) |

---

## 📊 Sample Results

```
============================================================
  FINAL COMPARISON TABLE
============================================================
  Scenario  Algorithm    Steps   Nodes    Time(ms)
  -------- ------------ ------  -------  ----------
  S1        A* Search      18       77       0.338
  S1        Dijkstra       18       88       0.307

  S2        A* Search      51      154       0.396
  S2        Dijkstra       51      189       0.515

  S3        A* Search      52      185       0.408
  S3        Dijkstra       52      252       0.561

  S4        A* Search      38      144       0.344
  S4        Dijkstra       38      287       4.598
============================================================
```

> ✅ Both algorithms always find the **same optimal path**  
> 🚀 A\* expands up to **2× fewer nodes** than Dijkstra — advantage grows with grid size

---

## 🖥️ Terminal Visualization

```
  ┌──────────────────────┐
  │       A* Path        │
  ├──────────────────────┤
  │S ··············████│
  │      ██      ····██│
  │██          ██  ····│
  │          ██      ··│
  │    ██            ··│
  │                  ··│
  │  ████            ··│
  │                  G │
  └──────────────────────┘
     S=Start  G=Goal  ██=Wall  ··=Path
```

---

## 🔧 Customization

In the `SCENARIOS` list inside `pathfinding_engine.py`:

| Parameter | What it does |
|-----------|-------------|
| `density` | Obstacle density (0.0 – 0.55). Higher = harder maze |
| `seed` | Random seed for maze generation. Change for different layouts |
| `rows` / `cols` | Grid dimensions |
| `start` / `goal` | Custom start and goal positions |

---

## 📚 Key Concepts Covered

- Priority queue (min-heap) using Python's `heapq`
- Heuristic functions and admissibility
- Graph traversal and path reconstruction via `came_from` map
- Performance benchmarking with `time.perf_counter()`
- ASCII grid visualization

---

## 🛠️ Tech Stack

- **Language:** Python 3.10+
- **Libraries:** `heapq`, `time`, `random` (all stdlib — no installs needed)
- **Concepts:** Heuristic search, graph traversal, agent navigation, performance metrics

---

## 👩‍💻 Author

**Arshia** — AI Student & Intern @ Progree  
