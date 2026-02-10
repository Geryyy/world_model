# World Model

## Purpose

This repository provides a **standalone, estimator-agnostic world model** for robotics.

Its role is to act as a **persistent, probabilistic memory of the scene**, sitting between low-level pose estimation and high-level task planning.

It is **not**:
- a perception module
- a tracker
- a planner

Instead, it **stores, updates, and reasons about object beliefs over time**.

---

## Core Idea

> **Estimators estimate.**
> **The world model remembers.**
> **Planners decide.**

Pose estimators (vision, ICP, factor graphs, FK, etc.) produce pose hypotheses.
The world model:
- associates them to persistent objects
- updates probabilistic beliefs
- enforces semantic state rules
- exposes clean queries to planners

The core library is **pure C++**, **ROS-independent**, and designed to be unit-tested and debugged standalone.

---

## Object Representation

Each object is represented as a persistent entity with:

- **ID** (stable across time)
- **object class** (semantic type)
- **pose belief** (mean + covariance)
- **semantic state** (`FREE`, `GRASPED`, `ASSEMBLED`)
- **existence probability** (persistence under occlusion)

Objects are owned by the world model — not by sensors.

---

## Pose Belief & Math

Poses live on **SE(3)** and are handled correctly using Lie theory:

- Mean: `Eigen::Isometry3d`
- Covariance: `6×6` matrix in the tangent space `se(3)`

Updates follow the standard manifold pattern:

1. Compute relative pose error in SE(3)
2. Map to tangent space with `log()`
3. Apply Kalman-style correction in `se(3)`
4. Map back with `exp()`

All covariance operations use **LDLT factorization** (no explicit matrix inversion), ensuring numerical robustness and Eigen compatibility.

This is fully compatible with EKFs and GTSAM-style factor graphs.

---

## Data Association

Incoming pose updates are **anonymous hypotheses**.

The world model maps them to existing objects using:

- semantic gating (object class)
- state gating (who is allowed to update what)
- Mahalanobis distance in `se(3)`
- ambiguity rejection

If no object matches, a new one is spawned.

There is **no Hungarian algorithm** — association is event-based, probabilistic, and state-aware.

---

## Semantic States

Each object has a lifecycle state:

- **FREE** – updated by perception
- **GRASPED** – updated by graph / kinematics
- **ASSEMBLED** – frozen (no updates)

The world model enforces estimator authority based on state, preventing conflicting updates.

---

## Persistence

Objects decay over time when not observed.

- Existence probability increases with consistent updates
- Decays when observations stop
- Objects are removed below a threshold
- ASSEMBLED objects are persistent by design

This prevents flickering objects while allowing ghost removal.

---

## Query Interface

Planners interact via **queries**, not subscriptions.

Typical queries:
- "Give me all free blocks"
- "Which objects are stable enough to grasp?"
- "What is already assembled?"

Returned data includes pose belief, state, and confidence — never internal implementation details.

---

## Project Structure

```
world_model/
├── include/world_model/   # Public headers
├── src/                  # Core implementation
├── tests/                # Standalone unit tests
├── examples/             # Demo programs
└── CMakeLists.txt
```

---

## Build & Run

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build

./build/demo_standalone
./build/test_association
./build/test_persistence
```

---

## Intended Extensions

- ROS 2 wrapper (`world_model_ros`)
- Kalman-filter-based estimators
- GTSAM factor-graph fusion
- Serialization (YAML / JSON)
- Planner integration (BT, symbolic, RL)

The core world model is designed to remain unchanged as these are added.

---

## Philosophy

This repository exists to **keep estimation, memory, and decision-making separate**.

If you only remember one thing:

> **The world model does not estimate reality — it curates it.**
