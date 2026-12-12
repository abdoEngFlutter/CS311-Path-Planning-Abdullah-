# CS311 Phase 2 - Global Path Planning

**Student:** Abdullah Hussien  
**Student ID:** 24030107  
**Course:** CS311 - Introduction to Theoretical Computer Science

## Research paper

Chaari, I., Koubaa, A., Bennaceur, H., Ammar, A., Alajlan, M., & Youssef, H. (2017).  
**Design and Performance Analysis of Global Path Planning Techniques for Autonomous Mobile Robots in Grid Environments.**  
*International Journal of Advanced Robotic Systems.*  
DOI: https://doi.org/10.1177/1729881416663663

Official paper: https://journals.sagepub.com/doi/10.1177/1729881416663663

## Project goal

This project provides an educational Python implementation of grid-based path planning. It compares standard A* with a simplified implementation of Relaxed A* (RA*), the main algorithm proposed and evaluated in the paper.

## Important scope note

This is **not** a full reproduction of the authors' C++ iPath library or their ROS integration. It is a small Python implementation of the central RA* idea so that the algorithm can be studied, run, and tested in CS311.

The paper's RA* relaxation assigns a cell's `g` score on its first discovery and does not repeatedly update an already discovered cell. This can reduce computation, but RA* does not guarantee an optimal path.

Implementation choices in this educational version:
- 8-connected grid movement.
- Straight move cost = 1; diagonal move cost = square root of 2.
- Diagonal corner-cutting is blocked.
- Euclidean heuristic.
- Tie-break factor `1 + 1 / (rows + columns)`.
- Parent pointers are stored to reconstruct a valid path. The paper describes reconstructing from the `g`-score map, so this is a documented simplification.

## Files

- `main.py` - runs sample maps and prints A* and RA* results.
- `algorithms.py` - validation, neighbors, path reconstruction, A*, RA*, and map drawing.
- `test_algorithms.py` - unit tests for valid paths, obstacles, no path, and invalid input.
- `results/sample_output.txt` - example output from the program.
- `results/test_output.txt` - test run output.
- `requirements.txt` - no third-party packages are needed.

## Requirements

Python 3.9 or newer. No external libraries are required.

## Run the program

```bash
py main.py
```

## Run tests

```bash
py -m unittest -v
```

## How to read the output

- `Path cost` - total movement cost of the returned path.
- `Expanded cells` - number of cells removed from the priority queue and processed.
- `S` - start cell.
- `G` - goal cell.
- `#` - obstacle.
- `*` - returned path.
- `.` - free cell not on the returned path.

## Relation to the paper

The paper studies A*, RA*, Genetic Algorithm (GA), Tabu Search (TS), and Neural Network (NN) approaches, as well as hybrid planners. It also integrates RA* into ROS and compares it with `navfn`.

This student implementation focuses on A* and RA* only. It does not claim to reproduce GA, TS, NN, the hybrid methods, the iPath C++ experiments, or the ROS navigation-stack experiment.

## Reference result from the paper

The paper reports that, in its ROS Willow Garage map experiment, RA* was faster than `navfn` in 82.5% of tested cases. Its average execution time was 9.95 ms compared with 16.08 ms for `navfn`, while the average path was about 5% longer. These are **published paper results**, not results produced by this Python program.

## Academic integrity

The implementation is an educational adaptation. The student should understand the code, explain the simplifications, and be able to run the program and tests during the individual discussion.
