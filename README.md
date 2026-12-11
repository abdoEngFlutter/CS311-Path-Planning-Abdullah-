# CS311 Path Planning - Dijkstra and A*

**Student:** Abdullah Hussien  
**ID:** 24030107  
**Course:** CS311 - Introduction to Theoretical Computer Science

## Project idea

This Python program finds a path from a start cell to a goal cell. It compares **Dijkstra** and **A star (A*)**. A map uses `0` for an open cell and `1` for a wall. The robot can move up, down, left, or right. Every move has a cost of 1.

## Run the program

1. Install Python 3.9 or newer.
2. Open a terminal in this project folder.
3. Run `python main.py` (on Windows, `py main.py` also works).
4. Read the path, cost, number of checked cells, and the map.

### Run the tests

Run `python -m unittest -v` (or `py -m unittest -v` on Windows). All tests should pass.

## Files

- `main.py` - sample maps and printed results.
- `algorithms.py` - Dijkstra, A*, and helper functions.
- `test_algorithms.py` - automated tests.
- `results/sample_output.txt` - saved output from the sample run.
- `results/test_output.txt` - saved output from the tests.
- `requirements.txt` - no external Python packages needed.

## Output symbols

- `S`: start point
- `G`: goal point
- `#`: wall
- `*`: selected path
- `.`: open cell

The output also shows total path cost and how many cells the algorithm checked. The maps are small examples made for this project. The output is **not** from the original IEEE paper.

## Main functions

- `neighbors()` finds the free cells near a cell.
- `dijkstra()` checks nodes by path cost from the start.
- `manhattan()` counts the estimated steps to the goal.
- `astar()` combines cost so far and the estimated cost to the goal.
- `make_path()` builds the route from the saved parent cells.

## Main difference

Dijkstra uses the path cost from the start. A* uses that cost **plus an estimate** of the steps left to the goal. With our simple map and unit step costs, both find shortest paths when a path exists.

## What is simplified?

The paper studies global path planning for a **simulated TurtleBot 3 in ROS**. This program is a **simplified educational grid version** of the two graph search methods. It does **not** run ROS, drive a TurtleBot, model motion, measure the same experimental metrics, or reproduce published robot results. Our sample outputs must not be presented as the paper's findings. The full paper PDF was not available during preparation, so paper-specific implementation details could not be verified.

## Research paper

Pedro M. de Assis Brasil et al., **“A Study on Global Path Planners Algorithms for the Simulated TurtleBot 3 Robot in ROS”**, IEEE LARS/SBR/WRE, 2020.

DOI: https://doi.org/10.1109/LARS/SBR/WRE51543.2020.9307003

## GitHub submission

Create a repository for this project, upload all files, and create clear commits. Add a GitHub Release or tag named `v1.0`. Share the repository link as directed by your teacher.

## Discussion practice

Be ready to explain what each symbol means, how Dijkstra works, what the A* guess does, what the tests show, and why this is simpler than a real ROS simulation. Read and understand the code before you submit it as your individual work.
