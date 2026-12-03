# C++ Graph Pathfinder

An educational weighted-graph implementation of Floyd–Warshall all-pairs shortest paths.

## Requirements

C++17 compiler.

## Getting started

```bash
git clone https://github.com/MisaghMomeniB/Graph-Pathfinder-Cpp.git
cd Graph-Pathfinder-Cpp
g++ -std=c++17 src/main.cpp -o graph_program
# Create graph_input.txt as described below
./graph_program
```

## Features and usage

The input file starts with 0 for undirected or 1 for directed edges, followed by source, destination and weight per line. Example: 1\nA B 2\nB C 3\nA C 10. The program prints adjacency and distance matrices and prompts for start and goal nodes.

## Project structure

src/main.cpp — graph model, matrix algorithm and path query; graph_input.txt — expected input.

## Limitations and development notes

Current build blocker: reconstructPath references next, but next is local to floydWarshall. Move the reconstruction matrix into Graph and handle negative cycles before querying paths. The compile command is a proposed validation step, not a confirmed working build. Complexity is O(V³) time and O(V²) space.

## Contributing

Report issues with reproducible steps and submit focused pull requests describing the change and validation performed. Respect existing project licenses and attribution.
