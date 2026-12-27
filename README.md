# Parallel Ant Colony Optimization for Emergency Evacuation Path Planning

This project compares **Serial ACO**, **OpenMP ACO**, and **Pthreads ACO** for path planning on two-dimensional grid maps. All implementations use the same ACO parameters so that execution time, speedup, and parallel efficiency can be compared across map sizes and thread counts.

## Files

```text
final/
├── map_generator.cpp   # Generate feasible random grid maps
├── serial.cpp          # Sequential ACO baseline
├── openmp.cpp          # OpenMP parallel ACO
├── pthread.cpp         # POSIX Threads parallel ACO
└── maps/               # Input grid maps (required to run the examples)
    ├── 128/
    ├── 256/
    ├── 512/
    └── 1024/
```

The supplied `maps/` directories contain 10 input maps for each size. Files named `serial_*.txt`, `openmp_*.txt`, and `pthread_*.txt` in the original archive are **saved execution logs**, not source files or required inputs.

## Requirements

- Linux with a C++17-compatible `g++` compiler
- OpenMP support (`-fopenmp`)
- POSIX Threads support (`-pthread`)

The reported experiments used Debian GNU/Linux 12 and g++ 12.2.0 on an Intel Xeon Gold 6126 system.

## Build

Run from the `final/` directory:

```bash
g++ -O2 -std=c++17 map_generator.cpp -o map_generator
g++ -O2 -std=c++17 serial.cpp -o serial
g++ -O2 -std=c++17 -fopenmp openmp.cpp -o openmp
g++ -O2 -std=c++17 -pthread pthread.cpp -o pthread
```

## Run

The main experimental setting is **200 ants and 30 iterations**, with an optional ACO random seed (default: `42`).

```bash
# Serial ACO
./serial maps/128/map_128_seed1.txt 200 30 42

# OpenMP ACO (4 threads)
./openmp maps/128/map_128_seed1.txt 200 30 4 42

# Pthreads ACO (4 threads)
./pthread maps/128/map_128_seed1.txt 200 30 4 42
```

Command-line formats:

```text
./serial  <map_file> <num_ants> <iterations> [seed]
./openmp  <map_file> <num_ants> <iterations> <threads> [seed]
./pthread <map_file> <num_ants> <iterations> <threads> [seed]
```

To create an input map (size `128`, obstacle probability `0.20`, map seed `1`):

```bash
mkdir -p maps/128
./map_generator 128 0.20 1 maps/128/map_128_seed1.txt
```

The generator places the start at the top-left and the exit at the bottom-right, and checks that a route exists.

## Experiment Configuration

| Setting | Value |
|---|---|
| Map sizes | 128×128, 256×256, 512×512, 1024×1024 |
| Maps per size | 10 |
| Obstacle probability | 20% |
| Ants | 200 |
| Iterations | 30 |
| ACO seed | 42 |
| Alpha / Beta | 1.0 / 3.0 |
| Evaporation rate | 0.30 |
| Thread counts | 2, 4, 8, 16 (parallel variants) |
| Configurations | 1 Serial + 4 OpenMP + 4 Pthreads per map |
| Total runs | 4 × 10 × 9 = 360 |

Outputs include the best path cost and execution time. For consistent comparisons, use the **same map file and ACO seed** across all three executables.

## Submission Notes

- **Keep:** the four `.cpp` files and the `maps/` input directories if the grader will run the supplied test maps.
- **Optional:** compiled binaries (`serial`, `openmp`, `pthread`, `map_generator`), which can be regenerated using the build commands above.
- **Usually unnecessary:** root-level `serial_*.txt`, `openmp_*.txt`, and `pthread_*.txt` execution logs. Keep them only if the assignment asks for raw results or reproducibility evidence.
- The `.txt` **map inputs are different from logs**: do not delete `maps/*/*.txt` unless the grader will regenerate them with `map_generator`.
