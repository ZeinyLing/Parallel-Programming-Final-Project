# Parallel Programming Final Project

- Parallel Ant Colony Optimization for Emergency Evacuation Path Planning under Different Map Sizes
- 38組
- 314551087 黃奕睿
- 413551039 蘇智海
- 314552041 葉又齊

This project compares **Serial ACO**, **OpenMP ACO**, and **Pthreads ACO** for path planning on two-dimensional grid maps. All implementations use the same ACO parameters so that execution time, speedup, and parallel efficiency can be compared across map sizes and thread counts.

## Files

```text
├── 38.pdf              # Report
├── map_generator.cpp   # Generate feasible random grid maps
├── serial.cpp          # Sequential ACO baseline
├── openmp.cpp          # OpenMP parallel ACO
├── pthread.cpp         # POSIX Threads parallel ACO
├── figures        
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

Run from the directory:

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

## Results

The experimental results are summarized in the following figures:

- `figures/aco_execution_time.png`: Execution time comparison of Serial, OpenMP, and Pthreads across different map sizes and thread counts.
- `figures/aco_speedup.png`: Speedup of OpenMP and Pthreads relative to the Serial baseline.
- `figures/aco_efficiency.png`: Parallel efficiency of OpenMP and Pthreads under different thread counts.

### Summary of Findings

- OpenMP achieved the best execution time on the 128×128, 256×256, and 512×512 maps, especially with 4 threads.
- Pthreads achieved the best execution time on the 1024×1024 map, with 4 threads giving the best overall result.
- The maximum observed speedup was **3.931×**, achieved by Pthreads on the 1024×1024 map with 4 threads.
- Increasing the number of threads did not always improve performance. In many cases, performance decreased at 8 or 16 threads due to synchronization and memory overhead.
- Parallel efficiency was generally highest at 2 or 4 threads and dropped significantly at higher thread counts.

### Figures

![Execution Time](figures/aco_execution_time.png)

![Speedup](figures/aco_speedup.png)

![Parallel Efficiency](figures/aco_efficiency.png)
