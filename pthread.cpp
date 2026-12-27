#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <pthread.h>
#include <random>
#include <string>
#include <vector>

using namespace std;

struct Position {
    int r, c;

    bool operator==(const Position& other) const {
        return r == other.r && c == other.c;
    }
};

struct AntResult {
    bool success = false;
    double cost = numeric_limits<double>::infinity();
    vector<Position> path;
};

class ACO;

struct ThreadData {
    ACO* aco = nullptr;
    int tid = 0;
};

class ACO {
private:
    int N = 0;
    int numAnts;
    int iterations;
    int numThreads;

    double alpha = 1.0;
    double beta  = 3.0;
    double rho   = 0.30;
    double Q     = 100.0;

    vector<string> grid;
    vector<vector<double>> pheromone;

    Position start{};
    Position goal{};

    unsigned baseSeed;

    vector<AntResult> ants;

    vector<pthread_t> threads;
    vector<ThreadData> threadData;

    pthread_barrier_t barrier;

    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    AntResult globalBest;

public:
    ACO(
        const string& mapFile,
        int antsCount,
        int iters,
        int threadsCount,
        unsigned seed = 42
    )
        : numAnts(antsCount),
          iterations(iters),
          numThreads(threadsCount),
          baseSeed(seed)
    {
        loadMap(mapFile);

        pheromone.assign(
            N,
            vector<double>(N, 1.0)
        );

        ants.resize(numAnts);

        threads.resize(numThreads);
        threadData.resize(numThreads);

        if (pthread_barrier_init(
                &barrier,
                nullptr,
                numThreads + 1
            ) != 0) {

            cerr << "pthread_barrier_init failed\n";
            exit(1);
        }
    }

    ~ACO() {
        pthread_barrier_destroy(&barrier);
    }

    void loadMap(const string& filename) {
        ifstream fin(filename);

        if (!fin) {
            cerr << "Cannot open map file: "
                 << filename << '\n';
            exit(1);
        }

        fin >> N;

        if (N <= 0) {
            cerr << "Invalid map size\n";
            exit(1);
        }

        grid.resize(N);

        bool foundStart = false;
        bool foundGoal = false;

        for (int r = 0; r < N; r++) {
            fin >> grid[r];

            if ((int)grid[r].size() != N) {
                cerr << "Invalid map row at "
                     << r << '\n';
                exit(1);
            }

            for (int c = 0; c < N; c++) {

                if (grid[r][c] == 'S') {
                    start = {r, c};
                    foundStart = true;
                }

                if (grid[r][c] == 'E') {
                    goal = {r, c};
                    foundGoal = true;
                }
            }
        }

        if (!foundStart || !foundGoal) {
            cerr << "Map must contain S and E\n";
            exit(1);
        }
    }

    bool valid(int r, int c) const {
        return r >= 0 &&
               r < N &&
               c >= 0 &&
               c < N &&
               grid[r][c] != '#';
    }

    double heuristic(int r, int c) const {
        int d =
            abs(goal.r - r) +
            abs(goal.c - c);

        return 1.0 / (d + 1.0);
    }

    AntResult constructPath(mt19937& rng) const {

        AntResult result;

        vector<vector<bool>> visited(
            N,
            vector<bool>(N, false)
        );

        vector<Position> path;

        Position current = start;

        path.push_back(current);
        visited[current.r][current.c] = true;

        const int maxSteps = N * N * 4;
        int steps = 0;

        while (!path.empty() &&
               steps < maxSteps) {

            current = path.back();

            if (current == goal) {

                result.success = true;
                result.path = path;

                result.cost =
                    static_cast<double>(
                        path.size() - 1
                    );

                return result;
            }

            vector<Position> candidates;
            vector<double> weights;

            candidates.reserve(4);
            weights.reserve(4);

            for (int d = 0; d < 4; d++) {

                int nr = current.r + dr[d];
                int nc = current.c + dc[d];

                if (!valid(nr, nc))
                    continue;

                if (visited[nr][nc])
                    continue;

                double tau =
                    pow(
                        pheromone[nr][nc],
                        alpha
                    );

                double eta =
                    pow(
                        heuristic(nr, nc),
                        beta
                    );

                double weight = tau * eta;

                candidates.push_back(
                    {nr, nc}
                );

                weights.push_back(
                    weight
                );
            }

            if (!candidates.empty()) {

                discrete_distribution<int> choose(
                    weights.begin(),
                    weights.end()
                );

                int index = choose(rng);

                Position next =
                    candidates[index];

                visited[next.r][next.c] = true;

                path.push_back(next);
            }
            else {
                path.pop_back();
            }

            steps++;
        }

        return result;
    }

    void evaporateRange(
        int beginRow,
        int endRow
    ) {
        for (int r = beginRow;
             r < endRow;
             r++) {

            for (int c = 0;
                 c < N;
                 c++) {

                if (grid[r][c] == '#')
                    continue;

                pheromone[r][c] *=
                    (1.0 - rho);

                if (pheromone[r][c] < 1e-8)
                    pheromone[r][c] = 1e-8;
            }
        }
    }

    void deposit() {

        for (const auto& ant : ants) {

            if (!ant.success)
                continue;

            if (ant.cost <= 0.0)
                continue;

            double delta =
                Q / ant.cost;

            for (const auto& p :
                 ant.path) {

                pheromone[p.r][p.c] +=
                    delta;
            }
        }
    }

    void updateBest(
        int iter
    ) {
        int successCount = 0;

        for (int i = 0;
             i < numAnts;
             i++) {

            if (!ants[i].success)
                continue;

            successCount++;

            if (ants[i].cost <
                globalBest.cost) {

                globalBest =
                    ants[i];
            }
        }

        if ((iter + 1) % 10 == 0 ||
            iter == 0 ||
            iter == iterations - 1) {

            cout
                << "Iteration "
                << setw(4)
                << iter + 1
                << " | Success ants: "
                << successCount
                << "/"
                << numAnts
                << " | Best cost: ";

            if (globalBest.success)
                cout << globalBest.cost;
            else
                cout << "N/A";

            cout << '\n';
        }
    }

    void getAntRange(
        int tid,
        int& begin,
        int& end
    ) const {

        int base =
            numAnts / numThreads;

        int remainder =
            numAnts % numThreads;

        begin =
            tid * base +
            min(tid, remainder);

        end =
            begin +
            base +
            (tid < remainder ? 1 : 0);
    }

    void getRowRange(
        int tid,
        int& begin,
        int& end
    ) const {

        int base =
            N / numThreads;

        int remainder =
            N % numThreads;

        begin =
            tid * base +
            min(tid, remainder);

        end =
            begin +
            base +
            (tid < remainder ? 1 : 0);
    }

    static void* workerEntry(
        void* arg
    ) {
        ThreadData* data =
            static_cast<ThreadData*>(arg);

        data->aco->workerLoop(
            data->tid
        );

        return nullptr;
    }

    void workerLoop(int tid) {

        int antBegin, antEnd;

        getAntRange(
            tid,
            antBegin,
            antEnd
        );

        int rowBegin, rowEnd;

        getRowRange(
            tid,
            rowBegin,
            rowEnd
        );

        for (int iter = 0;
             iter < iterations;
             iter++) {

            // -----------------------------------------
            // Phase 1: parallel ant construction
            // -----------------------------------------

            for (int i = antBegin;
                 i < antEnd;
                 i++) {

                unsigned antSeed =
                    baseSeed
                    + 1000003u *
                      (unsigned)iter
                    + 9176u *
                      (unsigned)i;

                mt19937 localRng(
                    antSeed
                );

                ants[i] =
                    constructPath(
                        localRng
                    );
            }

            // Wait until all ants finish
            pthread_barrier_wait(
                &barrier
            );

            // Main thread performs:
            // best-path update
            //
            // Workers wait here until main
            // has read all ant results.
            pthread_barrier_wait(
                &barrier
            );

            // -----------------------------------------
            // Phase 2: parallel evaporation
            // -----------------------------------------

            evaporateRange(
                rowBegin,
                rowEnd
            );

            // Wait until evaporation completes
            pthread_barrier_wait(
                &barrier
            );

            // Main thread performs serial deposit
            pthread_barrier_wait(
                &barrier
            );
        }
    }

    AntResult run() {

        globalBest = AntResult();

        // -----------------------------------------
        // Create worker threads ONCE
        // -----------------------------------------

        for (int t = 0;
             t < numThreads;
             t++) {

            threadData[t].aco = this;
            threadData[t].tid = t;

            int rc =
                pthread_create(
                    &threads[t],
                    nullptr,
                    workerEntry,
                    &threadData[t]
                );

            if (rc != 0) {

                cerr
                    << "pthread_create failed: "
                    << rc << '\n';

                exit(1);
            }
        }

        // -----------------------------------------
        // Main control loop
        // -----------------------------------------

        for (int iter = 0;
             iter < iterations;
             iter++) {

            // Workers construct ants
            pthread_barrier_wait(
                &barrier
            );

            // All ant results are ready
            updateBest(iter);

            // Allow workers to start evaporation
            pthread_barrier_wait(
                &barrier
            );

            // Wait for evaporation
            pthread_barrier_wait(
                &barrier
            );

            // Serial pheromone deposit
            deposit();

            // Allow workers to start next iteration
            pthread_barrier_wait(
                &barrier
            );
        }

        // -----------------------------------------
        // Join ONCE
        // -----------------------------------------

        for (int t = 0;
             t < numThreads;
             t++) {

            pthread_join(
                threads[t],
                nullptr
            );
        }

        return globalBest;
    }

    void printBestPath(
        const AntResult& result
    ) const {

        if (N > 64) {

            cout
                << "Map display skipped "
                << "(map size > 64).\n";

            return;
        }

        vector<string> output =
            grid;

        if (result.success) {

            for (const auto& p :
                 result.path) {

                if (output[p.r][p.c] == '.')
                    output[p.r][p.c] = '*';
            }
        }

        output[start.r][start.c] = 'S';
        output[goal.r][goal.c] = 'E';

        for (const auto& row : output)
            cout << row << '\n';
    }
};

int main(
    int argc,
    char* argv[]
) {
    if (argc < 5) {

        cerr
            << "Usage: "
            << argv[0]
            << " <map_file> "
            << "<num_ants> "
            << "<iterations> "
            << "<threads> "
            << "[seed]\n";

        return 1;
    }

    string mapFile =
        argv[1];

    int numAnts =
        stoi(argv[2]);

    int iterations =
        stoi(argv[3]);

    int numThreads =
        stoi(argv[4]);

    unsigned seed = 42;

    if (argc >= 6) {
        seed =
            stoul(argv[5]);
    }

    if (numAnts <= 0 ||
        iterations <= 0 ||
        numThreads <= 0) {

        cerr
            << "ants, iterations, and threads "
            << "must be positive.\n";

        return 1;
    }

    cout
        << "===== Pthreads ACO =====\n";

    cout
        << "Map file   : "
        << mapFile << '\n';

    cout
        << "Ants       : "
        << numAnts << '\n';

    cout
        << "Iterations : "
        << iterations << '\n';

    cout
        << "Threads    : "
        << numThreads << '\n';

    cout
        << "ACO seed   : "
        << seed << '\n';

    ACO aco(
        mapFile,
        numAnts,
        iterations,
        numThreads,
        seed
    );

    auto begin =
        chrono::steady_clock::now();

    AntResult result =
        aco.run();

    auto end =
        chrono::steady_clock::now();

    double elapsed =
        chrono::duration<double>(
            end - begin
        ).count();

    cout
        << "\n===== Result =====\n";

    if (result.success) {

        cout
            << "Best cost      : "
            << result.cost
            << '\n';

        cout
            << "Best path nodes: "
            << result.path.size()
            << '\n';
    }
    else {

        cout
            << "No valid path found.\n";
    }

    cout
        << fixed
        << setprecision(6);

    cout
        << "Execution time : "
        << elapsed
        << " seconds\n\n";

    aco.printBestPath(
        result
    );

    return 0;
}