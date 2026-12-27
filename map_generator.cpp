#include <iostream>
#include <fstream>
#include <vector>
#include <queue>
#include <random>
#include <string>

using namespace std;

bool hasPath(const vector<string>& grid) {
    int N = grid.size();

    vector<vector<bool>> visited(
        N, vector<bool>(N, false)
    );

    queue<pair<int,int>> q;

    q.push({0, 0});
    visited[0][0] = true;

    const int dr[4] = {-1, 1, 0, 0};
    const int dc[4] = {0, 0, -1, 1};

    while (!q.empty()) {
        auto [r, c] = q.front();
        q.pop();

        if (r == N - 1 && c == N - 1)
            return true;

        for (int d = 0; d < 4; d++) {
            int nr = r + dr[d];
            int nc = c + dc[d];

            if (nr < 0 || nr >= N ||
                nc < 0 || nc >= N)
                continue;

            if (visited[nr][nc])
                continue;

            if (grid[nr][nc] == '#')
                continue;

            visited[nr][nc] = true;
            q.push({nr, nc});
        }
    }

    return false;
}

int main(int argc, char* argv[]) {

    if (argc < 5) {
        cerr << "Usage: "
             << argv[0]
             << " <map_size> <obstacle_ratio> "
             << "<seed> <output_file>\n";
        return 1;
    }

    int N = stoi(argv[1]);
    double obstacleRatio = stod(argv[2]);
    unsigned seed = stoul(argv[3]);
    string outputFile = argv[4];

    mt19937 rng(seed);
    uniform_real_distribution<double> dist(0.0, 1.0);

    vector<string> grid;

    int attempts = 0;

    while (true) {
        attempts++;

        grid.assign(N, string(N, '.'));

        for (int r = 0; r < N; r++) {
            for (int c = 0; c < N; c++) {

                if ((r == 0 && c == 0) ||
                    (r == N - 1 && c == N - 1))
                    continue;

                if (dist(rng) < obstacleRatio)
                    grid[r][c] = '#';
            }
        }

        grid[0][0] = 'S';
        grid[N - 1][N - 1] = 'E';

        if (hasPath(grid))
            break;
    }

    ofstream fout(outputFile);

    if (!fout) {
        cerr << "Cannot open output file.\n";
        return 1;
    }

    fout << N << '\n';

    for (const auto& row : grid)
        fout << row << '\n';

    fout.close();

    cout << "Generated map : "
         << outputFile << '\n';

    cout << "Size          : "
         << N << " x " << N << '\n';

    cout << "Obstacle ratio: "
         << obstacleRatio << '\n';

    cout << "Seed          : "
         << seed << '\n';

    cout << "Attempts      : "
         << attempts << '\n';

    cout << "BFS validation: PASS\n";

    return 0;
}