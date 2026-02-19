# A* Pathfinding Algorithm — C++
### David Jayakumar | G00419108 | Atlantic Technological University
[![View Repository](https://img.shields.io/badge/GitHub-AStar_algorithm-blue?logo=github)](https://github.com/DavidJ7705/AStar_algorithm)
---

## Introduction

A* is a heuristic-based pathfinding algorithm widely used in games, robotics, and navigation systems. It combines the completeness of **Dijkstra's algorithm** with the speed of **Greedy Best-First Search**. Dijkstra explores all possible directions from the starting node and always finds the shortest path, but can be slow. Greedy Best-First is faster but may not find the best solution. A* strikes a balance by considering both the actual cost travelled and an estimated distance to the goal, making it efficient while still guaranteeing an optimal path.

The goal of this project was to implement A* in modern C++ using a grid-based environment with obstacles, a configurable start position, and a goal position. The project evolved iteratively across lab sessions — starting from a basic 2D grid and building up to a full pathfinding system with multiple heuristics, smart pointers, and a modular test structure.

The core formula driving the algorithm comes from the lecture notes:

```
f(n) = g(n) + h(n)
```

Where:
- `g(n)` = actual cost from the start node to node n
- `h(n)` = heuristic estimate from node n to the goal
- `f(n)` = total estimated cost — the value A* uses to decide which node to explore next

---

## Design & Implementation

### Grid Representation

The grid is represented as a `std::vector<std::vector<int>>` where:
- `0` = empty cell
- `1` = obstacle
- `2` = path (marked during reconstruction)

The `PathFind` class encapsulates the grid and exposes methods for setting obstacles, start, and goal positions with bounds checking.

```cpp
void PathFind::setObstacle(int row, int col) {
    if (row >= 0 && row < numRows && col >= 0 && col < numCols) {
        grid[row][col] = 1;
    } else {
        std::cout << "Error: Out of bounds" << std::endl;
    }
}
```

### Point & Node Structs

A `Point` struct holds a grid coordinate. A `Node` wraps a `Point` with g, h, f costs and a parent pointer for path reconstruction. Separating `Point` from `Node` keeps the design clean and reusable — `Point` is a simple coordinate that can be used independently of pathfinding logic.

```cpp
struct Point {
    int row;
    int col;
};

struct Node {
    Point point;
    int g; // cost from start to this node
    int h; // heuristic cost to goal
    int f; // total cost (g + h)
    std::shared_ptr<Node> parent;
    Node(int r, int c) : g(0), h(0), f(0), parent(nullptr) {
        point = { r, c };
    }
};
```

### A* Search Algorithm

The algorithm maintains an open list of nodes to explore and a closed list of visited nodes. At each step the node with the lowest f cost is selected, neighbours are evaluated, and the process continues until the goal is reached or no path exists.

```cpp
while (!openList.empty()) {
    auto current = openList.top(); // always lowest f
    openList.pop();
    closedList[current->point.row][current->point.col] = 1;

    if (current->point.row == goalRow && current->point.col == goalCol) {
        // path found — reconstruct
    }

    for (auto& direction : directions) {
        // evaluate neighbours
    }
}
```

### Path Reconstruction

Once the goal is reached, parent pointers are followed back from goal to start, marking each cell as `2`. The path is printed visually with `*` characters alongside S (start) and G (goal).

```
S . . . . .
* . . . . .
* * . . . .
. * * * * .
. . . . * *
. . . . . G
```

### Heuristics

Three heuristics were implemented in a dedicated `Heuristics` class for modularity and reuse:

**Manhattan Distance** — `|row1-row2| + |col1-col2|`
Perfect for 4-directional grids (up, down, left, right). Never overestimates the distance, satisfying the **admissibility** property required for A* to find the optimal path.

**Euclidean Distance** — `sqrt((row1-row2)² + (col1-col2)²)`
Measures straight line distance. Slightly underestimates on 4-directional grids since diagonal movement isn't available, but still admissible.

**Chebyshev Distance** — `max(|row1-row2|, |col1-col2|)`
Designed for 8-directional movement (including diagonals). Underestimates on this 4-directional grid, but included for comparison and future extensibility.

The heuristic can be selected per run:

```cpp
pf.setHeuristicType(HeuristicType::MANHATTAN);
pf.setHeuristicType(HeuristicType::EUCLIDEAN);
pf.setHeuristicType(HeuristicType::CHEBYSHEV);
```

---

## Modern C++ Features Used

### Smart Pointers (`std::shared_ptr`)
Raw `Node*` pointers were used initially but caused unreliable parent tracking — nodes stored by value in `std::vector<Node>` were copied on every `push_back`, meaning parent pointers could point to destroyed memory. Switching to `std::shared_ptr<Node>` gives each node a fixed heap address and automatic memory cleanup with no manual `delete` required.

```cpp
// Old
Node* startNode = new Node(startRow, startCol);

// New
auto startNode = std::make_shared<Node>(startRow, startCol);
```

### `std::priority_queue`
Replaced a manual lowest-f loop that searched through every node on every iteration. The priority queue automatically keeps the lowest f node at the top — `top()` gives the cheapest node instantly.

```cpp
std::priority_queue<
    std::shared_ptr<Node>,
    std::vector<std::shared_ptr<Node>>,
    CompareNode
> openList;
```

### Range-Based For Loops
Neighbour exploration uses a `std::vector<std::pair<int,int>>` with a range-based for loop instead of raw index arrays:

```cpp
std::vector<std::pair<int, int>> directions = { {-1,0}, {1,0}, {0,-1}, {0,1} };

for (auto& direction : directions) {
    int newRow = current->point.row + direction.first;
    int newCol = current->point.col + direction.second;
}
```

### `auto` Keyword
Used throughout to reduce verbosity and let the compiler infer types from context, particularly with smart pointers and iterators.

### `enum class HeuristicType`
C++11 scoped enum for heuristic selection. Unlike plain `enum`, values are scoped to `HeuristicType::MANHATTAN` avoiding naming conflicts. More type-safe and expressive.

```cpp
// Old style enum — values leak into surrounding scope
enum Heuristic { MANHATTAN, EUCLIDEAN };

// Modern enum class — scoped and type safe
enum class HeuristicType { MANHATTAN, EUCLIDEAN, CHEBYSHEV };
```

### Lambdas
Used in `TestHeuristicComparison()` to run the same grid configuration across all three heuristics without code duplication:

```cpp
auto runWithHeuristic = [](HeuristicType type, std::string name) {
    PathFind pf(6, 6);
    // setup grid...
    pf.setHeuristicType(type);
    pf.findPath();
};

runWithHeuristic(HeuristicType::MANHATTAN, "Manhattan");
runWithHeuristic(HeuristicType::EUCLIDEAN, "Euclidean");
runWithHeuristic(HeuristicType::CHEBYSHEV, "Chebyshev");
```

---

## Testing & Validation

Tests follow the same multi-file structure as the lecturer's example project. A `RunTests()` function in `TestPathFind.cpp` calls each individual test case, keeping `main.cpp` clean and minimal.

### TestNormalPath
A 6x6 grid with a zigzag obstacle layout forcing a non-trivial path. Run with both Manhattan and Euclidean heuristics to compare outputs.

### TestPathNoObstacles
A 10x10 grid with no obstacles comparing all three heuristics. All three return 18 steps from `(0,0)` to `(9,9)` — since 4-directional movement requires exactly 9 row + 9 column moves = 18 minimum steps regardless of heuristic. The paths look visually different as each heuristic guides the search differently, but all find the optimal cost.

### TestStartSameGoal
Start and goal at the same position `(2,2)`. Returns path found in 0 steps immediately — the algorithm correctly identifies the goal before entering the search loop.

### TestNoPath
A completely blocked grid where no route exists from start to goal. Returns `"No path found!"` correctly.

### TestHeuristicComparison
Runs all three heuristics on the same obstacle layout using a lambda. Demonstrates how different heuristics produce different path shapes while arriving at the same step count on a 4-directional grid.

---

## Limitations

**4-directional movement only** — the current implementation moves up, down, left, and right only. Chebyshev distance is specifically designed for 8-directional grids with diagonal movement. Adding diagonals would showcase Chebyshev's advantage over Manhattan and Euclidean in those scenarios.

**Hardcoded obstacles** — obstacles are manually defined in test cases. A randomise feature generating random grid sizes, start/goal positions, and obstacle layouts would improve reusability and allow broader testing coverage.

**No weighted cells** — all empty cells cost 1 to traverse. Introducing weighted cells (e.g. cost 2 or 3) would demonstrate A*'s true capability of finding the optimal cost path rather than just the fewest steps.

**Coordinate path output** — the path is shown visually on the grid but not printed as a coordinate sequence e.g. `(0,0) -> (1,0) -> (2,0)...`. This is planned for a future iteration.

---

## Project Management

### Planning & Progress Tracking

Development followed an iterative approach across weekly lab sessions, with each session building meaningfully on the previous one:

| Week | Date | Progress |
|------|------|----------|
| 1 | 04/02 | Project setup, 2D vector grid, `printGrid`, range-based loops introduced |
| 2 | 11/02 | Multi-file OOP structure, `setObstacle`, `setStart`, `setGoal`, S/G display |
| 3 | 18/02 | `Point` struct, Manhattan distance, `Node` struct, A* search loop |
| 4 | — | Path reconstruction, visual path printing, smart pointer migration, priority queue |
| 5 | — | Test structure, edge case tests, Euclidean distance, `enum class` heuristic selection |
| 6 | — | Chebyshev distance, lambda comparison test, `Heuristics` modular file refactor |

The project was tracked through OneNote lab logs documenting each decision, problem encountered, and resource referenced. GitHub was used for version control with commits at each significant milestone.

Key design decisions were made incrementally — for example, the switch from raw pointers to smart pointers arose directly from encountering a real bug during path reconstruction, rather than being planned upfront.

---

## Reflection

### Biggest Problems Encountered

**Parent pointer tracking with value-based nodes**
The most significant technical challenge was path reconstruction. Initially nodes were stored by value in `std::vector<Node>`. Every `push_back` created a copy, and parent pointers pointed to those copies which could be moved or destroyed as the vector resized. This made path reconstruction completely unreliable. The fix was switching to `std::shared_ptr<Node>` — each node is allocated on the heap at a fixed address that remains valid for the lifetime of the search.

**`constexpr` compiler issues**
The lecturer's notes showed `constexpr` on the `manhattanDistance` function. Attempting to apply this to a member function caused compiler errors in Visual Studio. After researching, `constexpr` member functions have limitations with certain compilers and the feature was removed in favour of a regular function — a practical lesson in the difference between theory and real-world compiler support.

**Circular include dependency**
When refactoring heuristics into a separate `Heuristics.h` file, a circular include issue arose — `Heuristics.h` needed `Point` from `pathfinder.h`, but `pathfinder.h` included `Heuristics.h`. This was resolved by moving `Point` into its own `Point.h` file, giving both files a common dependency without circular references.

### Learning Outcomes

**What worked well** — the iterative development approach was highly effective. Each lab session added one meaningful feature at a time, making problems easier to isolate and debug. The test structure also helped — having dedicated test cases for edge scenarios caught issues early.

**What I would do differently** — plan the data structures upfront before writing search logic. The refactor from raw pointers to smart pointers was necessary but avoidable with better initial design. Starting with `std::shared_ptr` from the beginning would have saved significant rework.

**Key takeaways** — modern C++ features are not just stylistic improvements. Smart pointers and `std::priority_queue` solved real, concrete problems in this project. `enum class` over plain `enum` is a small change with meaningful safety benefits. These features exist for good reasons and understanding why makes them much easier to apply correctly.

---

## References

- GeeksforGeeks — [A* Search Algorithm](https://www.geeksforgeeks.org/a-search-algorithm/)
- Microsoft Learn — [Smart Pointers (Modern C++)](https://learn.microsoft.com/en-us/cpp/cpp/smart-pointers-modern-cpp)
- cplusplus.com — [std::priority_queue](https://cplusplus.com/reference/queue/priority_queue/)
- cppreference.com — [Range-based for loop](https://en.cppreference.com/w/cpp/language/range-for)
- GeeksforGeeks — [Enum Classes in C++](https://www.geeksforgeeks.org/enum-classes-in-c-and-their-advantage-over-enum-datatype/)
- DataCamp — [The A* Algorithm: A Complete Guide](https://www.datacamp.com/tutorial/a-star-algorithm)
- codegenes.net — [A* Algorithm Heuristics](https://codegenes.net/a-star-algorithm-heuristics)
- GeeksforGeeks — [Admissibility of A* Algorithm](https://www.geeksforgeeks.org/admissibility-of-a-algorithm/)
- ScienceDirect — [A Systematic Literature Review of A* Pathfinding](https://www.sciencedirect.com/)
- JDSherbert — [A-Star-Pathfinding C++ Reference](https://github.com/JDSherbert/A-Star-Pathfinding)
