# Flight Planner (C++)

This project is a C++ translation of a Python Flight Planner project. It models a flight routing system that uses graph algorithms to find optimal flight paths between cities based on different criteria.

## Features

The `Planner` implements three distinct routing strategies:

1. **Least Flights, Earliest Arrival:** Finds the shortest-hop path (fewest connecting flights) from the source to the destination, tie-breaking on the earliest arrival time. Implemented using **Breadth-First Search (BFS)**.
2. **Cheapest Route:** Finds the route with the lowest total fare. Implemented using **Dijkstra's Algorithm** with a scalar cost (fare).
3. **Least Flights, Cheapest Route:** Finds the path with the fewest flights, and in case of a tie, chooses the one with the lowest total fare. Implemented using a modified **Dijkstra's Algorithm** with a composite cost (number of flights, fare).

It also correctly handles constraints such as a minimum layover time (`MID_FLIGHT_DELAY = 20` minutes) when connecting flights.

## Prerequisites

- A C++ compiler that supports C++17 (e.g., GCC, Clang, or MSVC).

## Compilation & Execution

To compile the project with `g++`, open your terminal in the directory containing `flight_planner.cpp` and run the following command:

```bash
g++ -std=c++17 -O2 -o flight_planner flight_planner.cpp
```

After compiling, you can run the executable:

- On **Windows**:
  ```cmd
  flight_planner.exe
  ```
- On **Linux/macOS**:
  ```bash
  ./flight_planner
  ```

## Code Structure

- **`Flight` Struct**: Represents a directed edge in the flight graph. Contains flight metadata (flight number, start/end cities, departure/arrival times, fare) and adjacency lists. It also maintains traversal state for the graph algorithms.
- **`Planner` Class**: Manages the collection of flights. It handles the construction of the flight graph (wiring up connections based on arrival/departure times and layovers) and exposes the three public routing methods.
- **`main()` Function**: Constructs a test flight dataset, evaluates all three routing strategies from City 0 to City 4 within a specified time window, prints pretty-formatted itineraries, and verifies the results against expected outcomes.
