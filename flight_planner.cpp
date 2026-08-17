/**
 * flight_planner.cpp
 *
 * A C++ translation of the Python Flight Planner project.
 * Implements three routing strategies using graph algorithms:
 *   1. Least Flights, Earliest Arrival (BFS)
 *   2. Cheapest Route (Dijkstra's Algorithm)
 *   3. Least Flights, Cheapest Route (Dijkstra's with composite weight)
 *
 * Uses STL containers (std::queue, std::priority_queue, std::vector)
 * instead of custom Heap/Queue implementations.
 *
 * Compile: g++ -std=c++17 -O2 -o flight_planner flight_planner.cpp
 */

#include <iostream>
#include <vector>
#include <queue>
#include <string>
#include <algorithm>
#include <limits>
#include <iomanip>
#include <functional>

// ============================================================================
// Constants
// ============================================================================
static constexpr int INF = std::numeric_limits<int>::max();

// ============================================================================
// Flight Class — represents a directed edge in the flight graph
// ============================================================================
struct Flight {
    int flight_no;
    int start_city;
    int departure_time;
    int end_city;
    int arrival_time;
    int fare;

    // Adjacency list: flights reachable from this flight (with layover >= 20 min)
    std::vector<Flight*> adjacency_list;

    // --- BFS / Dijkstra traversal state ---
    enum Color { WHITE, GREY, BLACK };
    Color color = WHITE;

    // For cheapest_route (scalar cost)
    int d = INF;

    // For least_flights_cheapest_route (composite cost: [num_flights, fare])
    int d_flights = INF;
    int d_fare    = INF;

    // Predecessor pointer for route reconstruction
    Flight* pred = nullptr;

    Flight(int fno, int sc, int dt, int ec, int at, int f)
        : flight_no(fno), start_city(sc), departure_time(dt),
          end_city(ec), arrival_time(at), fare(f) {}

    /// Resets traversal state to defaults (called before each algorithm run).
    void initialise() {
        color = WHITE;
        d = INF;
        d_flights = INF;
        d_fare    = INF;
        pred = nullptr;
    }
};

// ============================================================================
// BFS — finds the shortest-hop path from source flight to end_city,
//        tie-breaking on earliest arrival time.
// ============================================================================
std::vector<Flight*> BFS(Flight* s, int end_city, std::vector<Flight*>& flights) {
    // Trivial case: source flight already lands at the destination
    if (s->end_city == end_city) return {s};

    // Initialise all flights
    for (auto* f : flights) f->initialise();

    s->d     = 1; // 1 flight taken so far
    s->color = Flight::GREY;
    s->pred  = nullptr;

    std::queue<Flight*> Q;
    Q.push(s);

    int best_estimate = INF;
    std::vector<Flight*> possibilities;

    while (!Q.empty()) {
        Flight* front = Q.front();
        Q.pop();

        for (Flight* neighbor : front->adjacency_list) {
            if (neighbor->color == Flight::WHITE) {
                neighbor->d     = front->d + 1;
                neighbor->color = Flight::GREY;
                neighbor->pred  = front;
                Q.push(neighbor);

                if (neighbor->end_city == end_city) {
                    possibilities.push_back(neighbor);
                    best_estimate = std::min(best_estimate, neighbor->d);
                }
            }
        }

        front->color = Flight::BLACK;

        // Early termination: once the next level exceeds our best, stop
        if (!Q.empty() && Q.front()->d > best_estimate) break;
    }

    // Among all paths with the fewest flights, pick the earliest arrival
    Flight* end_flight   = nullptr;
    int     best_arrival = INF;

    for (Flight* f : possibilities) {
        if (f->d == best_estimate && f->arrival_time < best_arrival) {
            end_flight   = f;
            best_arrival = f->arrival_time;
        }
    }

    if (!end_flight) return {};

    // Reconstruct path from end to start via pred pointers
    std::vector<Flight*> ans;
    for (Flight* f = end_flight; f != nullptr; f = f->pred)
        ans.push_back(f);
    std::reverse(ans.begin(), ans.end());
    return ans;
}

// ============================================================================
// Dijkstra (scalar cost) — for cheapest_route
// ============================================================================
void Dijkstra_cost(Flight* s, std::vector<Flight*>& flights, int initial_weight) {
    for (auto* f : flights) f->initialise();

    s->d = initial_weight;

    // Min-heap: (cost, flight pointer)
    using Entry = std::pair<int, Flight*>;
    auto cmp = [](const Entry& a, const Entry& b) { return a.first > b.first; };
    std::priority_queue<Entry, std::vector<Entry>, decltype(cmp)> pq(cmp);

    pq.push({s->d, s});

    while (!pq.empty()) {
        auto top_entry = pq.top();
        pq.pop();
        int cost    = top_entry.first;
        Flight* fl  = top_entry.second;

        if (fl->color == Flight::BLACK) continue;   // already settled
        fl->color = Flight::BLACK;

        for (Flight* neighbor : fl->adjacency_list) {
            int new_cost = fl->d + neighbor->fare;   // cost_adder
            if (new_cost < neighbor->d) {
                neighbor->d    = new_cost;
                neighbor->pred = fl;
                pq.push({neighbor->d, neighbor});
            }
        }
    }
}

// ============================================================================
// Dijkstra (composite cost: [num_flights, fare]) — for least_flights_cheapest
// ============================================================================
void Dijkstra_composite(Flight* s, std::vector<Flight*>& flights,
                        int init_flights, int init_fare) {
    for (auto* f : flights) {
        f->initialise();
        // d_flights and d_fare already set to INF by initialise()
    }

    s->d_flights = init_flights;
    s->d_fare    = init_fare;

    // Min-heap: (num_flights, fare, flight pointer)
    using Entry = std::tuple<int, int, Flight*>;
    auto cmp = [](const Entry& a, const Entry& b) {
        if (std::get<0>(a) != std::get<0>(b)) return std::get<0>(a) > std::get<0>(b);
        return std::get<1>(a) > std::get<1>(b);
    };
    std::priority_queue<Entry, std::vector<Entry>, decltype(cmp)> pq(cmp);

    pq.push({s->d_flights, s->d_fare, s});

    while (!pq.empty()) {
        auto top_entry = pq.top();
        pq.pop();
        int nf      = std::get<0>(top_entry);
        int nfare   = std::get<1>(top_entry);
        Flight* fl  = std::get<2>(top_entry);

        if (fl->color == Flight::BLACK) continue;
        fl->color = Flight::BLACK;

        for (Flight* neighbor : fl->adjacency_list) {
            int new_flights = fl->d_flights + 1;
            int new_fare    = fl->d_fare + neighbor->fare;

            // Composite comparison: fewer flights wins; tie-break on fare
            bool better = false;
            if (new_flights < neighbor->d_flights) {
                better = true;
            } else if (new_flights == neighbor->d_flights && new_fare < neighbor->d_fare) {
                better = true;
            }

            if (better) {
                neighbor->d_flights = new_flights;
                neighbor->d_fare    = new_fare;
                neighbor->pred      = fl;
                pq.push({neighbor->d_flights, neighbor->d_fare, neighbor});
            }
        }
    }
}

// ============================================================================
// Planner — builds the flight graph and exposes the three routing strategies
// ============================================================================
class Planner {
public:
    static constexpr int MID_FLIGHT_DELAY = 20; // minimum layover in minutes

    Planner(std::vector<Flight*>& flights) : flights_(flights) {
        // Determine the number of cities
        int max_city = 0;
        for (auto* f : flights_) {
            max_city = std::max(max_city, std::max(f->start_city, f->end_city));
        }

        // Build departure and arrival indices
        departure_flights_.resize(max_city + 1);
        arrival_flights_.resize(max_city + 1);

        for (auto* f : flights_) {
            departure_flights_[f->start_city].push_back(f);
            arrival_flights_[f->end_city].push_back(f);
        }

        // Build adjacency lists (respecting minimum layover)
        for (auto* f : flights_) {
            for (auto* g : departure_flights_[f->end_city]) {
                if (g->departure_time >= f->arrival_time + MID_FLIGHT_DELAY) {
                    f->adjacency_list.push_back(g);
                }
            }
        }
    }

    // ----- Strategy 1: Least flights, earliest arrival (BFS) ----------------
    std::vector<Flight*> least_flights_earliest_route(int start_city, int end_city,
                                                      int t1, int t2) {
        if (start_city == end_city) return {};

        std::vector<Flight*> final_ans;
        int least_flights     = INF;
        int best_arrival_time = INF;

        for (Flight* f : departure_flights_[start_city]) {
            if (f->departure_time < t1 || f->departure_time > t2) continue;

            auto ans = BFS(f, end_city, flights_);
            if (ans.empty()) continue;

            int n   = static_cast<int>(ans.size());
            int arr = ans.back()->arrival_time;

            if (n < least_flights && arr <= t2) {
                final_ans         = ans;
                least_flights     = n;
                best_arrival_time = arr;
            } else if (n == least_flights && arr <= best_arrival_time && arr <= t2) {
                final_ans         = ans;
                least_flights     = n;
                best_arrival_time = arr;
            }
        }
        return final_ans;
    }

    // ----- Strategy 2: Cheapest route (Dijkstra, scalar cost) ---------------
    std::vector<Flight*> cheapest_route(int start_city, int end_city,
                                        int t1, int t2) {
        if (start_city == end_city) return {};

        std::vector<Flight*> final_ans;
        int least_cost = INF;

        for (Flight* f : departure_flights_[start_city]) {
            if (f->departure_time < t1 || f->departure_time > t2) continue;

            Dijkstra_cost(f, flights_, f->fare);

            Flight* least_flight = nullptr;
            for (Flight* j : arrival_flights_[end_city]) {
                if (j->d < least_cost && j->arrival_time <= t2) {
                    least_cost   = j->d;
                    least_flight = j;
                }
            }
            if (!least_flight) continue;

            // Reconstruct path
            std::vector<Flight*> ans;
            for (Flight* v = least_flight; v != nullptr; v = v->pred)
                ans.push_back(v);
            final_ans = ans;
        }

        std::reverse(final_ans.begin(), final_ans.end());
        return final_ans;
    }

    // ----- Strategy 3: Least flights, cheapest route (Dijkstra, composite) --
    std::vector<Flight*> least_flights_cheapest_route(int start_city, int end_city,
                                                      int t1, int t2) {
        if (start_city == end_city) return {};

        std::vector<Flight*> final_ans;
        int least_flights = INF;
        int least_fare    = INF;

        for (Flight* f : departure_flights_[start_city]) {
            if (f->departure_time < t1 || f->departure_time > t2) continue;

            Dijkstra_composite(f, flights_, 1, f->fare);

            Flight* least_flight = nullptr;
            for (Flight* j : arrival_flights_[end_city]) {
                if (j->arrival_time > t2) continue;

                bool better = false;
                if (j->d_flights < least_flights) {
                    better = true;
                } else if (j->d_flights == least_flights && j->d_fare < least_fare) {
                    better = true;
                }

                if (better) {
                    least_flights = j->d_flights;
                    least_fare    = j->d_fare;
                    least_flight  = j;
                }
            }
            if (!least_flight) continue;

            std::vector<Flight*> ans;
            for (Flight* v = least_flight; v != nullptr; v = v->pred)
                ans.push_back(v);
            final_ans = ans;
        }

        std::reverse(final_ans.begin(), final_ans.end());
        return final_ans;
    }

private:
    std::vector<Flight*>&                  flights_;
    std::vector<std::vector<Flight*>>      departure_flights_;
    std::vector<std::vector<Flight*>>      arrival_flights_;
};

// ============================================================================
// Pretty-print helpers
// ============================================================================

/// Prints a horizontal separator line.
void print_separator(int width = 78) {
    std::cout << std::string(width, '-') << "\n";
}

/// Prints a formatted itinerary for a route, including per-leg and total summary.
void print_itinerary(const std::string& strategy_name,
                     const std::vector<Flight*>& route) {
    std::cout << "\n";
    print_separator();
    std::cout << "  Strategy: " << strategy_name << "\n";
    print_separator();

    if (route.empty()) {
        std::cout << "  No route found.\n";
        print_separator();
        return;
    }

    // Column headers
    std::cout << std::left
              << std::setw(12) << "  Flight#"
              << std::setw(12) << "From"
              << std::setw(12) << "To"
              << std::setw(14) << "Departure"
              << std::setw(14) << "Arrival"
              << std::setw(10) << "Fare"
              << "\n";
    print_separator();

    int total_fare = 0;
    for (const Flight* f : route) {
        std::cout << std::left
                  << "  " << std::setw(10) << f->flight_no
                  << std::setw(12) << ("City " + std::to_string(f->start_city))
                  << std::setw(12) << ("City " + std::to_string(f->end_city))
                  << std::setw(14) << ("t=" + std::to_string(f->departure_time))
                  << std::setw(14) << ("t=" + std::to_string(f->arrival_time))
                  << std::setw(10) << f->fare
                  << "\n";
        total_fare += f->fare;
    }

    print_separator();
    std::cout << "  Total Flights:      " << route.size() << "\n";
    std::cout << "  Total Cost:         " << total_fare   << "\n";
    std::cout << "  Final Arrival Time: t=" << route.back()->arrival_time << "\n";
    print_separator();
}

// ============================================================================
// main — constructs the test flights, runs each strategy, and prints results
// ============================================================================
int main() {
    // --- Create the test flight set ---
    std::vector<Flight*> flights = {
        new Flight(0, 0,   0, 1,  30,  50),   // City 0 -> 1
        new Flight(1, 0,   0, 3,  80, 200),   // City 0 -> 3
        new Flight(2, 1,  40, 2,  60,  20),   // City 1 -> 2  (departs after 30+20=50? no, 40 < 50 — won't connect from flight 0)
        new Flight(3, 1,  50, 2, 100, 120),   // City 1 -> 2
        new Flight(4, 2, 120, 4, 200, 100),   // City 2 -> 4
        new Flight(5, 3, 100, 4, 150, 500),   // City 3 -> 4
        new Flight(6, 3, 100, 4, 250, 300),   // City 3 -> 4
    };

    Planner planner(flights);

    // --- Run the three strategies ---
    auto route1 = planner.least_flights_earliest_route(0, 4, 0, 300);
    auto route2 = planner.cheapest_route(0, 4, 0, 300);
    auto route3 = planner.least_flights_cheapest_route(0, 4, 0, 300);

    // --- Print itineraries ---
    std::cout << "\n";
    std::cout << "  ======================================================\n";
    std::cout << " | ------------- F L I G H T   P L A N N E R -----------| \n";
    std::cout << "  ======================================================\n";
    std::cout << "  Route: City 0 -> City 4  |  Window: t=0..300\n";

    print_itinerary("Least Flights, Earliest Arrival (BFS)", route1);
    print_itinerary("Cheapest Route (Dijkstra)", route2);
    print_itinerary("Least Flights, Cheapest Route (Dijkstra Composite)", route3);

    // --- Verify against expected routes ---
    std::cout << "\n  --- Verification ---\n";

    auto check = [&](const std::string& name,
                     const std::vector<Flight*>& actual,
                     const std::vector<Flight*>& expected) {
        bool pass = (actual.size() == expected.size());
        if (pass) {
            for (size_t i = 0; i < actual.size(); ++i) {
                if (actual[i]->flight_no != expected[i]->flight_no) {
                    pass = false;
                    break;
                }
            }
        }
        std::cout << "  " << name << ": " << (pass ? "PASSED" : "FAILED") << "\n";
    };

    check("Task 1 (Least Flights, Earliest)",   route1, {flights[1], flights[5]});
    check("Task 2 (Cheapest)",                  route2, {flights[0], flights[3], flights[4]});
    check("Task 3 (Least Flights, Cheapest)",   route3, {flights[1], flights[6]});

    std::cout << "\n";

    // --- Clean up heap memory ---
    for (auto* f : flights) delete f;

    return 0;
}
