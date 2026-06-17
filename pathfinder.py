import sys
import time
import math
import random
import heapq
import argparse
class Grid:
    def __init__(self, width=20, height=20):
        self.width = width
        self.height = height
        self.start = (0, 0)
        self.target = (width - 1, height - 1)
        self.walls = set()
    def add_wall(self, x, y):
        if (x, y) != self.start and (x, y) != self.target:
            self.walls.add((x, y))
    def remove_wall(self, x, y):
        self.walls.discard((x, y))
    def is_valid(self, x, y):
        return 0 <= x < self.width and 0 <= y < self.height and (x, y) not in self.walls
    def get_neighbors(self, x, y):
        neighbors = []
        # Orthogonal neighbors: Up, Right, Down, Left
        for dx, dy in [(0, -1), (1, 0), (0, 1), (-1, 0)]:
            nx, ny = x + dx, y + dy
            if self.is_valid(nx, ny):
                neighbors.append((nx, ny))
        return neighbors
    def clear(self):
        self.walls.clear()
    def generate_random_obstacles(self, density=0.3):
        self.clear()
        for y in range(self.height):
            for x in range(self.width):
                if (x, y) != self.start and (x, y) != self.target:
                    if random.random() < density:
                        self.walls.add((x, y))
    def generate_spiral_maze(self):
        self.clear()
        # Create spiral walls
        left, right = 2, self.width - 3
        top, bottom = 2, self.height - 3
        
        while left <= right and top <= bottom:
            # Top wall (except gap)
            for x in range(left, right + 1):
                if x != left + 1:
                    self.add_wall(x, top)
            # Right wall (except gap)
            for y in range(top, bottom + 1):
                if y != top + 1:
                    self.add_wall(right, y)
            # Bottom wall (except gap)
            for x in range(left, right + 1):
                if x != right - 1:
                    self.add_wall(x, bottom)
            # Left wall (except gap)
            for y in range(top, bottom + 1):
                if y != bottom - 1:
                    self.add_wall(left, y)
            left += 2
            right -= 2
            top += 2
            bottom -= 2
    def generate_recursive_division_maze(self):
        self.clear()
        # Border walls (optional, let's just division inside)
        self._recursive_division(0, 0, self.width - 1, self.height - 1)
    def _recursive_division(self, x1, y1, x2, y2):
        width = x2 - x1 + 1
        height = y2 - y1 + 1
        if width < 3 or height < 3:
            return
        # Choose orientation: horizontal if height > width, vertical if width > height
        # If equal, choose randomly
        horizontal = False
        if width < height:
            horizontal = True
        elif width > height:
            horizontal = False
        else:
            horizontal = random.choice([True, False])
        if horizontal:
            # Draw a horizontal wall
            # Choose y coordinate for the wall (must be odd relative to y1)
            possible_y = [y for y in range(y1 + 1, y2) if (y - y1) % 2 == 0]
            if not possible_y:
                return
            wy = random.choice(possible_y)
            
            # Choose a passage (must be even relative to x1)
            possible_passages = [x for x in range(x1, x2 + 1) if (x - x1) % 2 != 0]
            if not possible_passages:
                px = random.choice(range(x1, x2 + 1))
            else:
                px = random.choice(possible_passages)
            for x in range(x1, x2 + 1):
                if x != px:
                    self.add_wall(x, wy)
            self._recursive_division(x1, y1, x2, wy - 1)
            self._recursive_division(x1, wy + 1, x2, y2)
        else:
            # Draw a vertical wall
            possible_x = [x for x in range(x1 + 1, x2) if (x - x1) % 2 == 0]
            if not possible_x:
                return
            wx = random.choice(possible_x)
            
            possible_passages = [y for y in range(y1, y2 + 1) if (y - y1) % 2 != 0]
            if not possible_passages:
                py = random.choice(range(y1, y2 + 1))
            else:
                py = random.choice(possible_passages)
            for y in range(y1, y2 + 1):
                if y != py:
                    self.add_wall(wx, y)
            self._recursive_division(x1, y1, wx - 1, y2)
            self._recursive_division(wx + 1, y1, x2, y2)
# Heuristics
def manhattan_distance(p1, p2):
    return abs(p1[0] - p2[0]) + abs(p1[1] - p2[1])
def euclidean_distance(p1, p2):
    return math.sqrt((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2)
# Dijkstra's Algorithm
def run_dijkstra(grid):
    start_time = time.perf_counter()
    start = grid.start
    target = grid.target
    # priority queue: (cost, current_node)
    pq = []
    heapq.heappush(pq, (0, start))
    
    parents = {start: None}
    cost_so_far = {start: 0}
    expanded = set()
    while pq:
        current_cost, current = heapq.heappop(pq)
        if current in expanded:
            continue
        expanded.add(current)
        if current == target:
            break
        for neighbor in grid.get_neighbors(*current):
            new_cost = cost_so_far[current] + 1  # grid weight is 1
            if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                cost_so_far[neighbor] = new_cost
                parents[neighbor] = current
                heapq.heappush(pq, (new_cost, neighbor))
    end_time = time.perf_counter()
    runtime_ms = (end_time - start_time) * 1000
    # Reconstruct path
    path = []
    if target in parents:
        curr = target
        while curr is not None:
            path.append(curr)
            curr = parents[curr]
        path.reverse()
    return {
        "algorithm": "Dijkstra's Algorithm",
        "path": path,
        "step_count": len(path) - 1 if path else -1,
        "expanded_nodes": len(expanded),
        "runtime_ms": runtime_ms,
        "visited_set": expanded
    }
# A* Search
def run_astar(grid, heuristic_fn=manhattan_distance, heuristic_name="Manhattan"):
    start_time = time.perf_counter()
    start = grid.start
    target = grid.target
    # priority queue: (f_score, cost, current_node)
    pq = []
    h_start = heuristic_fn(start, target)
    heapq.heappush(pq, (h_start, 0, start))
    
    parents = {start: None}
    cost_so_far = {start: 0}
    expanded = set()
    while pq:
        _, current_cost, current = heapq.heappop(pq)
        if current in expanded:
            continue
        expanded.add(current)
        if current == target:
            break
        for neighbor in grid.get_neighbors(*current):
            new_cost = cost_so_far[current] + 1
            if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                cost_so_far[neighbor] = new_cost
                parents[neighbor] = current
                f_score = new_cost + heuristic_fn(neighbor, target)
                heapq.heappush(pq, (f_score, new_cost, neighbor))
    end_time = time.perf_counter()
    runtime_ms = (end_time - start_time) * 1000
    # Reconstruct path
    path = []
    if target in parents:
        curr = target
        while curr is not None:
            path.append(curr)
            curr = parents[curr]
        path.reverse()
    return {
        "algorithm": f"A* Search ({heuristic_name})",
        "path": path,
        "step_count": len(path) - 1 if path else -1,
        "expanded_nodes": len(expanded),
        "runtime_ms": runtime_ms,
        "visited_set": expanded
    }
# Q-Learning Agent
def run_q_learning(grid, alpha=0.1, gamma=0.9, epsilon=1.0, min_epsilon=0.05, 
                   decay_rate=0.995, episodes=1000, max_steps_per_episode=None):
    start_time = time.perf_counter()
    start = grid.start
    target = grid.target
    
    # 4 actions: 0 = Up, 1 = Right, 2 = Down, 3 = Left
    actions = [0, 1, 2, 3]
    action_offsets = {
        0: (0, -1),  # Up
        1: (1, 0),   # Right
        2: (0, 1),   # Down
        3: (-1, 0)   # Left
    }
    # Initialize Q-table: dictionary of (state, action) -> value
    q_table = {}
    
    def get_q(state, action):
        return q_table.get((state, action), 0.0)
    def set_q(state, action, value):
        q_table[(state, action)] = value
    def get_best_action(state):
        best_val = -float('inf')
        best_acts = []
        for act in actions:
            val = get_q(state, act)
            if val > best_val:
                best_val = val
                best_acts = [act]
            elif val == best_val:
                best_acts.append(act)
        return random.choice(best_acts)
    # Expanded states are states visited during training
    expanded_states = set()
    
    if max_steps_per_episode is None:
        max_steps_per_episode = grid.width * grid.height * 4
    for episode in range(episodes):
        state = start
        expanded_states.add(state)
        
        for step in range(max_steps_per_episode):
            # Epsilon-greedy action selection
            if random.random() < epsilon:
                action = random.choice(actions)
            else:
                action = get_best_action(state)
            # Take step
            dx, dy = action_offsets[action]
            next_state = (state[0] + dx, state[1] + dy)
            
            # Environment reward and transitions
            if not grid.is_valid(next_state[0], next_state[1]):
                reward = -10
                next_state = state  # Stay in same cell if hit wall
            elif next_state == target:
                reward = 100
            else:
                reward = -1  # Step penalty
                
            expanded_states.add(next_state)
            # Update Q-value
            best_next_q = max(get_q(next_state, a) for a in actions)
            current_q = get_q(state, action)
            new_q = current_q + alpha * (reward + gamma * best_next_q - current_q)
            set_q(state, action, new_q)
            if next_state == target:
                break
                
            state = next_state
        # Decay exploration rate
        epsilon = max(min_epsilon, epsilon * decay_rate)
    # Reconstruct optimal path based on final Q-table
    path = [start]
    curr = start
    visited_in_path = {start}
    path_failed = False
    
    while curr != target:
        # Check Q-values for current state. If all Q-values are zero, agent doesn't know where to go.
        q_values = [get_q(curr, a) for a in actions]
        if all(q == 0.0 for q in q_values):
            path_failed = True
            break
            
        best_act = get_best_action(curr)
        dx, dy = action_offsets[best_act]
        next_s = (curr[0] + dx, curr[1] + dy)
        
        if next_s in visited_in_path or not grid.is_valid(next_s[0], next_s[1]):
            # Loop detected or agent chose invalid path
            path_failed = True
            break
            
        path.append(next_s)
        visited_in_path.add(next_s)
        curr = next_s
        
        if len(path) > grid.width * grid.height:
            path_failed = True
            break
    end_time = time.perf_counter()
    runtime_ms = (end_time - start_time) * 1000
    final_path = path if not path_failed and path[-1] == target else []
    return {
        "algorithm": "Q-Learning (RL)",
        "path": final_path,
        "step_count": len(final_path) - 1 if final_path else -1,
        "expanded_nodes": len(expanded_states),  # total states touched in training
        "runtime_ms": runtime_ms,
        "visited_set": expanded_states
    }
# Visualizer
def draw_grid_ascii(grid, path=None, visited=None):
    path_set = set(path) if path else set()
    visited_set = visited if visited else set()
    header = "   " + "".join(f"{x % 10}" for x in range(grid.width))
    print(header)
    print("  +" + "-" * grid.width + "+")
    
    for y in range(grid.height):
        row_chars = []
        for x in range(grid.width):
            coord = (x, y)
            if coord == grid.start:
                row_chars.append("S")
            elif coord == grid.target:
                row_chars.append("T")
            elif coord in grid.walls:
                row_chars.append("#")
            elif coord in path_set:
                row_chars.append("*")
            elif coord in visited_set:
                row_chars.append("x")
            else:
                row_chars.append(".")
        print(f"{y:2d}|" + "".join(row_chars) + "|")
        
    print("  +" + "-" * grid.width + "+")
def print_comparison_table(results):
    print("\n" + "=" * 80)
    print(f"{'Algorithm Comparison':^80}")
    print("=" * 80)
    print(f"{'Algorithm':<30} | {'Path Steps':<10} | {'Expanded Nodes':<15} | {'Runtime (ms)':<15}")
    print("-" * 80)
    for r in results:
        steps = str(r['step_count']) if r['step_count'] >= 0 else "FAILED"
        print(f"{r['algorithm']:<30} | {steps:<10} | {r['expanded_nodes']:<15} | {r['runtime_ms']:<15.2f}")
    print("=" * 80 + "\n")
def main():
    parser = argparse.ArgumentParser(description="Heuristic Graph Pathfinding Agent Search Engine CLI")
    parser.add_argument("--width", type=int, default=20, help="Grid width")
    parser.add_argument("--height", type=int, default=15, help="Grid height")
    parser.add_argument("--density", type=float, default=0.25, help="Random wall density (0.0 to 1.0)")
    parser.add_argument("--maze", type=str, choices=["random", "spiral", "recursive", "empty"], default="random",
                        help="Maze type: random, spiral, recursive, empty")
    parser.add_argument("--episodes", type=int, default=1000, help="Q-learning training episodes")
    
    args = parser.parse_args()
    # Initialize Grid
    grid = Grid(args.width, args.height)
    if args.maze == "random":
        grid.generate_random_obstacles(args.density)
    elif args.maze == "spiral":
        grid.generate_spiral_maze()
    elif args.maze == "recursive":
        grid.generate_recursive_division_maze()
    else:
        grid.clear()
    print(f"Grid size: {grid.width}x{grid.height}")
    print(f"Maze type: {args.maze}")
    print(f"Start: {grid.start} | Target: {grid.target}")
    print("\nInitial Grid Layout:")
    draw_grid_ascii(grid)
    results = []
    # 1. Dijkstra
    print("\nRunning Dijkstra's Algorithm...")
    dijkstra_res = run_dijkstra(grid)
    results.append(dijkstra_res)
    print(f"Dijkstra finished: Steps = {dijkstra_res['step_count']}, Expanded = {dijkstra_res['expanded_nodes']}, Time = {dijkstra_res['runtime_ms']:.2f}ms")
    # 2. A* (Manhattan)
    print("\nRunning A* Search (Manhattan)...")
    astar_man = run_astar(grid, manhattan_distance, "Manhattan")
    results.append(astar_man)
    print(f"A* (Manhattan) finished: Steps = {astar_man['step_count']}, Expanded = {astar_man['expanded_nodes']}, Time = {astar_man['runtime_ms']:.2f}ms")
    # 3. A* (Euclidean)
    print("\nRunning A* Search (Euclidean)...")
    astar_euc = run_astar(grid, euclidean_distance, "Euclidean")
    results.append(astar_euc)
    print(f"A* (Euclidean) finished: Steps = {astar_euc['step_count']}, Expanded = {astar_euc['expanded_nodes']}, Time = {astar_euc['runtime_ms']:.2f}ms")
    # 4. Q-Learning
    print(f"\nRunning Q-Learning loops ({args.episodes} episodes)...")
    q_res = run_q_learning(grid, episodes=args.episodes)
    results.append(q_res)
    if q_res['step_count'] >= 0:
        print(f"Q-Learning finished: Steps = {q_res['step_count']}, States Touched = {q_res['expanded_nodes']}, Training Time = {q_res['runtime_ms']:.2f}ms")
    else:
        print(f"Q-Learning finished: FAILED to find path, States Touched = {q_res['expanded_nodes']}, Training Time = {q_res['runtime_ms']:.2f}ms")
    # Show Dijkstra Grid and Path
    print("\nDijkstra's Path Visual (x = expanded, * = path):")
    draw_grid_ascii(grid, dijkstra_res['path'], dijkstra_res['visited_set'])
    # Show A* Manhattan Grid and Path
    print("\nA* (Manhattan) Path Visual (x = expanded, * = path):")
    draw_grid_ascii(grid, astar_man['path'], astar_man['visited_set'])
    # Show Q-Learning Path
    print("\nQ-Learning (RL) Path Visual (x = states visited in training, * = path):")
    draw_grid_ascii(grid, q_res['path'], q_res['visited_set'])
    # Print comparison table
    print_comparison_table(results)
if __name__ == "__main__":
    main()
