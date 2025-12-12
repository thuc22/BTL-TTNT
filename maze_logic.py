import math

# Định nghĩa các hướng di chuyển và chi phí tương ứng
COSTS = {
    "up": 1.0,
    "down": 1.0,
    "left": 1.0,
    "right": 1.0
}

class MazeSolver:
    def __init__(self, board, draw_search_step=None, algorithm_type="DFS"):
        self.board = board
        self.goal = (0, 0)
        self.initial = (0, 0)
        self.explored = set()  # Biến lưu các trạng thái đã được khám phá
        self.draw_search_step = draw_search_step  # Callback để vẽ quá trình duyệt
        self.step_count = 0  # Đếm số bước đi
        self.algorithm_type = algorithm_type  # BFS hoặc DFS

        # Xác định điểm bắt đầu và kết thúc
        for y, row in enumerate(self.board):
            for x, cell in enumerate(row):
                if cell.lower() == "o":
                    self.initial = (x, y)
                elif cell.lower() == "x":
                    self.goal = (x, y)


    def calculate_distance(self, state):
        """Tính khoảng cách Euclidean từ state đến goal"""
        x, y = state
        gx, gy = self.goal
        return math.sqrt((x - gx) ** 2 + (y - gy) ** 2)

    def get_evaluation_function(self):
        # Trả về tên hàm đánh giá tùy theo loại thuật toán
        if getattr(self, 'algorithm_type', None) == 'BFS':
            return 'Sử dụng hàm đánh giá: Khoảng cách Euclidean (để chọn bước tiếp theo)'
        return 'Sử dụng tìm kiếm sâu trước (DFS - Uninformed Search)'

# Kết quả đường đi tương thích (có method path())
class PathResult:
    def __init__(self, actions_and_states):
        # actions_and_states: list of (action, state), include (None, start) first
        self._path = actions_and_states

    def path(self):
        return self._path

# BFS tùy chỉnh: chạy 1 luồng (một nhánh) bằng cách chọn 1 neighbor tốt nhất theo khoảng cách
def solve_bfs(solver, use_graph_search=True):
    start = solver.initial
    goal = solver.goal
    board = solver.board
    rows = len(board)
    cols = len(board[0])

    def valid(cell):
        x, y = cell
        return 0 <= x < cols and 0 <= y < rows and board[y][x] != '#'

    direction_order = [
        ("up", (0, -1)),
        ("down", (0, 1)),
        ("left", (-1, 0)),
        ("right", (1, 0)),
    ]

    visited = set()
    parent = {}  # child -> (parent, action)
    path_stack = [start]
    actions_stack = []  # parallel list of actions that led to nodes in path_stack (first element unused)

    current = start
    visited.add(start)

    # Reset solver step count for logging
    if hasattr(solver, 'step_count'):
        solver.step_count = 0
    solver.algorithm_type = 'BFS'

    # Helper to call draw_search_step for a node
    def log_node(pos, action):
        if solver.draw_search_step:
            solver.step_count += 1
            solver.draw_search_step({
                'pos': pos,
                'step': solver.step_count,
                'distance': solver.calculate_distance(pos),
                'action': action
            })

    # Log the start as step 1
    log_node(start, 'start')

    # Main loop: greedy single-branch search with backtracking when dead-end
    while True:
        if current == goal:
            break

        # gather unvisited neighbors
        neighbors = []
        for act, (dx, dy) in direction_order:
            nx, ny = current[0] + dx, current[1] + dy
            nb = (nx, ny)
            if valid(nb) and nb not in visited:
                neighbors.append((act, nb, solver.calculate_distance(nb)))

        if neighbors:
            # choose neighbor with minimum distance (evaluation function)
            neighbors.sort(key=lambda x: x[2])
            chosen_act, chosen_cell, _ = neighbors[0]
            # move forward
            parent[chosen_cell] = (current, chosen_act)
            path_stack.append(chosen_cell)
            actions_stack.append(chosen_act)
            visited.add(chosen_cell)
            current = chosen_cell
            # log the chosen node
            log_node(current, chosen_act)
            continue
        else:
            # dead-end: backtrack
            if current == start:
                # no path found
                return None
            # pop current
            path_stack.pop()
            if actions_stack:
                actions_stack.pop()
            # set current to parent
            current = path_stack[-1]
            continue

    # reconstruct actions/states list for PathResult
    actions_and_states = []
    # include start first
    actions_and_states.append((None, start))
    prev = start
    for act in actions_stack:
        # compute next state from prev using action
        next_state = None
        for a, (dx, dy) in direction_order:
            if a == act:
                next_state = (prev[0] + dx, prev[1] + dy)
                break
        actions_and_states.append((act, next_state))
        prev = next_state

    return PathResult(actions_and_states)

# DFS tùy chỉnh: chạy 1 luồng (depth-first) với bắt đầu từ bước 1
def solve_dfs(solver, use_graph_search=True):
    start = solver.initial
    goal = solver.goal
    board = solver.board
    rows = len(board)
    cols = len(board[0])

    def valid(cell):
        x, y = cell
        return 0 <= x < cols and 0 <= y < rows and board[y][x] != '#'

    direction_order = [
        ("up", (0, -1)),
        ("down", (0, 1)),
        ("left", (-1, 0)),
        ("right", (1, 0)),
    ]

    visited = set()
    parent = {}  # child -> (parent, action)
    path_stack = [start]
    actions_stack = []  # parallel list of actions

    current = start
    visited.add(start)

    # Reset solver step count for logging
    if hasattr(solver, 'step_count'):
        solver.step_count = 0
    solver.algorithm_type = 'DFS'

    # Helper to call draw_search_step for a node
    def log_node(pos, action):
        if solver.draw_search_step:
            solver.step_count += 1
            solver.draw_search_step({
                'pos': pos,
                'step': solver.step_count,
                'distance': solver.calculate_distance(pos),
                'action': action
            })

    # Log the start as step 1
    log_node(start, 'start')

    # Main loop: depth-first search with backtracking
    while True:
        if current == goal:
            break

        # gather unvisited neighbors (depth-first: use stack order)
        neighbors = []
        for act, (dx, dy) in direction_order:
            nx, ny = current[0] + dx, current[1] + dy
            nb = (nx, ny)
            if valid(nb) and nb not in visited:
                neighbors.append((act, nb, solver.calculate_distance(nb)))

        if neighbors:
            # For DFS, take the first unvisited neighbor (depth-first order)
            chosen_act, chosen_cell, _ = neighbors[0]
            # move forward
            parent[chosen_cell] = (current, chosen_act)
            path_stack.append(chosen_cell)
            actions_stack.append(chosen_act)
            visited.add(chosen_cell)
            current = chosen_cell
            # log the chosen node
            log_node(current, chosen_act)
            continue
        else:
            # dead-end: backtrack
            if current == start:
                # no path found
                return None
            # pop current
            path_stack.pop()
            if actions_stack:
                actions_stack.pop()
            # set current to parent
            current = path_stack[-1]
            continue

    # reconstruct actions/states list for PathResult
    actions_and_states = []
    # include start first
    actions_and_states.append((None, start))
    prev = start
    for act in actions_stack:
        # compute next state from prev using action
        next_state = None
        for a, (dx, dy) in direction_order:
            if a == act:
                next_state = (prev[0] + dx, prev[1] + dy)
                break
        actions_and_states.append((act, next_state))
        prev = next_state

    return PathResult(actions_and_states)
