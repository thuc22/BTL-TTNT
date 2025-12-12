from maze_logic import MazeSolver, solve_bfs
from random_map_generator import generate_map_with_paths

maze = generate_map_with_paths(width=20, height=15, min_paths=30)
maze = [list(row) for row in maze]
start = (1,1)
goal = (18,13)
maze[start[1]][start[0]]='o'
maze[goal[1]][goal[0]]='x'

logs = []
def log_step(info):
    logs.append(info)
    print(f"Bước {info['step']}: {info['pos']}, dist={info['distance']:.2f}, act={info['action']}")

solver = MazeSolver(maze, draw_search_step=log_step, algorithm_type='BFS')
solver.initial = start
solver.goal = goal

res = solve_bfs(solver)
if res is None:
    print('No path')
else:
    path = [s for a,s in res.path()]
    print('Path length', len(path))

print('Logged steps', len(logs))

