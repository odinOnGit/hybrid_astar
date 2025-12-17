import math
import heapq
import numpy as np

class Node:
    def __init__(self, x, y, yaw, g, h, parent=None, direction=1):
        self.x = x
        self.y = y
        self.yaw = yaw
        self.g = g
        self.h = h
        self.f = g + h
        self.parent = parent
        self.direction = direction

    def __lt__(self, other):
        return self.f < other.f

#new
def compute_2d_costmap(grid, goal_ix, goal_iy):
    h, w = grid.shape
    costmap = np.full((h, w), np.inf)
    pq = [(0, goal_ix, goal_iy)]
    costmap[goal_ix, goal_iy] = 0

    while pq:
        cost, x, y = heapq.heappop(pq)
        for dx, dy in [(-1,0),(1,0),(0,-1),(0,1)]:
            nx, ny = x + dx, y + dy
            if 0 <= nx < h and 0 <= ny < w:
                if grid[nx, ny] == 1:
                    continue
                ncost = cost + 1
                if ncost < costmap[nx, ny]:
                    costmap[nx, ny] = ncost
                    heapq.heappush(pq, (ncost, nx, ny))
    return costmap


class HybridAStar:
    def __init__(self, grid_map, resolution, yaw_resolution,
                 vehicle, step_size=1.0):
        self.map = grid_map
        self.res = resolution
        self.yaw_res = yaw_resolution
        self.vehicle = vehicle
        self.step = step_size
    
    def plan(self, start, goal):

        #new
        if goal is None:
            return None
        #new
        goal_ix = int(goal[0] / self.res)
        goal_iy = int(goal[1] / self.res)
        #self.hmap = compute_2d_costmap(self.map.grid, goal_ix, goal_iy)


        open_list = []
        closed = set()
        best_cost = {}
        max_expansions = 50000      #8000 earlier

        start_node = Node(*start, 0.0, self.heuristic(start, goal))
        heapq.heappush(open_list, start_node)

        expansion_count = 0

        while open_list:
            current = heapq.heappop(open_list)
            #new    
            # ---- ANALYTIC EXPANSION (Tier 1) ----
            #old -- replaced by below if statement
            #analytic_path = self.analytic_expansion(current, goal)

            #--new--#
            # dist_to_goal = math.hypot(goal[0] - current.x, goal[1] - current.y)

            # analytic_path = None
            # if dist_to_goal < 3.5: #0.15, 2.5 earlier
            #     analytic_path = self.analytic_expansion(current, goal)
            # ######
            # if analytic_path:
            #     final = current
            #     for x, y, yaw in analytic_path[1:]:
            #         final = Node(x, y, yaw, final.g, 0.0, final, final.direction)
            #     return self.reconstruct_path(final)

            expansion_count+=1

            if expansion_count % 100 == 0:
                print(f"Expansion {expansion_count}: Node at ({current.x:.2f}, {current.y:.2f}, {current.yaw:.2f}), f={current.f:.2f}")

            idx = self.state_index(current)
            if idx in closed:
                continue
            closed.add(idx)

            if len(closed) % 500 == 0:
                print(f"Closed set size: {len(closed)}, Open list size: {len(open_list)}")

            #expansion_max
            if len(closed) > max_expansions:
                print("Search terminated: expansion limit reached")
                return None


            if self.is_goal(current, goal):
                return self.reconstruct_path(current)

            # for steer in self.vehicle.steer_angles:
            #     for direction in self.vehicle.directions:
            #         nxt = self.propagate(current, steer, direction)
            #         #nxt = self.propagate(current, steer)
            #         if self.collision_free(current, nxt):

            #         #if True:
            #             nxt.h = self.heuristic((nxt.x, nxt.y), goal)
            #             heapq.heappush(open_list, nxt)
            #return None
            for steer in self.vehicle.steer_angles:
                for direction in self.vehicle.directions:
                    nxt = self.propagate(current, steer, direction)

                    if self.collision_free(current, nxt):
                        nxt.h = self.heuristic((nxt.x, nxt.y, nxt.yaw), goal)   
                        nxt_idx = self.state_index(nxt)

                        f_cost = nxt.g + nxt.h #new line
                        if nxt_idx not in best_cost or f_cost < best_cost[nxt_idx]: #new , f_cost, below also
                            best_cost[nxt_idx] = f_cost
                            heapq.heappush(open_list, nxt)

            

    def propagate(self, node, steer, direction):
        dist = direction * self.step
        x, y, yaw = self.vehicle.move(
            node.x, node.y, node.yaw, steer, dist
        )

        steer_cost = abs(steer) * 0.1
        reverse_cost = 0.25 if direction < 0 else 0.0   #1.5 earlier
        motion_cost = abs(dist)

        #new , yaw
        yaw_change = abs(
            (yaw - node.yaw + math.pi) % (2 * math.pi) - math.pi
        )

        yaw_cost = 0.3 * yaw_change


        switch_cost = 0.5 if node.direction != direction else 0.0 #3.0 earlier

        g_new = node.g + motion_cost + steer_cost + reverse_cost + switch_cost + yaw_cost #new , yaw_cost
        return Node(x, y, yaw, g_new, 0.0, node, direction)


    # def heuristic(self, pos, goal):
    #     """
    #     pos  = (x, y, yaw)
    #     goal = (x, y, yaw)
    #     """

    #     # Euclidean distance
    #     dx = goal[0] - pos[0]
    #     dy = goal[1] - pos[1]
    #     dist_cost = math.hypot(dx, dy)

    #     # Yaw difference (normalized)
    #     yaw_diff = abs(
    #         (goal[2] - pos[2] + math.pi) % (2 * math.pi) - math.pi
    #     )

    #     yaw_cost = 0.8 * yaw_diff

    #     return dist_cost + yaw_cost

    #originally used
    # def heuristic(self, pos, goal):
    #     ix = int(pos[0] / self.res)
    #     iy = int(pos[1] / self.res)

    #     if 0 <= ix < self.hmap.shape[0] and 0 <= iy < self.hmap.shape[1]:
    #         h2d = self.hmap[ix, iy] * self.res
    #     else:
    #         h2d = math.hypot(goal[0] - pos[0], goal[1] - pos[1])

    #     # yaw only matters near goal
    #     dx = goal[0] - pos[0]
    #     dy = goal[1] - pos[1]
    #     dist = math.hypot(dx, dy)

    #     yaw_cost = 0.0
    #     if dist < 2.0:
    #         yaw_diff = abs(
    #             (goal[2] - pos[2] + math.pi) % (2 * math.pi) - math.pi
    #         )
    #         yaw_cost = 3.0 * yaw_diff       #old: 1.5

    #     return h2d + yaw_cost

    def heuristic(self, pos, goal):
        x, y, yaw = pos
        gx, gy, gyaw = goal

        # --- 1. Obstacle-aware 2D distance ---
        ix = int(x / self.res)
        iy = int(y / self.res)

        if 0 <= ix < self.hmap.shape[0] and 0 <= iy < self.hmap.shape[1]:
            h_dist = self.hmap[ix, iy] * self.res
        else:
            h_dist = math.hypot(gx - x, gy - y)

        # --- 2. Heading-to-goal penalty ---
        goal_dir = math.atan2(gy - y, gx - x)
        heading_error = abs(
            (goal_dir - yaw + math.pi) % (2 * math.pi) - math.pi
        )

        heading_cost = 0.5 * heading_error   # encourages pointing toward goal

        # --- 3. Final yaw alignment (stronger near goal) ---
        final_yaw_error = abs(
            (gyaw - yaw + math.pi) % (2 * math.pi) - math.pi
        )

        yaw_cost = 0.0
        if h_dist < 3.0:
            yaw_cost = 1.5 * final_yaw_error

        return h_dist + heading_cost + yaw_cost


    # def heuristic(self, pos, goal):
    #     ix = int(pos[0] / self.res)
    #     iy = int(pos[1] / self.res)

    #     if hasattr(self, 'hmap'):
    #         return self.hmap[ix, iy] * self.res

    #     return math.hypot(goal[0] - pos[0], goal[1] - pos[1])

    # def heuristic(self, pos, goal): #old heuristic
    #     # pos: (x, y), goal: (x, y, yaw)
    #     # 1. Non-holonomic part: absolute minimum turning cost
    #     # This is a simplified, optimistic estimate. A full Reeds-Shepp is better.
    #     dx = goal[0] - pos[0]
    #     dy = goal[1] - pos[1]
    #     euclidean_dist = math.hypot(dx, dy)
        
    #     # A simple, more informed heuristic: Euclidean distance + a small penalty for final orientation
    #     # This is NOT strictly admissible but can work practically. For admissibility, use max(euclidean, nonholonomic_min).
    #     return euclidean_dist

    # def heuristic(self, node, goal):
    #     dx = goal[0] - node.x
    #     dy = goal[1] - node.y
    #     dist = math.hypot(dx, dy)

    #     yaw_diff = abs(
    #         ((goal[2] - node.yaw + math.pi) % (2*math.pi)) - math.pi
    #     )

    #     return dist + 0.5 * yaw_diff


    # def is_goal(self, node, goal):
    #     # goal is now assumed to be (goal_x, goal_y, goal_yaw)
    #     pos_tolerance = 0.05
    #     yaw_tolerance = 0.05  # radians, adjust as needed (~3 degrees) #new
        
    #     dist = math.hypot(goal[0] - node.x, goal[1] - node.y)
    #     yaw_diff = abs((node.yaw - goal[2] + math.pi) % (2 * math.pi) - math.pi)  # Normalized difference
        
    #     return (dist < pos_tolerance) and (yaw_diff < yaw_tolerance)

    #new fix two
    def is_goal(self, node, goal):
        dist = math.hypot(goal[0] - node.x, goal[1] - node.y)

        yaw_diff = abs(
            (node.yaw - goal[2] + math.pi) % (2 * math.pi) - math.pi
        )

        #new
        if dist < 0.5:
            return yaw_diff < 0.35
        return False
        #return dist < 0.05 and yaw_diff < 0.3       #new, old: dist = 0.2


    #old
    # def analytic_expansion(self, node, goal):
    #     """
    #     Try direct connection to goal with constant steering (approx RS).
    #     Returns list of poses or None.
    #     """
    #     dx = goal[0] - node.x
    #     dy = goal[1] - node.y
    #     dist = math.hypot(dx, dy)

    #     if dist > 5.0:  # limit analytic try range
    #         return None

    #     target_yaw = math.atan2(dy, dx)

    #     # steering needed to align
    #     yaw_diff = ((target_yaw - node.yaw + math.pi) % (2*math.pi)) - math.pi

    #     if abs(yaw_diff) > self.vehicle.MAX_STEER:
    #         return None

    #     steps = int(dist / self.step)
    #     path = []

    #     for i in range(steps + 1):
    #         t = i / steps
    #         x = node.x + t * dx
    #         y = node.y + t * dy
    #         yaw = node.yaw + t * yaw_diff

    #         if self.map.is_collision(x, y, yaw):
    #             return None

    #             path.append((x, y, yaw))

    #     return path
    #new
    def analytic_expansion(self, node, goal):
        dx = goal[0] - node.x
        dy = goal[1] - node.y
        dist = math.hypot(dx, dy)

        if dist > 6.0:
            return None

        target_yaw = math.atan2(dy, dx)
        yaw_diff = ((target_yaw - node.yaw + math.pi) % (2 * math.pi)) - math.pi

        steer = math.atan2(self.vehicle.WB * yaw_diff, dist)
        if abs(steer) > self.vehicle.MAX_STEER:
            return None

        steps = int(dist / self.step)
        x, y, yaw = node.x, node.y, node.yaw
        path = [(x, y, yaw)]

        for _ in range(steps):
            x, y, yaw = self.vehicle.move(x, y, yaw, steer, self.step)
            if self.map.is_collision(x, y, yaw):
                return None
            path.append((x, y, yaw))

        # final yaw check
        final_yaw_diff = abs(
            (goal[2] - yaw + math.pi) % (2 * math.pi) - math.pi
        )
        if final_yaw_diff > 0.8:    #0.4 earlier
            return None

        # #new fix two
        # # force exact goal pose
            path.append((goal[0], goal[1], goal[2]))

        return path


    # def state_index(self, node):
    #     # Use self.yaw_res directly for binning. Add offsets to ensure non-negative indices.
    #     ix = int(round(node.x / self.res))
    #     iy = int(round(node.y / self.res))
        
    #     # Normalize yaw to [0, 2*pi) before binning
    #     normalized_yaw = node.yaw % (2 * math.pi)
    #     iyaw = int(round(normalized_yaw / self.yaw_res))
        
    #     # Return as a tuple for hashing
    #     return (ix, iy, iyaw)
    def state_index(self, node):
        ix = int(node.x / self.res)
        iy = int(node.y / self.res)

        yaw = node.yaw % (2 * math.pi)
        iyaw = int(yaw / self.yaw_res)

        return (ix, iy, iyaw)


    def collision_free(self, n1, n2):
        length = math.hypot(n2.x - n1.x, n2.y - n1.y)
        steps = max(5, int(length / (0.25 * self.map.res)))

        for i in range(steps + 1):
            t = i / steps
            x = n1.x + t * (n2.x - n1.x)
            y = n1.y + t * (n2.y - n1.y)
            yaw = n1.yaw + t * (n2.yaw - n1.yaw)

            if self.map.is_collision(x, y, yaw):
                return False

        return True



    def reconstruct_path(self, node):
        path = []
        while node:
            path.append((node.x, node.y, node.yaw))
            node = node.parent
        return path[::-1]

    # #new fix two
    # def reconstruct_path(self, node, goal=None):
    #     path = []
    #     while node:
    #         path.append((node.x, node.y, node.yaw))
    #         node = node.parent

    #     path = path[::-1]

    #     if goal is not None:
    #         path[-1] = (goal[0], goal[1], goal[2])

    #     return path

    #     return self.reconstruct_path(final, goal)