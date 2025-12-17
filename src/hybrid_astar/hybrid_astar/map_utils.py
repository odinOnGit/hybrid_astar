# import numpy as np

# class GridMap:
    

#     def __init__(self, width, height, resolution):
#         self.res = resolution
#         self.grid = np.zeros((width, height))
#         for y in range(10, 40):
#             self.set_obstacle(15, y)
#     def set_obstacle(self, x, y):
#         self.grid[int(x), int(y)] = 1

#     def is_collision(self, x, y):
#         ix = int(x / self.res)
#         iy = int(y / self.res)

#         if ix < 0 or iy < 0:
#             return True
#         if ix >= self.grid.shape[0] or iy >= self.grid.shape[1]:
#             return True

#         return self.grid[ix, iy] == 1


#         # --- inflate by 1 cell ---
#         # for dx in [-1, 0, 1]:
#         #     for dy in [-1, 0, 1]:
#         #         nx = ix + dx
#         #         ny = iy + dy
#         #         if 0 <= nx < self.grid.shape[0] and 0 <= ny < self.grid.shape[1]:
#         #             if self.grid[nx, ny] == 1:
#         #                 return True

import math
import numpy as np

class GridMap:
    def __init__(self, width, height, resolution, vehicle):
        self.res = resolution
        self.grid = np.zeros((width, height))
        self.vehicle = vehicle

    def set_obstacle(self, x, y):
        self.grid[int(x), int(y)] = 1

    def is_collision(self, x, y, yaw):
        """
        Oriented rectangular vehicle collision check
        """

        # vehicle parameters
        RF = self.vehicle.RF
        RB = self.vehicle.RB
        W  = self.vehicle.W

        # vehicle center shifted to geometric center
        dl = (RF - RB) / 2.0
        cx = x + dl * math.cos(yaw)
        cy = y + dl * math.sin(yaw)

        # bounding radius for quick reject
        r = (RF + RB) / 2.0

        ix = int(cx / self.res)
        iy = int(cy / self.res)

        cells = int(math.ceil((r + W) / self.res))

        for dx in range(-cells, cells + 1):
            for dy in range(-cells, cells + 1):
                nx = ix + dx
                ny = iy + dy

                if nx < 0 or ny < 0:
                    continue
                if nx >= self.grid.shape[0] or ny >= self.grid.shape[1]:
                    continue

                if self.grid[nx, ny] == 0:
                    continue

                # transform obstacle cell into vehicle frame
                ox = (nx + 0.5) * self.res - cx
                oy = (ny + 0.5) * self.res - cy

                rx =  ox * math.cos(yaw) + oy * math.sin(yaw)
                ry = -ox * math.sin(yaw) + oy * math.cos(yaw)

                if abs(rx) <= r and abs(ry) <= W / 2.0:
                    return True



        return False
