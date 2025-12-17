import math
import numpy as np

class VehicleModel:
    def __init__(self):
        # Vehicle geometry (from reference code)
        self.RF = 1.7     # front overhang
        self.RB = 1.0     # rear overhang
        self.W  = 1.5     # width
        self.WB = 2.5     # wheelbase

        self.MAX_STEER = 1.047

        self.length = self.RF + self.RB

        # Steering discretization
        self.N_STEER = 7 #new , was 7
        self.steer_angles = np.linspace(
            -self.MAX_STEER,
            self.MAX_STEER,
            self.N_STEER
        )

        self.directions = [1.0, -1.0]

    # def move(self, x, y, yaw, steer, dist): #old
    #     yaw_new = yaw + dist * math.tan(steer) / self.WB
    #     x_new = x + dist * math.cos(yaw)
    #     y_new = y + dist * math.sin(yaw)
    #     return x_new, y_new, yaw_new

    #new
    def move(self, x, y, yaw, steer, dist):
        if abs(steer) < 1e-4:
            # straight
            x_new = x + dist * math.cos(yaw)
            y_new = y + dist * math.sin(yaw)
            yaw_new = yaw
        else:
            R = self.WB / math.tan(steer)
            dtheta = dist / R

            cx = x - R * math.sin(yaw)
            cy = y + R * math.cos(yaw)

            yaw_new = yaw + dtheta
            x_new = cx + R * math.sin(yaw_new)
            y_new = cy - R * math.cos(yaw_new)

        return x_new, y_new, yaw_new
