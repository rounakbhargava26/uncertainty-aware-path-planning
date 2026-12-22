import numpy as np

class Sensor:
    def __init__(self, true_map, sensor_range=6, fog_level=0.4, fog_region=None):
        self.true_map = true_map
        self.R = sensor_range
        self.fog_level = fog_level
        self.fog_region = fog_region
        self.h, self.w = true_map.shape

    def _distance(self, a, b):
        return np.linalg.norm(np.array(a) - np.array(b))

    def _fog_at(self, x, y):
        if self.fog_region is None:
            return 0.0
        (x1, y1), (x2, y2) = self.fog_region
        return self.fog_level if x1 <= x <= x2 and y1 <= y <= y2 else 0.0

    def sense(self, vehicle_pos):
        belief = np.full((self.h, self.w), 0.5)
        uncertainty = np.ones((self.h, self.w))

        vx, vy = vehicle_pos

        for x in range(self.h):
            for y in range(self.w):
                d = self._distance((vx, vy), (x, y))
                dist_unc = min(1.0, d / self.R)
                fog_unc = self._fog_at(x, y)

                u = min(1.0, dist_unc + fog_unc)
                uncertainty[x, y] = u

                if self.true_map[x, y] == 1:
                    belief[x, y] = 0.9 * (1 - u) + 0.5 * u
                else:
                    belief[x, y] = 0.1 * (1 - u) + 0.5 * u

        return belief, uncertainty
