import math


class GridMap:
    TILE_W = 42
    TILE_H = 30
    COLS = 5
    ROWS = 2

    def __init__(self, resolution=1.0, cols=COLS, rows=ROWS):
        self.resolution = resolution
        self.cols = cols
        self.rows = rows

        self.x_min = -21
        self.x_max = 21 + 42 * (cols - 1)
        self.y_min = -15
        self.y_max = 15 + 30 * (rows - 1)

        self.width = int(
            (self.x_max - self.x_min) / resolution
        ) + 1

        self.height = int(
            (self.y_max - self.y_min) / resolution
        ) + 1

        self.roads = []

        for r in range(rows):
            dy = r * self.TILE_H

            # Đường chính màu đen
            self.roads.append((
                self.x_min, self.x_max,
                dy - 2.6, dy + 2.6
            ))

            for c in range(cols):
                dx = c * self.TILE_W

                self.roads.extend([
                    # Đại lộ dọc
                    (dx - 21, dx - 18.2,
                     dy - 15, dy + 15),

                    # Đường vào giảng đường
                    (dx + 5.4, dx + 8.6,
                     dy + 2.6, dy + 6.45),

                    # Đường vào thư viện
                    (dx - 8.6, dx - 5.4,
                     dy - 6.95, dy - 2.6),

                    # Đường vào sân trường
                    (dx + 10.4, dx + 13.6,
                     dy + 2.6, dy + 6.45)
                ])

        self.grid = [
            [
                int(self.is_center_on_road(
                    *self.grid_to_world(gx, gy)
                ))
                for gy in range(self.height)
            ]
            for gx in range(self.width)
        ]

    def world_to_grid(self, x, y):
        gx = math.floor(
            (x - self.x_min) / self.resolution
        )
        gy = math.floor(
            (y - self.y_min) / self.resolution
        )
        return gx, gy

    def grid_to_world(self, gx, gy):
        return (
            self.x_min + gx * self.resolution,
            self.y_min + gy * self.resolution
        )

    def is_valid(self, gx, gy):
        return (
            0 <= gx < self.width
            and 0 <= gy < self.height
        )

    def is_free(self, gx, gy):
        return (
            self.is_valid(gx, gy)
            and self.grid[gx][gy] == 1
        )

    def is_on_road(self, x, y):
        return any(
            x0 - 1e-8 <= x <= x1 + 1e-8
            and y0 - 1e-8 <= y <= y1 + 1e-8
            for x0, x1, y0, y1 in self.roads
        )

    def is_center_on_road(self, x, y, margin=0.55):
        return all(
            self.is_on_road(
                x + margin * math.cos(i * math.pi / 4),
                y + margin * math.sin(i * math.pi / 4)
            )
            for i in range(8)
        )

    def is_pose_on_road(self, x, y, yaw):
        c = math.cos(yaw)
        s = math.sin(yaw)

        # Kiểm tra thân và các góc xe
        for dx in (-0.59, 0.0, 0.62):
            for dy in (-0.40, 0.0, 0.40):

                px = x + c * dx - s * dy
                py = y + s * dx + c * dy

                if not self.is_on_road(px, py):
                    return False

        return True