import math

from bisect import bisect_right
from dataclasses import dataclass


# =========================================================
# GEOMETRY
# =========================================================

def distance(a, b):
    return math.hypot(
        a[0] - b[0],
        a[1] - b[1]
    )


def point_segment_distance(p, a, b):

    dx = b[0] - a[0]
    dy = b[1] - a[1]

    ll = dx * dx + dy * dy

    if ll < 1e-9:
        return distance(p, a)

    t = (
        (p[0] - a[0]) * dx
        + (p[1] - a[1]) * dy
    ) / ll

    t = max(0.0, min(1.0, t))

    return distance(
        p,
        (
            a[0] + t * dx,
            a[1] + t * dy
        )
    )


def path_distance(p, points):

    if len(points) == 1:
        return distance(p, points[0])

    return min(
        point_segment_distance(p, a, b)
        for a, b in zip(points, points[1:])
    )


# =========================================================
# GLOBAL PATH
# =========================================================

class Route:

    def __init__(self, path):

        self.path = list(path)

        self.s = [0.0]

        for a, b in zip(self.path, self.path[1:]):

            self.s.append(
                self.s[-1] + distance(a, b)
            )

        self.length = self.s[-1]

    def at(self, s):

        if not self.path:
            return None

        s = max(0.0, min(self.length, s))

        if s >= self.length:
            return self.path[-1]

        i = max(
            0,
            bisect_right(self.s, s) - 1
        )

        a = self.path[i]
        b = self.path[i + 1]

        length = self.s[i + 1] - self.s[i]

        t = (s - self.s[i]) / length

        return (
            a[0] + t * (b[0] - a[0]),
            a[1] + t * (b[1] - a[1])
        )

    def project(self, p, hint):

        if len(self.path) < 2:
            return 0.0

        hint = max(
            0,
            min(hint, len(self.path) - 2)
        )

        best = float('inf')

        best_s = self.s[hint]

        for i in range(
            max(0, hint - 2),
            min(len(self.path) - 1, hint + 13)
        ):

            a = self.path[i]
            b = self.path[i + 1]

            dx = b[0] - a[0]
            dy = b[1] - a[1]

            ll = dx * dx + dy * dy

            if ll < 1e-9:
                continue

            t = (
                (p[0] - a[0]) * dx
                + (p[1] - a[1]) * dy
            ) / ll

            t = max(0.0, min(1.0, t))

            q = (
                a[0] + t * dx,
                a[1] + t * dy
            )

            d = distance(p, q)

            if d < best:

                best = d

                best_s = (
                    self.s[i]
                    + t * math.sqrt(ll)
                )

        return best_s

    def section(self, start, end):

        start = max(
            0.0,
            min(self.length, start)
        )

        end = max(
            start,
            min(self.length, end)
        )

        result = [self.at(start)]

        # Giu lai cac goc cua Global Path
        result.extend(
            self.path[i]
            for i in range(1, len(self.path) - 1)
            if start < self.s[i] < end
        )

        result.append(self.at(end))

        return result


# =========================================================
# THONG TIN DIEM RE TRAI
# =========================================================

@dataclass
class TurnEvent:

    trigger: float

    corner: float

    end: float

    direction: tuple

    exit_yaw: float


# =========================================================
# PHAT HIEN GOC RE TRAI TU A*
# =========================================================

def find_left_turns(route):

    if len(route.path) < 3:
        return []

    candidates = []

    s = 0.75

    while s <= route.length - 0.75:

        angle = 0.0

        b = route.at(s)

        # Nhan dien ca goc 90 do va cac doan cheo A*
        for span in (1.5, 2.5, 4.0):

            a = route.at(
                max(0.0, s - span)
            )

            c = route.at(
                min(route.length, s + span)
            )

            ux = b[0] - a[0]
            uy = b[1] - a[1]

            vx = c[0] - b[0]
            vy = c[1] - b[1]

            if (
                math.hypot(ux, uy) > 0.2
                and math.hypot(vx, vy) > 0.2
            ):

                turn_angle = math.atan2(
                    ux * vy - uy * vx,
                    ux * vx + uy * vy
                )

                angle = max(
                    angle,
                    turn_angle
                )

        # Goc duong lon hon 50 do la re trai
        if angle >= math.radians(50):

            candidates.append(
                (s, angle)
            )

        s += 0.25

    # Gop cac diem thuoc cung mot goc re
    groups = []

    for candidate in candidates:

        if (
            not groups
            or candidate[0] - groups[-1][-1][0] > 0.6
        ):

            groups.append([candidate])

        else:

            groups[-1].append(candidate)

    events = []

    for group in groups:

        corner = max(
            group,
            key=lambda x: x[1]
        )[0]

        # Bat xi nhan va cho truoc goc re
        trigger = max(
            0.0,
            min(
                corner - 3.2,
                group[0][0] - 1.0
            )
        )

        # Diem ket thuc qua goc re
        end = min(
            route.length,
            max(
                corner + 2.5,
                group[-1][0] + 1.0
            )
        )

        a = route.at(
            max(0.0, trigger - 1.0)
        )

        b = route.at(
            min(corner, trigger + 0.75)
        )

        length = distance(a, b)

        if length < 1e-6:
            continue

        direction = (
            (b[0] - a[0]) / length,
            (b[1] - a[1]) / length
        )

        a = route.at(
            max(corner, end - 0.8)
        )

        b = route.at(end)

        exit_yaw = math.atan2(
            b[1] - a[1],
            b[0] - a[0]
        )

        events.append(
            TurnEvent(
                trigger,
                corner,
                end,
                direction,
                exit_yaw
            )
        )

    return events


# =========================================================
# LEFT TURN CONTROLLER
# =========================================================

class LeftTurnController:

    def __init__(self):

        # Toc do khi re trai
        self.turn_speed = 0.45

        # Toc do khi tien gan goc re
        self.approach_speed = 0.50

        # Khoang cach quan sat phuong tien
        self.front_distance = 8.5

        self.rear_distance = 7.5

        # Tuoi du lieu LiDAR toi da khi re
        self.scan_timeout = 0.6

        self.route = Route([])

        self.events = []

        self.event_index = 0

        self.progress = 0.0

        self.state = 'IDLE'

        self.wait_since = None

        self.clear_since = None

    # =====================================================
    # RESET
    # =====================================================

    def reset(self, signals):

        signals.set('OFF')

        self.route = Route([])

        self.events = []

        self.event_index = 0

        self.progress = 0.0

        self.state = 'IDLE'

        self.wait_since = None

        self.clear_since = None

    def set_path(self, path, signals):

        self.reset(signals)

        self.route = Route(path)

        self.events = find_left_turns(
            self.route
        )

    # =====================================================
    # KIEM TRA LIDAR
    # =====================================================

    def ready_scan(self, traffic, scan_age):

        return (
            0.0 <= scan_age <= self.scan_timeout
            and traffic.frames >= 3
        )

    # =====================================================
    # KIEM TRA AN TOAN TRUOC KHI RE
    # =====================================================

    def check_before_turn(
        self,
        robot_xy,
        event,
        traffic,
        scan_age
    ):

        if not self.ready_scan(traffic, scan_age):

            return (
                False,
                'Re trai: dang cho du lieu LiDAR moi'
            )

        ux, uy = event.direction

        nx = -uy
        ny = ux

        rx, ry = robot_xy

        corridor = [robot_xy] + self.route.section(
            self.progress,
            event.end
        )

        # =================================================
        # KIEM TRA XE PHIA TRUOC VA PHIA SAU
        # =================================================

        for x, y, vx, vy, radius, age in traffic.tracks:

            u = (
                (x - rx) * ux
                + (y - ry) * uy
            )

            v = (
                (x - rx) * nx
                + (y - ry) * ny
            )

            vu = vx * ux + vy * uy

            radius = max(
                0.12,
                min(radius, 1.0)
            )

            # Kiem tra ca hai lan duong
            if -1.4 - radius <= v <= 3.6 + radius:

                # Vat the moi, chua du du lieu van toc
                if age < 3:

                    if -5.0 <= u <= 6.0 and (
                        abs(v) <= 0.9 + radius
                        or abs(v - 2.0) <= 0.9 + radius
                    ):

                        return (
                            False,
                            'Re trai: dang xac minh phuong tien'
                        )

                # Xe nguoc chieu dang tien toi
                elif (
                    u > 0.0
                    and u <= self.front_distance + radius
                    and vu < -0.18
                ):

                    return (
                        False,
                        'Re trai: co xe nguoc chieu dang toi'
                    )

                # Xe dang tien toi tu phia sau
                elif (
                    u < 0.0
                    and -u <= self.rear_distance + radius
                    and vu > 0.18
                ):

                    return (
                        False,
                        'Re trai: co xe dang tien toi tu phia sau'
                    )

        # =================================================
        # KIEM TRA VAT CAN TREN DUONG RE
        # =================================================

        for p in traffic.points:

            if path_distance(
                p,
                corridor
            ) < 0.65:

                return (
                    False,
                    'Re trai: duong re dang bi chan'
                )

        # =================================================
        # DU DOAN VAT CAN DONG TRONG 6 GIAY
        # =================================================

        for x, y, vx, vy, radius, age in traffic.tracks:

            if (
                age < 3
                or math.hypot(vx, vy) < 0.18
            ):

                continue

            margin = 0.65 + max(
                0.12,
                min(radius, 1.0)
            )

            for i in range(13):

                t = i * 0.5

                predicted = (
                    x + vx * t,
                    y + vy * t
                )

                if path_distance(
                    predicted,
                    corridor
                ) < margin:

                    return (
                        False,
                        'Re trai: du bao giao cat quy dao'
                    )

        return True, ''

    # =====================================================
    # KIEM TRA AN TOAN TRONG KHI DANG RE
    # =====================================================

    def check_during_turn(
        self,
        robot_xy,
        traffic,
        scan_age
    ):

        if not self.ready_scan(traffic, scan_age):

            return (
                False,
                'Dang re trai: mat du lieu LiDAR'
            )

        corridor = [robot_xy] + self.route.section(
            self.progress,
            self.progress + 1.5
        )

        # Vat can xuat hien truoc mat
        for p in traffic.points:

            if path_distance(p, corridor) < 0.60:

                return (
                    False,
                    'Dang re trai: vat can o truoc quy dao'
                )

        # Du doan nguy co va cham trong 3 giay
        for x, y, vx, vy, radius, age in traffic.tracks:

            if (
                age < 3
                or math.hypot(vx, vy) < 0.18
            ):

                continue

            margin = 0.65 + max(
                0.12,
                min(radius, 1.0)
            )

            for i in range(7):

                t = i * 0.5

                ego = robot_xy if i == 0 else self.route.at(
                    self.progress
                    + self.turn_speed * t
                )

                predicted = (
                    x + vx * t,
                    y + vy * t
                )

                if distance(ego, predicted) < margin:

                    return (
                        False,
                        'Dang re trai: nguy co va cham dong'
                    )

        return True, ''

    # =====================================================
    # STATE MACHINE
    # =====================================================

    def step(
        self,
        pose,
        path_index,
        traffic,
        signals,
        now,
        scan_age
    ):

        if not self.events:
            return False, None, ''

        robot_xy = pose[:2]

        self.progress = max(
            self.progress,
            self.route.project(
                robot_xy,
                path_index
            )
        )

        # =================================================
        # IDLE: DANG CHAY BINH THUONG
        # =================================================

        if self.state == 'IDLE':

            while (
                self.event_index < len(self.events)
                and self.progress
                > self.events[self.event_index].end
            ):

                self.event_index += 1

            if self.event_index >= len(self.events):

                return False, None, ''

            event = self.events[self.event_index]

            if self.progress < event.trigger:

                # Giam toc khi tien gan goc re
                if event.trigger - self.progress <= 1.8:

                    return (
                        False,
                        self.approach_speed,
                        ''
                    )

                return False, None, ''

            # Bat xi nhan trai
            self.state = 'WAIT'

            self.wait_since = now

            self.clear_since = None

            signals.set('LEFT')

        event = self.events[self.event_index]

        # =================================================
        # WAIT: CHO AN TOAN
        # =================================================

        if self.state == 'WAIT':

            clear, reason = self.check_before_turn(
                robot_xy,
                event,
                traffic,
                scan_age
            )

            if not clear:

                self.clear_since = None

                return True, 0.0, reason

            if self.clear_since is None:

                self.clear_since = now

            # Xi nhan it nhat 1.2 giay
            # Duong an toan lien tuc it nhat 1 giay
            if (
                now - self.wait_since < 1.2
                or now - self.clear_since < 1.0
                or not signals.ready('LEFT')
            ):

                return (
                    True,
                    0.0,
                    'Re trai: dang bat xi nhan va cho an toan'
                )

            self.state = 'TURN'

            self.clear_since = None

        # =================================================
        # TURN: DANG RE TRAI
        # =================================================

        if self.state == 'TURN':

            yaw_error = abs(
                math.atan2(
                    math.sin(pose[2] - event.exit_yaw),
                    math.cos(pose[2] - event.exit_yaw)
                )
            )

            # Kiem tra hoan thanh goc re
            if self.progress >= event.end and (
                yaw_error < math.radians(35)
                or self.progress >= event.end + 1.0
            ):

                signals.set('OFF')

                self.state = 'IDLE'

                self.event_index += 1

                self.wait_since = None

                self.clear_since = None

                return (
                    False,
                    self.turn_speed,
                    ''
                )

            # Van giam sat vat can khi dang re
            clear, reason = self.check_during_turn(
                robot_xy,
                traffic,
                scan_age
            )

            if not clear:

                return True, 0.0, reason

            return (
                False,
                self.turn_speed,
                ''
            )

        return False, None, ''