"""교육용 2D 지역 SLAM. 위치 단위는 격자 칸, 각도 단위는 라디안.

정답 지도는 센서 생성에만 사용한다. 추정기는 거리 배열과 오차가 있는
이동량만 받는다. 전역 재방문 인식과 루프 폐쇄는 구현하지 않는다.
"""
import math
import random
import numpy as np


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def scan(rows, pose, beams=180, limit=12.0, noise=0.0, rng=None):
    """가상 라이다: 광선을 작은 간격으로 전진시켜 첫 장애물 거리를 측정한다."""
    rng = rng or random.Random(0)
    x, y, heading = pose
    result = []
    for i in range(beams):
        angle = heading + 2 * math.pi * i / beams
        distance = 0.0
        while distance < limit:
            distance = min(limit, distance + 0.02)
            c = math.floor(x + distance * math.cos(angle))
            r = math.floor(y + distance * math.sin(angle))
            if not (0 <= r < len(rows) and 0 <= c < len(rows[0])) or rows[r][c] == '#':
                break
        result.append(max(0.0, min(limit, distance + rng.gauss(0, noise))))
    return result


class LocalSLAM:
    """확률 점유 격자와 점-직선 ICP로 관측을 지도에 맞춰 위치를 보정한다."""

    def __init__(self, width, height, initial_pose, limit=12.0):
        # 초기 자세는 좌표계의 기준을 정하기 위해 처음 한 번만 제공한다.
        self.pose = initial_pose
        self.limit = limit
        self.width, self.height = width, height
        self.odds = [[0.0] * width for _ in range(height)]
        # 격자 칸 하나에 위치를 잘라 넣으면 미세한 이동의 점수가 같아진다.
        # 위치 정합에는 연속 좌표의 관측 끝점을 사용하고, 표시는 점유 격자를 쓴다.
        self.surfaces = {}
        self.last_diagnostics = {"accepted": False, "reason": "initial"}

    def endpoints(self, pose, ranges):
        """최대 거리 관측은 벽이 아니므로 정합 점 집합에서 제외한다."""
        x, y, heading = pose
        return np.array([(x+d*math.cos(heading+2*math.pi*i/len(ranges)),
                          y+d*math.sin(heading+2*math.pi*i/len(ranges)))
                         for i, d in enumerate(ranges) if 0 < d < self.limit-0.2], dtype=float).reshape(-1, 2)

    def reference(self):
        return np.array(list(self.surfaces.values()), dtype=float).reshape(-1, 2)

    def score(self, pose, ranges):
        """측정 끝점이 기존 벽에 겹칠수록 높은 점수. 최대 거리는 벽으로 보지 않는다."""
        points, reference = self.endpoints(pose, ranges), self.reference()
        if not len(points) or not len(reference):
            return 0.0
        squared = ((points[:, None, :] - reference[None, :, :])**2).sum(axis=2).min(axis=1)
        return -float(np.minimum(squared, 0.6**2).mean())

    def match(self, prediction, ranges):
        """반복 최근접점 정합(ICP). 대응점 이상치와 과도한 보정을 거절한다.

        각 반복에서 가까운 벽의 법선을 추정하고 최소제곱으로 위치·각도를 보정한다.
        이는 지역 최적화이며 긴 복도나 반복 구조에서 전역 정답을 보장하지 않는다.
        """
        reference = self.reference()
        candidate = prediction
        if len(reference) < 10:
            return prediction
        for _ in range(15):
            points = self.endpoints(candidate, ranges)
            if len(points) < 10:
                return prediction
            distances = ((points[:, None, :] - reference[None, :, :])**2).sum(axis=2)
            indices = distances.argmin(axis=1)
            nearest = distances[np.arange(len(points)), indices]
            mask = nearest < 0.6**2
            if mask.sum() < max(10, len(points)*0.55):
                self.last_diagnostics = {"accepted": False, "reason": "insufficient_overlap"}
                return prediction
            # 벽을 따라 늘어선 관측점은 같은 물체의 같은 점이 아니다.
            # 점끼리 억지로 맞추면 벽의 접선 방향으로 미끄러지므로 벽 법선 거리만 줄인다.
            equations, residuals = [], []
            for index in np.flatnonzero(mask):
                neighbors = reference[np.argpartition(distances[index], 6)[:7]]
                center = neighbors.mean(axis=0)
                eigenvalues, vectors = np.linalg.eigh((neighbors-center).T @ (neighbors-center))
                if eigenvalues[1] < 1e-8 or eigenvalues[0] > eigenvalues[1]*0.15:
                    continue
                normal = vectors[:, 0]
                relative = points[index] - np.array(candidate[:2])
                equations.append([normal[0], normal[1], -normal[0]*relative[1]+normal[1]*relative[0]])
                residuals.append(float(normal @ (center-points[index])))
            if len(equations) < 10:
                return prediction
            matrix = np.array(equations)
            # 한 방향 벽만 보이면 벽을 따라 이동한 거리는 관측으로 정할 수 없다.
            # 잡음 때문에 수학적 rank가 3이어도 실제로는 거의 퇴화할 수 있으므로
            # 법선 두 방향의 정보량을 비교해 약한 관측에서는 이동량 예측을 유지한다.
            information = np.linalg.eigvalsh(matrix[:, :2].T @ matrix[:, :2])
            if np.linalg.matrix_rank(matrix) < 3 or information[0] < information[1]*0.05:
                self.last_diagnostics = {"accepted": False, "reason": "ambiguous_geometry"}
                return prediction
            dx, dy, da = np.linalg.lstsq(matrix, residuals, rcond=None)[0]
            candidate = (float(candidate[0]+dx), float(candidate[1]+dy), wrap(candidate[2]+float(da)))
            if math.hypot(dx, dy) < 0.0001 and abs(da) < 0.0001:
                break
        displacement = math.hypot(candidate[0]-prediction[0], candidate[1]-prediction[1])
        improvement = self.score(candidate, ranges) - self.score(prediction, ranges)
        accepted = displacement <= 0.5 and abs(wrap(candidate[2]-prediction[2])) <= 0.15
        self.last_diagnostics = {"accepted": accepted, "reason": "within_gate" if accepted else "gate", "point_score_change": improvement}
        return candidate if accepted else prediction

    def update(self, motion, ranges, correct=True):
        """motion은 로봇 기준 전진·옆 이동·회전량이다. 정답 위치는 받지 않는다."""
        forward, sideways, turn = motion
        x, y, heading = self.pose
        prediction = (x + forward * math.cos(heading) - sideways * math.sin(heading),
                      y + forward * math.sin(heading) + sideways * math.cos(heading),
                      wrap(heading + turn))
        self.pose = self.match(prediction, ranges) if correct else prediction
        self.integrate(ranges)
        return self.pose

    def integrate(self, ranges):
        """광선 통과 칸은 빈 공간, 측정 끝점은 장애물로 기록해 로그 오즈를 갱신한다."""
        x, y, heading = self.pose
        for px, py in self.endpoints(self.pose, ranges):
            key = (math.floor(px/0.15), math.floor(py/0.15))
            # 최초 관측을 고정해 뒤의 오차가 기존 기준 벽을 계속 밀어내지 않게 한다.
            self.surfaces.setdefault(key, (float(px), float(py)))
        for i, distance in enumerate(ranges):
            angle = heading + 2 * math.pi * i / len(ranges)
            visited = set()
            steps = max(1, math.ceil(distance / 0.15))
            for j in range(steps + 1):
                d = distance * j / steps
                c, r = math.floor(x + d * math.cos(angle)), math.floor(y + d * math.sin(angle))
                if 0 <= r < self.height and 0 <= c < self.width:
                    visited.add((r, c))
            end = (math.floor(y + distance * math.sin(angle)), math.floor(x + distance * math.cos(angle)))
            for r, c in visited:
                change = 0.85 if (r, c) == end and distance < self.limit - 0.2 else -0.35
                self.odds[r][c] = max(-4, min(4, self.odds[r][c] + change))
