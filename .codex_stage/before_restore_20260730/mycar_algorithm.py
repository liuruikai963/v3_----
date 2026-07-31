"""
mycar_algorithm.py

最长白列搜线法 —— 与 MCU 当前逻辑一致。
  - 全局 Otsu 二值化 + 3x3 均值滤波
  - 最长白列确定赛道底部范围
  - 逐行用「白→黑跳变」找左右边界
  - 四拐点检测 + 十字左右边界拟合补线
  - 十字直行中线拟合
  - 底部 near_rows 行平均偏差
"""

from __future__ import annotations

from algorithm_interface import AlgorithmParams, LineFitResult
from image_io import GrayImage


class MyCarLineFitAlgorithm:
    """纯软件实现版，与 MCU 当前摄像头及十字算法对齐。"""

    name = "MyCar算法"
    simulation_height = 70

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        pass

    # ─── 3x3 均值滤波 ────────────────────────────────────────
    @staticmethod
    def _mean_filter(src: GrayImage, h: int, w: int) -> list[list[int]]:
        out: list[list[int]] = [[0] * w for _ in range(h)]
        for row in range(h):
            for col in range(w):
                if row == 0 or row == h - 1 or col == 0 or col == w - 1:
                    out[row][col] = src[row][col]
                else:
                    s = (src[row - 1][col - 1] + src[row - 1][col] + src[row - 1][col + 1] +
                         src[row][col - 1]     + src[row][col]     + src[row][col + 1] +
                         src[row + 1][col - 1] + src[row + 1][col] + src[row + 1][col + 1])
                    out[row][col] = s // 9
        return out

    # ─── 全局 Otsu ────────────────────────────────────────────
    @staticmethod
    def _otsu_threshold(gray: list[list[int]], h: int, w: int) -> int:
        total = h * w
        hist = [0] * 256
        for row in gray:
            for v in row:
                hist[v] += 1

        sum_all = sum(t * hist[t] for t in range(256))
        w0 = 0
        sum0 = 0
        best_var = 0.0
        threshold = 128

        for t in range(256):
            w0 += hist[t]
            if w0 == 0:
                continue
            sum0 += t * hist[t]
            w1 = total - w0
            if w1 == 0:
                break
            m0 = sum0 / w0
            m1 = (sum_all - sum0) / w1
            var = w0 * w1 * (m0 - m1) * (m0 - m1)
            if var > best_var:
                best_var = var
                threshold = t

        return threshold

    # ─── 最长白列搜线法 ─────────────────────────────────────────
    @staticmethod
    def _scan_edges(binary: list[list[int]], h: int, w: int, thresh: int):
        """最长白列搜线法（与 MCU 逻辑一致）

        第一步：每列从底部向上数连续白点
        第二步：找左右最长白列（确定赛道在底部的左右范围）
        第三步：逐行用「白→黑跳变」在最长白列范围内找边界
        """
        mid = w // 2

        # 第一步：每列从底部向上数连续白点
        col_white_count = [0] * w
        for col in range(w):
            cnt = 0
            for row in range(h - 1, -1, -1):
                if binary[row][col] > thresh:
                    cnt += 1
                else:
                    break
            col_white_count[col] = cnt

        # 第二步：左最长白列（左→右）、右最长白列（右→左）
        left_max_count = 0
        left_max_col = mid
        for col in range(w):
            if col_white_count[col] > left_max_count:
                left_max_count = col_white_count[col]
                left_max_col = col

        right_max_count = 0
        right_max_col = mid
        for col in range(w - 1, -1, -1):
            if col_white_count[col] > right_max_count:
                right_max_count = col_white_count[col]
                right_max_col = col

        # 长度 L 从底部连续计数，所以 H-L 是该侧允许搜线的最上方行。
        # 更上方已被黑色截断，不能继续扫描再次出现的孤立白块。
        left_valid_start = h - left_max_count
        right_valid_start = h - right_max_count

        # 第三步：逐行找左右边界
        left_edge = [0] * h
        right_edge = [0] * h
        center_line = [0] * h
        left_ok = [0] * h
        right_ok = [0] * h
        valid_count = 0

        for row in range(h):
            left = 0
            right = w - 1
            found_left = False
            found_right = False
            boundary_left = 0
            boundary_right = 0

            # 左侧只在左最长白列连续覆盖范围内搜线。
            if row >= left_valid_start:
                for col in range(left_max_col, 0, -1):
                    if binary[row][col] > thresh and binary[row][col - 1] <= thresh:
                        left = col
                        found_left = True
                        boundary_left = 1
                        break
            if not found_left:
                # 没有真实跳变时以屏幕左侧兜底，但边界标志仍保持丢线。
                left = 0
                found_left = True

            # 右侧独立使用右最长白列范围。
            if row >= right_valid_start:
                for col in range(right_max_col, w - 1):
                    if binary[row][col] > thresh and binary[row][col + 1] <= thresh:
                        right = col
                        found_right = True
                        boundary_right = 1
                        break
            if not found_right:
                # 没有真实跳变时以屏幕右侧兜底，但边界标志仍保持丢线。
                right = w - 1
                found_right = True

            if found_left and found_right and right > left:
                left_edge[row] = left
                right_edge[row] = right
                center_line[row] = (left + right) // 2
            elif row > 0:
                left_edge[row] = left_edge[row - 1]
                right_edge[row] = right_edge[row - 1]
                center_line[row] = center_line[row - 1]
            else:
                left_edge[row] = mid
                right_edge[row] = mid
                center_line[row] = mid

            left_ok[row] = boundary_left
            right_ok[row] = boundary_right
            if boundary_left and boundary_right:
                valid_count += 1

        return (left_edge, right_edge, center_line, left_ok, right_ok,
                valid_count, left_max_col, right_max_col,
                left_max_count, right_max_count)

    # ─── 十字路口：四拐点检测与补线 ──────────────────────────────
    @staticmethod
    def _find_missing_pair(valid: list[int], h: int) -> tuple[int, int] | None:
        """寻找最长连续缺口；数组采用 MCU 坐标：row0=近车。"""
        row = 1
        best_len = 0
        best_pair: tuple[int, int] | None = None
        while row < h - 1:
            if valid[row]:
                row += 1
                continue
            start = row
            while row < h and not valid[row]:
                row += 1
            length = row - start
            if start > 0 and row < h and length >= 4 and length > best_len:
                best_len = length
                best_pair = (start - 1, row)
        return best_pair

    @staticmethod
    def _find_left_down(edge: list[int], valid: list[int], h: int, w: int) -> int:
        if h < 4 or not valid[0] or not valid[1] or not valid[3]:
            return -1
        for i in range(1, h - 2):
            if (abs(edge[i] - edge[i - 1]) < 5
                    and abs(edge[i + 1] - edge[i]) < 5
                    and edge[i + 2] - edge[i + 1] > 3
                    and valid[i + 1]
                    and edge[i + 1] < w - 8
                    and i + 1 < h // 3):
                return i + 1
        return -1

    @staticmethod
    def _find_right_down(edge: list[int], valid: list[int], h: int) -> int:
        if h < 4 or not valid[0] or not valid[1] or not valid[3]:
            return -1
        for i in range(1, h - 2):
            if (abs(edge[i] - edge[i - 1]) < 5
                    and abs(edge[i + 1] - edge[i]) < 5
                    and edge[i + 2] - edge[i + 1] < -3
                    and valid[i + 1]
                    and edge[i + 1] > 2
                    and i + 1 < h // 3):
                return i + 1
        return -1

    @staticmethod
    def _find_left_up(
        edge: list[int], valid: list[int], h: int, w: int, down_y: int
    ) -> int:
        for i in range(1, h - 2):
            if (edge[i] - edge[i - 1] < -3
                    and abs(edge[i + 1] - edge[i]) < 4
                    and abs(edge[i + 2] - edge[i + 1]) < 4
                    and valid[i]
                    and edge[i] < w - 7
                    and (down_y < 0 or i > down_y)):
                return i
        return -1

    @staticmethod
    def _find_right_up(
        edge: list[int], valid: list[int], h: int, down_y: int
    ) -> int:
        for i in range(1, h - 2):
            if (edge[i] - edge[i - 1] > 3
                    and abs(edge[i + 1] - edge[i]) < 4
                    and abs(edge[i + 2] - edge[i + 1]) < 4
                    and valid[i]
                    and edge[i] > 2
                    and (down_y < 0 or i > down_y)):
                return i
        return -1

    @classmethod
    def _find_cross_turn_points(
        cls,
        left: list[int],
        right: list[int],
        left_valid: list[int],
        right_valid: list[int],
        h: int,
        w: int,
    ) -> tuple[int, int, int, int]:
        """返回 left_down, left_up, right_down, right_up；未找到为 -1。"""
        left_gap = cls._find_missing_pair(left_valid, h)
        right_gap = cls._find_missing_pair(right_valid, h)

        left_down = cls._find_left_down(left, left_valid, h, w)
        right_down = cls._find_right_down(right, right_valid, h)
        left_up = cls._find_left_up(left, left_valid, h, w, left_down)
        right_up = cls._find_right_up(right, right_valid, h, right_down)

        # 与 MCU 一致：差分法未找到时，使用最长真实边界缺口的两端补位。
        if left_gap is not None:
            if left_down < 0:
                left_down = left_gap[0]
            if left_up < 0:
                left_up = left_gap[1]
        if right_gap is not None:
            if right_down < 0:
                right_down = right_gap[0]
            if right_up < 0:
                right_up = right_gap[1]
        return left_down, left_up, right_down, right_up

    @staticmethod
    def _fit_four_points(
        edge: list[int], y1: int, y2: int, y3: int, y4: int
    ) -> tuple[float, float]:
        """四点最小二乘拟合 x=B*y+A，与 MCU advanced_regression() 一致。"""
        ys = (y1, y2, y3, y4)
        xs = (edge[y1], edge[y2], edge[y3], edge[y4])
        sy = float(sum(ys))
        sx = float(sum(xs))
        syy = float(sum(y * y for y in ys))
        syx = float(sum(y * x for y, x in zip(ys, xs)))
        denominator = 4.0 * syy - sy * sy
        if denominator <= 0.01:
            return 0.0, 0.0
        b = (4.0 * syx - sy * sx) / denominator
        a = (sx - b * sy) / 4.0
        return b, a

    @staticmethod
    def _repair_edge(
        edge: list[int], start: int, end: int, b: float, a: float,
        w: int, is_left: bool,
    ) -> list[bool]:
        repaired = [False] * len(edge)
        for row in range(start, end):
            value = int(b * row + a)
            if value < 0 or value >= w:
                value = w - 1 if is_left else 0
            edge[row] = value
            repaired[row] = True
        return repaired

    @staticmethod
    def _repair_center_by_fit(
        center: list[int],
        left: list[int],
        right: list[int],
        left_valid: list[int],
        right_valid: list[int],
        start: int,
        end: int,
        h: int,
        w: int,
    ) -> bool:
        """用十字远端真实左右边界中点拟合直行中线。"""
        samples: list[tuple[float, float]] = []
        for row in range(end, h):
            if (left_valid[row] and right_valid[row]
                    and right[row] - left[row] < w * 3 // 4):
                samples.append((float(row), (left[row] + right[row]) * 0.5))
        if len(samples) < 6:
            return False

        sy = sum(y for y, _ in samples)
        sx = sum(x for _, x in samples)
        syy = sum(y * y for y, _ in samples)
        syx = sum(y * x for y, x in samples)
        denominator = len(samples) * syy - sy * sy
        if denominator < 0.01:
            return False

        b = (len(samples) * syx - sy * sx) / denominator
        a = (sx - b * sy) / len(samples)
        for row in range(start, end):
            center[row] = max(0, min(w - 1, int(b * row + a)))
        return True

    @classmethod
    def _repair_cross(
        cls,
        left: list[int],
        right: list[int],
        center: list[int],
        left_valid: list[int],
        right_valid: list[int],
        corners: tuple[int, int, int, int],
        h: int,
        w: int,
    ) -> tuple[bool, list[bool], list[bool], list[bool]]:
        left_down, left_up, right_down, right_up = corners
        repaired_left = [False] * h
        repaired_right = [False] * h
        repaired_center = [False] * h

        longest_lost = 0
        current_lost = 0
        for row in range(h):
            if not left_valid[row] and not right_valid[row]:
                current_lost += 1
                longest_lost = max(longest_lost, current_lost)
            else:
                current_lost = 0

        trigger = (
            longest_lost >= 4
            and min(corners) >= 0
            and left_down < left_up
            and right_down < right_up
            and abs(left_up - right_up) <= 55
            and abs(left_down - right_down) <= 55
        )
        if not trigger:
            return False, repaired_left, repaired_right, repaired_center

        left_done = left_down >= 2 and left_up <= h - 3 and left_down < left_up
        right_done = right_down >= 2 and right_up <= h - 3 and right_down < right_up

        if left_done:
            b, a = cls._fit_four_points(
                left, left_down - 2, left_down, left_up, left_up + 2)
            repaired_left = cls._repair_edge(
                left, left_down, left_up, b, a, w, True)
        if right_done:
            b, a = cls._fit_four_points(
                right, right_down - 2, right_down, right_up, right_up + 2)
            repaired_right = cls._repair_edge(
                right, right_down, right_up, b, a, w, False)

        if left_done and right_done:
            start = min(left_down, right_down)
            end = max(left_up, right_up)
            if not cls._repair_center_by_fit(
                    center, left, right, left_valid, right_valid,
                    start, end, h, w):
                for row in range(start, end):
                    center[row] = (left[row] + right[row]) // 2
            for row in range(start, end):
                repaired_center[row] = True
        elif left_done:
            for row in range(left_down, left_up):
                center[row] = (left[row] + right[row]) // 2
                repaired_center[row] = True
        elif right_done:
            for row in range(right_down, right_up):
                center[row] = (left[row] + right[row]) // 2
                repaired_center[row] = True

        active = left_done or right_done
        return active, repaired_left, repaired_right, repaired_center

    # ─── 主处理入口 ───────────────────────────────────────────
    def process(self, gray: GrayImage, params: AlgorithmParams) -> LineFitResult:
        display_h = len(gray)
        w = len(gray[0]) if display_h else 0
        h = min(self.simulation_height, display_h)
        display_top = display_h - h

        # MCU 实际只接收 70 行：上位机保留 120 行显示，但仅处理底部 70 行。
        work_gray = gray[display_top:]

        # 1. 均值滤波
        filtered = self._mean_filter(work_gray, h, w)

        # 2. Otsu 阈值
        threshold = self._otsu_threshold(filtered, h, w)

        # 3. 左右寻线
        (left_edge, right_edge, center_line, left_ok, right_ok,
         valid_count, left_max_col, right_max_col,
         left_max_count, right_max_count) = \
            self._scan_edges(filtered, h, w, threshold)

        # 4. 十字检测和补线。
        # 上位机图像 row0 在画面顶部；MCU row0 在近车端，因此先上下翻转后
        # 执行同一套十字逻辑，完成后再翻回上位机坐标用于绘制。
        mcu_left = left_edge[::-1]
        mcu_right = right_edge[::-1]
        mcu_center = center_line[::-1]
        mcu_left_ok = left_ok[::-1]
        mcu_right_ok = right_ok[::-1]

        corners = self._find_cross_turn_points(
            mcu_left, mcu_right, mcu_left_ok, mcu_right_ok, h, w)

        # 拐点的横坐标取补线前的真实边界，避免拟合后圆圈位置被覆盖。
        turn_points: list[tuple[int, int, str]] = []
        corner_specs = (
            (corners[0], mcu_left, "左下"),
            (corners[1], mcu_left, "左上"),
            (corners[2], mcu_right, "右下"),
            (corners[3], mcu_right, "右上"),
        )
        for mcu_row, edge, label in corner_specs:
            if 0 <= mcu_row < h:
                turn_points.append((
                    edge[mcu_row],
                    display_top + h - 1 - mcu_row,
                    label,
                ))

        (cross_active, repaired_left_mcu, repaired_right_mcu,
         repaired_center_mcu) = self._repair_cross(
            mcu_left, mcu_right, mcu_center,
            mcu_left_ok, mcu_right_ok, corners, h, w)

        local_left = mcu_left[::-1]
        local_right = mcu_right[::-1]
        local_center = mcu_center[::-1]
        local_repaired_left = repaired_left_mcu[::-1]
        local_repaired_right = repaired_right_mcu[::-1]
        local_repaired_center = repaired_center_mcu[::-1]

        # 5. 丢线判断
        line_valid = valid_count >= h // 4

        # 6. 偏差计算（底部 near_rows 行）
        near_rows = params.near_rows if hasattr(params, 'near_rows') else 40
        near_rows = max(1, min(h, near_rows))
        near_start = h - near_rows
        if line_valid and near_start < h:
            avg_center = sum(local_center[near_start:]) // (h - near_start)
            deviation = w // 2 - avg_center
        else:
            deviation = 0

        local_center_visible_start = max(
            h - left_max_count, h - right_max_count)
        repaired_center_rows = [
            row for row, repaired in enumerate(local_repaired_center) if repaired
        ]
        if repaired_center_rows:
            local_center_visible_start = min(
                local_center_visible_start, repaired_center_rows[0])

        # 算法结果映射回 120 行显示坐标；顶部 50 行保持不可见、不参与控制。
        left_edge = [0] * display_top + local_left
        right_edge = [max(0, w - 1)] * display_top + local_right
        center_line = [w // 2] * display_top + local_center
        repaired_left = [False] * display_top + local_repaired_left
        repaired_right = [False] * display_top + local_repaired_right
        repaired_center = [False] * display_top + local_repaired_center
        center_visible_start = display_top + local_center_visible_start

        return LineFitResult(
            width=w,
            height=display_h,
            left_edge=left_edge,
            right_edge=right_edge,
            center_line=center_line,
            deviation=deviation,
            line_valid=line_valid,
            thresholds=[threshold],
            valid_rows=valid_count,
            center_visible_start=center_visible_start,
            left_edge_visible=(
                [False] * display_top
                + [row >= h - left_max_count for row in range(h)]
            ),
            right_edge_visible=(
                [False] * display_top
                + [row >= h - right_max_count for row in range(h)]
            ),
            scene_name="crossroad" if cross_active else "normal",
            cross_repaired_left=repaired_left,
            cross_repaired_right=repaired_right,
            cross_repaired_center=repaired_center,
            cross_active=cross_active,
            longest_white_left_col=left_max_col,
            longest_white_right_col=right_max_col,
            cross_turn_points=turn_points,
        )
