"""
mycar_algorithm.py

最长白列搜线法 —— 与 MCU 逻辑一致（无十字补线）。
  - 全局 Otsu 二值化 + 3x3 均值滤波
  - 最长白列确定赛道底部范围
  - 逐行用「白→黑跳变」找左右边界
  - 中线 = (左 + 右) / 2
  - 底部 near_rows 行平均偏差
"""

from __future__ import annotations

from algorithm_interface import AlgorithmParams, LineFitResult
from image_io import GrayImage


class MyCarLineFitAlgorithm:
    """纯软件实现版，与 MCU 简化算法逻辑对齐。"""

    name = "MyCar算法"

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

    # ─── 主处理入口 ───────────────────────────────────────────
    def process(self, gray: GrayImage, params: AlgorithmParams) -> LineFitResult:
        h = len(gray)
        w = len(gray[0]) if h else 0

        # 1. 均值滤波
        filtered = self._mean_filter(gray, h, w)

        # 2. Otsu 阈值
        threshold = self._otsu_threshold(filtered, h, w)

        # 3. 左右寻线
        (left_edge, right_edge, center_line, left_ok, right_ok,
         valid_count, left_max_col, right_max_col,
         left_max_count, right_max_count) = \
            self._scan_edges(filtered, h, w, threshold)

        # 4. 丢线判断
        line_valid = valid_count >= h // 4

        # 5. 偏差计算（底部 near_rows 行）
        near_rows = params.near_rows if hasattr(params, 'near_rows') else 40
        near_start = h - near_rows
        if near_start < 0:
            near_start = 0
        if line_valid and near_start < h:
            avg_center = sum(center_line[near_start:]) // (h - near_start)
            deviation = w // 2 - avg_center
        else:
            deviation = 0

        return LineFitResult(
            width=w,
            height=h,
            left_edge=left_edge,
            right_edge=right_edge,
            center_line=center_line,
            deviation=deviation,
            line_valid=line_valid,
            thresholds=[threshold],
            valid_rows=valid_count,
            center_visible_start=max(h - left_max_count, h - right_max_count),
            left_edge_visible=[row >= h - left_max_count for row in range(h)],
            right_edge_visible=[row >= h - right_max_count for row in range(h)],
            scene_name="normal",
        )
