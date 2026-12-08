# -*- coding: utf-8 -*-
"""
解鸟瞰标定矩阵 change_un_Mat（鸟瞰 cm -> 相机像素）。只用 Python 标准库。

用法:
    python solve_homography.py points.txt

points.txt 每行一个点对，空格或逗号分隔，# 之后是注释:
    X_cm  Y_cm  u_px  v_px

    X 向右为正, Y 朝车(近处)为正, 单位厘米;
    u 向右为正, v 向下为正, 单位像素(整帧 188x120)。

结果同时打印到屏幕并写入 points.txt 同目录的 homography_result.txt。
"""
import math
import sys
from pathlib import Path

if hasattr(sys.stdout, "reconfigure"):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

LINES = []


def emit(text=""):
    LINES.append(text)


def read_text_any(path):
    """记事本存的文件可能是 UTF-8(带 BOM) 也可能是 GBK, 按顺序试。"""
    data = Path(path).read_bytes()
    for encoding in ("utf-8-sig", "gbk", "utf-16"):
        try:
            return data.decode(encoding)
        except UnicodeDecodeError:
            continue
    return data.decode("utf-8", errors="replace")


def load_points(path):
    points = []
    for lineno, raw in enumerate(read_text_any(path).splitlines(), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        values = [float(v) for v in line.replace(",", " ").split()]
        if len(values) != 4:
            raise ValueError("第 %d 行需要 4 个数 (X Y u v), 实际 %d 个" % (lineno, len(values)))
        points.append(values)
    return points


def qr_least_squares(rows, rhs):
    """Householder QR 最小二乘, 返回解向量与最小主元绝对值。"""
    a = [row[:] for row in rows]
    b = rhs[:]
    m = len(a)
    n = len(a[0])
    pivots = []
    for k in range(n):
        norm = math.sqrt(sum(a[i][k] * a[i][k] for i in range(k, m)))
        if norm < 1e-12:
            raise ValueError("方程组奇异, 点对可能共线或写错")
        alpha = -norm if a[k][k] >= 0.0 else norm
        v = [0.0] * m
        for i in range(k, m):
            v[i] = a[i][k]
        v[k] -= alpha
        vnorm2 = sum(v[i] * v[i] for i in range(k, m))
        if vnorm2 > 1e-24:
            for j in range(k, n):
                dot = sum(v[i] * a[i][j] for i in range(k, m))
                factor = 2.0 * dot / vnorm2
                for i in range(k, m):
                    a[i][j] -= factor * v[i]
            dotb = sum(v[i] * b[i] for i in range(k, m))
            factorb = 2.0 * dotb / vnorm2
            for i in range(k, m):
                b[i] -= factorb * v[i]
        pivots.append(abs(a[k][k]))

    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        s = b[i] - sum(a[i][j] * x[j] for j in range(i + 1, n))
        x[i] = s / a[i][i]
    return x, min(pivots)


def solve(points):
    """固定 h[2][2] = 1, 最小二乘解其余 8 个元素。"""
    rows = []
    rhs = []
    for X, Y, u, v in points:
        rows.append([X, Y, 1.0, 0.0, 0.0, 0.0, -u * X, -u * Y])
        rhs.append(u)
        rows.append([0.0, 0.0, 0.0, X, Y, 1.0, -v * X, -v * Y])
        rhs.append(v)
    h, min_pivot = qr_least_squares(rows, rhs)
    matrix = [[h[0], h[1], h[2]],
              [h[3], h[4], h[5]],
              [h[6], h[7], 1.0]]
    return matrix, min_pivot


def project(matrix, X, Y):
    den = matrix[2][0] * X + matrix[2][1] * Y + matrix[2][2]
    u = (matrix[0][0] * X + matrix[0][1] * Y + matrix[0][2]) / den
    v = (matrix[1][0] * X + matrix[1][1] * Y + matrix[1][2]) / den
    return u, v


def invert(matrix):
    a, b, c = matrix[0]
    d, e, f = matrix[1]
    g, h, i = matrix[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-18:
        raise ValueError("矩阵不可逆, 点对可能写反或共线")
    return [[(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
            [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
            [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]]


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        print("points.txt 模板:\n")
        print("# X_cm  Y_cm   u_px   v_px")
        print("-22.5  -20.0    40.0    95.0")
        print(" 22.5  -20.0   150.0    95.0")
        return 1

    points_path = Path(sys.argv[1])
    points = load_points(points_path)
    if len(points) < 4:
        print("至少需要 4 个点对, 当前 %d 个" % len(points))
        return 1

    # 退化检查: 单应要唯一确定, 标定点的 X、Y 都必须有 >= 2 个不同取值
    xs = sorted({round(p[0], 6) for p in points})
    ys = sorted({round(p[1], 6) for p in points})
    if len(xs) < 2 or len(ys) < 2:
        print("点对退化: X 有 %d 个不同取值, Y 有 %d 个不同取值" % (len(xs), len(ys)))
        if len(xs) < 2:
            print("  所有点的 X 都一样 (=%g): 你只取到了同一条边线(或者全是同一个 X)。" % xs[0])
            print("  单应必须靠'左右两条边线'共同约束横向尺度, 补另一侧的点再来。")
        else:
            print("  所有点的 Y 都一样 (=%g): 你只取到了同一条横线(同一距离处)。" % ys[0])
            print("  至少要在 2 个不同距离上各取左右两点。")
        return 1

    matrix, min_pivot = solve(points)

    emit("=== 粘贴到 image.c ===")
    emit("static const double change_un_Mat[3][3] = {")
    for row in matrix:
        emit("    {%10.6f, %10.6f, %10.6f}," % (row[0], row[1], row[2]))
    emit("};")
    emit()

    emit("=== 重投影误差 (像素) ===")
    errors = []
    for X, Y, u, v in points:
        pu, pv = project(matrix, X, Y)
        err = math.hypot(pu - u, pv - v)
        errors.append(err)
        emit("  (%7.1f, %7.1f) -> 实测(%6.1f, %6.1f) 投影(%6.1f, %6.1f)  误差 %.2f"
             % (X, Y, u, v, pu, pv, err))
    mean_err = sum(errors) / len(errors)
    emit("  平均 %.2f  最大 %.2f" % (mean_err, max(errors)))
    if mean_err > 3.0:
        emit("  误差偏大: 检查点对是否写反、左右/符号是否填错、是否有读错的点")
    elif mean_err > 2.0:
        emit("  误差尚可, 建议补几个远处的点再解一次")
    else:
        emit("  误差合格")
    emit()

    emit("=== 地面覆盖自检 (由矩阵反算, 拿卷尺核对) ===")
    emit("  说明: Y 的原点是'镜头正下方的地面点', 有负号是正常的(负 = 在车前方),")
    emit("        用你量胶带的同一个零点去看 Y, 才能和卷尺对上。")
    inverse = invert(matrix)

    # 地平线: 逆矩阵第 3 行的分母在 u=94 处为 0 的行
    i20, i21, i22 = inverse[2][0], inverse[2][1], inverse[2][2]
    horizon = None
    if abs(i21) > 1e-12:
        horizon = -(i20 * 94.0 + i22) / i21
    if horizon is not None:
        emit("\n  地平线/消失行 (u=94 处) v ≈ %.1f  (整帧 v 范围 0..119)" % horizon)
        if horizon > -2.0:
            emit("    地平线几乎贴着图像顶边, 顶上几行对应无穷远, 别把胶带贴到那几行去")

    emit("\n  行号 v  地面 Y(cm)   该行地面宽度(cm)   纵向 cm/px  横向 cm/px  比值=D/h")
    emit("  说明: 比值天然随行号变大(近处<1, 远处>1, 等于该行斜距/相机高度), 不要拿它当错误判据;")
    emit("        纵向 cm/px 才是读点精度指标: 同一个像素误差, 远处被放大成好几厘米。")

    rows = [119, 110, 100, 90, 80, 70, 60, 50, 40, 30, 20, 10, 0]
    samples = []
    for v in rows:
        if horizon is not None and v <= horizon + 1.0:
            emit("  %6d  —— 地平线以上, 无意义" % v)
            continue
        X, Y = project(inverse, 94.0, v)
        xl = project(inverse, 0.0, v)[0]
        xr = project(inverse, 187.0, v)[0]
        width = abs(xr - xl)
        y_up = project(inverse, 94.0, v - 0.5)[1]
        y_dn = project(inverse, 94.0, v + 0.5)[1]
        dy = abs(y_dn - y_up)                                    # cm / 行
        x_r = project(inverse, 94.5, v)[0]
        x_l = project(inverse, 93.5, v)[0]
        dx = abs(x_r - x_l)                                      # cm / 列
        ratio = dy / dx if dx > 1e-9 else float("nan")
        emit("  %6d  %10.1f  %17.1f  %11.3f  %11.3f  %5.2f"
             % (v, Y, width, dy, dx, ratio))

    # 考核行: 只取落在"你实际贴了点的行范围"内的 3 行, 避免向标定范围外外推
    def stats(v_int):
        v = float(v_int)
        Y = project(inverse, 94.0, v)[1]
        xl = project(inverse, 0.0, v)[0]
        xr = project(inverse, 187.0, v)[0]
        width = abs(xr - xl)
        dy = abs(project(inverse, 94.0, v + 0.5)[1] - project(inverse, 94.0, v - 0.5)[1])
        dx = abs(project(inverse, 94.5, v)[0] - project(inverse, 93.5, v)[0])
        return (v_int, dy / dx if dx > 1e-9 else float("nan"), xl, xr, width, Y)

    vs = [p[3] for p in points]
    v_lo = int(math.floor(max(min(vs), 0.0)))
    v_hi = int(math.ceil(min(max(vs), 119.0)))
    if v_hi <= v_lo:
        v_hi = v_lo + 1
    pick = sorted({v_hi, (v_lo + v_hi) // 2, v_lo}, reverse=True)
    samples = [stats(v) for v in pick
               if not (horizon is not None and v <= horizon + 1.0)]

    # [1] 留一法: 去掉一个点重解, 再用它预测这个点的地面位置
    loo = []
    if len(points) >= 5:
        for i in range(len(points)):
            sub = points[:i] + points[i + 1:]
            try:
                hs, _ = solve(sub)
            except ValueError:
                loo = []
                break
            bx, by = project(invert(hs), points[i][2], points[i][3])
            loo.append((points[i][1], math.hypot(points[i][0] - bx, points[i][1] - by)))

    emit("\n  [1] 定位精度 (留一法: 拿掉一个点重解, 再让它预测这个点 -- 不是重投影误差)")
    if not loo:
        emit("      点数太少, 跳过 (至少 5 个点对)")
    else:
        for yy, ee in loo:
            emit("        Y = %8.1f cm   误差 %6.2f cm" % (yy, ee))
        mid = sorted(y for y, _ in loo)[len(loo) // 2]
        near = [e for y, e in loo if y >= mid]
        far_max = max((e for y, e in loo if y <= mid), default=0.0)
        near_s = sorted(near)
        near_med = near_s[len(near_s) // 2]
        near_max = near_s[-1]
        emit("        近半场: 中位 %.2f cm / 最大 %.2f cm;   远半场最大 %.2f cm"
             % (near_med, near_max, far_max))
        emit("        判据看中位; 单点最大只作参考 (那一点可能恰好读歪了)")
        if near_med < 5.0:
            emit("      ✓ 合格 (<5cm): 5 条胶带 + 读点仔细时就是这个水平")
        elif near_med < 15.0:
            emit("      ⚠ 勉强: 多半是胶带太少/太稀; 加密一条近处胶带或重读误差最大的点")
        else:
            emit("      ✗ 不合格: 点太少或读数太糊, 回去把近处胶带加密、重点重读")
        if near_max > 3.0 * max(near_med, 1.0):
            emit("      注意: 最大 %.1f cm 远大于中位, 先重读误差最大的那个点" % near_max)
        emit("      远点误差天然更大 (1px 在 1.4m 处约等于 7cm), 不是标定错了")

    # 体检指标: 针孔+平地模型下 H22/(-H21) 恒等于 h*tan(theta), 与焦距无关;
    # 但它由远行决定, 对读点误差极敏感, 只当参考, 不要单独拿它判死
    htan = matrix[2][2] / (-matrix[2][1]) if abs(matrix[2][1]) > 1e-12 else float("nan")
    emit("\n  [参考] 相机几何: h*tan(theta) = H22/(-H21) = %.2f cm   (h=离地高, theta=下俯角)" % htan)
    emit("         真车大致在 1~8cm; 明显偏离说明尺度或单位有问题,")
    emit("         但这个值对读点误差非常敏感, 不能单靠它下定论; 量了 h 可以反算 theta:")
    if abs(htan) > 1e-9:
        for hh in (15.0, 20.0, 25.0, 30.0):
            emit("           h = %4.1fcm -> theta = %5.1f deg" % (hh, math.degrees(math.atan(htan / hh))))
    emit("\n  [2] 宽度递增: 行号越小(越远)地面宽度越大, 近窄远宽")
    widths = [s[4] for s in samples]
    if len(widths) >= 2 and widths[0] > widths[-1]:
        emit("      ✗ 底行比顶行还宽, 点对方向多半写反了 (填成了 图像->鸟瞰)")
    else:
        emit("      ✓ 合格")

    emit("\n  [3] 左右对称: 底行地面中心相对镜头光轴的偏移 (X_left + X_right) / 2")
    if samples:
        _, _, xl, xr, width, Y = samples[0]
        emit("      底行 X 范围 %.1f .. %.1f cm, 偏移 %.1f cm (占半宽的 %.0f%%)"
             % (xl, xr, (xl + xr) / 2.0, abs(xl + xr) / max(width, 1e-9) * 100.0))
        if abs(xl + xr) > 0.15 * width:
            emit("      偏移偏大: 车没对准赛道中线, 或左右两个点填反了, 或 X 的零点")
            emit("      不是镜头正下方 (车偏了不影响矩阵正确性, 但 x=0 不在中线)")
        emit("      底行地面纵深 Y = %.1f cm (从镜头正下方地面点算起, 负数=前方)" % Y)

    if min_pivot < 1e-8:
        emit("\n  最小主元过小, 方程组接近奇异, 检查点对是否共线")

    result_path = points_path.parent / "homography_result.txt"
    result_path.write_text("\n".join(LINES) + "\n", encoding="utf-8")
    print("\n".join(LINES))
    print("\n结果已写入 %s" % result_path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
