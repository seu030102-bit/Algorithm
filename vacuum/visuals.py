"""실험 데이터를 읽어 경로와 성능을 그림으로 보여 준다. 측정 시간 밖에서 호출한다."""

from pathlib import Path
from .planners import ALGORITHMS, LABELS


def plotting():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    available = {f.name for f in font_manager.fontManager.ttflist}
    for name in ("Malgun Gothic", "Noto Sans CJK KR", "NanumGothic", "DejaVu Sans"):
        if name in available:
            plt.rcParams["font.family"] = name
            break
    plt.rcParams.update({"axes.unicode_minus": False, "figure.facecolor": "#f7f8fa",
                         "axes.facecolor": "#ffffff", "font.size": 10,
                         "axes.spines.top": False, "axes.spines.right": False})
    return plt


def plot_routes(world, results, path: Path):
    plt = plotting()
    from matplotlib.patches import Circle, Patch
    from matplotlib.colors import to_rgba
    fig, axes = plt.subplots(2, 2, figsize=(13, 10), layout="constrained")
    s = world.robot.resolution
    for ax, result in zip(axes.flat, results):
        pixels = [[to_rgba("#273545" if ch == "#" else "#f1ebe3") for ch in row]
                  for row in world.grid.rows]
        for r, c in world.target:
            pixels[r][c] = to_rgba("#dceee8")
        if result["cells"]:
            cmap = plt.get_cmap("Pastel2")
            for i, cell in enumerate(result["cells"]):
                for r, c in cell:
                    pixels[r][c] = cmap(i % 8)
        ax.imshow(pixels, origin="upper", extent=(-.5 * s, (world.grid.width - .5) * s,
                                                   (world.grid.height - .5) * s, -.5 * s))
        colors = {"primary": "#306fc4", "repair": "#bc6c23", "return": "#6b7280"}
        points, phases = result["path"], result["phases"]
        # 단계별로 연속된 선분을 묶어 그리면 단계 경계가 끊어지지 않는다.
        for phase, color in colors.items():
            xs, ys = [], []
            for a, b, p in zip(points, points[1:], phases[1:]):
                if p == phase:
                    xs += [a[1] * s, b[1] * s, float("nan")]
                    ys += [a[0] * s, b[0] * s, float("nan")]
            ax.plot(xs, ys, color=color, linewidth=.9, alpha=.85)
        start = world.grid.start
        ax.add_patch(Circle((start[1] * s, start[0] * s), world.robot.radius,
                            facecolor="#ffffff", edgecolor="#12243c", linewidth=1.7, zorder=5))
        ax.text(start[1] * s, start[0] * s, "D", ha="center", va="center", fontsize=8, zorder=6)
        m = result["metrics"]
        ax.set_title(f"{LABELS[result['algorithm']]}\n{m['distance_m']:.1f}m  /  회전 {m['quarter_turns']}단위  /  예상 {m['estimated_seconds']:.1f}초",
                     loc="left", fontsize=11, pad=10)
        ax.set_xlabel("가로 위치 (m)")
        ax.set_ylabel("세로 위치 (m)")
        ax.set_aspect("equal")
    fig.suptitle(f"{world.grid.name} · 같은 몸체, 청소 폭, 최종 도크 복귀 조건", fontsize=15)
    fig.legend(handles=[Patch(color="#306fc4", label="주 청소"),
                        Patch(color="#bc6c23", label="보충 청소"),
                        Patch(color="#6b7280", label="도크 복귀"),
                        Patch(color="#f1ebe3", label="청소 불가 바닥")],
               loc="outside lower center", ncol=4, frameon=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=160)
    plt.close(fig)


def plot_summary(summary, path: Path):
    plt = plotting()
    main = [r for r in summary if r["experiment"] == "main" and r["map"].endswith("_0")]
    names = list(dict.fromkeys(r["map"] for r in main))
    titles = {"rectangle_0": "직사각형", "l_shape_0": "ㄱ자", "furnished_0": "가구", "multi_room_0": "여러 방"}
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.4), layout="constrained")
    colors = ["#7c8799", "#5688c5", "#378a78", "#9467ad"]
    for ax, key, title in zip(axes, ("distance_m", "quarter_turns", "estimated_seconds"),
                              ("이동 거리 (m)", "90도 회전 단위 수", "예상 작업 시간 (초)")):
        for i, algorithm in enumerate(ALGORITHMS):
            values = [next(r[key] for r in main if r["map"] == name and r["algorithm"] == algorithm) for name in names]
            ax.bar([j + (i - 1.5) * .19 for j in range(len(names))], values,
                   width=.18, color=colors[i], label=LABELS[algorithm])
        ax.set_xticks(range(len(names)), [titles.get(n, n) for n in names])
        ax.set_title(title, loc="left", pad=14)
        ax.grid(axis="y", alpha=.15)
        ax.set_axisbelow(True)
    fig.suptitle("기본 4개 지도 비교 · 보충 청소와 최종 도크 복귀 포함", fontsize=15)
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="outside lower center", ncol=4, frameon=False)
    fig.savefig(path, dpi=160)
    plt.close(fig)
