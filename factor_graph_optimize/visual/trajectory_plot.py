"""把优化前后的轨迹和收敛曲线画出来。

用法（在 factor_graph_optimize/visual 下）:
    python3 trajectory_plot.py
输出:
    preview.png          README 顶部预览图（2d + 3d 前后对比）
    trajectory_2d.png    2d 轨迹 + 位姿位移
    trajectory_3d.png    3d 轨迹 + xy 投影
    error_curves.png     两个数据集的收敛曲线
"""
import os
import re

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

LOG_DIR = os.path.join(os.path.dirname(__file__), "..", "log")
OUT_DIR = os.path.dirname(__file__)

# 统一图片参数: 控制体积, README 加载更快。
SAVE_KWARGS = {"dpi": 100, "pil_kwargs": {"optimize": True, "compress_level": 9}}


def load_poses(file_name):
    """读 dump 出来的位姿文件: 2d 是 (i x y yaw), 3d 是 (i px py pz rx ry rz)。"""
    data = []
    with open(file_name, "r") as f:
        for line in f:
            parts = line.split()
            if parts:
                data.append([float(v) for v in parts])
    return data


def load_error_curve(file_name):
    """从优化日志里抽 (迭代序号, 误差)，第 0 轮之前的初始误差记作 -1。"""
    iterations, errors = [], []
    pattern = re.compile(r"Iteration (\d+): error ([0-9.eE+-]+)")
    initial = re.compile(r"Initial error: ([0-9.eE+-]+)")
    with open(file_name, "r") as f:
        for line in f:
            match = pattern.search(line)
            if match:
                iterations.append(int(match.group(1)))
                errors.append(float(match.group(2)))
                continue
            match = initial.search(line)
            if match and not errors:
                iterations.append(-1)
                errors.append(float(match.group(1)))
    return iterations, errors


def plot_2d():
    original = load_poses(os.path.join(LOG_DIR, "original.txt"))
    optimized = load_poses(os.path.join(LOG_DIR, "optimized.txt"))

    fig, axes = plt.subplots(1, 2, figsize=(13, 5))
    ax = axes[0]
    ax.plot([p[1] for p in original], [p[2] for p in original], "--", color="tab:gray",
            lw=1.0, label="before optimization")
    ax.plot([p[1] for p in optimized], [p[2] for p in optimized], "-", color="tab:red",
            lw=1.0, label="after optimization")
    ax.plot([optimized[0][1]], [optimized[0][2]], "o", color="tab:blue", ms=8,
            label="fixed pose 0")
    ax.set_title("killian.g2o (2d pose graph)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.axis("equal")
    ax.grid(alpha=0.3)
    ax.legend()

    # 每个位姿被挪动了多远: 说明误差主要被哪些位姿吸收。
    ax = axes[1]
    shift = [((o[1] - p[1]) ** 2 + (o[2] - p[2]) ** 2) ** 0.5
             for p, o in zip(original, optimized)]
    ax.plot([p[0] for p in original], shift, "-", color="tab:blue", lw=0.8)
    ax.set_title("pose shift per pose (mean %.2f m, max %.2f m)"
                 % (sum(shift) / len(shift), max(shift)))
    ax.set_xlabel("pose index")
    ax.set_ylabel("|dx| [m]")
    ax.grid(alpha=0.3)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "trajectory_2d.png")
    fig.savefig(path, **SAVE_KWARGS)
    plt.close(fig)
    return path


def plot_3d():
    original = load_poses(os.path.join(LOG_DIR, "original3d.txt"))
    optimized = load_poses(os.path.join(LOG_DIR, "optimized3d.txt"))
    # 5000 个位姿画满会撑大图片, 隔点绘制肉眼看不出差别。
    step = 2

    fig = plt.figure(figsize=(12, 4.5))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    for poses, color, lw, alpha, label in ((original, "tab:gray", 0.6, 0.6, "before optimization"),
                                           (optimized, "tab:red", 0.8, 1.0, "after optimization")):
        sampled = poses[::step]
        ax.plot([p[1] for p in sampled], [p[2] for p in sampled], [p[3] for p in sampled],
                "-", color=color, lw=lw, alpha=alpha, label=label)
    ax.set_title("torus3d_guess.g2o (3d pose graph)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.set_box_aspect((1.0, 1.0, 0.35))
    ax.legend(loc="upper left", fontsize=8)

    ax = fig.add_subplot(1, 2, 2)
    for poses, color, lw, alpha, label in ((original, "tab:gray", 0.6, 0.6, "before optimization"),
                                           (optimized, "tab:red", 0.8, 1.0, "after optimization")):
        sampled = poses[::step]
        ax.plot([p[1] for p in sampled], [p[2] for p in sampled], "-", color=color, lw=lw,
                alpha=alpha, label=label)
    ax.set_title("3d trajectory (xy projection)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.axis("equal")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "trajectory_3d.png")
    fig.savefig(path, **SAVE_KWARGS)
    plt.close(fig)
    return path


def plot_errors():
    fig, ax = plt.subplots(figsize=(7, 5))
    for name, log_file, color in (("2d (killian)", "optimize_2d.log", "tab:blue"),
                                  ("3d (torus3d)", "optimize_3d.log", "tab:red")):
        iterations, errors = load_error_curve(os.path.join(LOG_DIR, log_file))
        if not errors:
            continue
        ax.semilogy(iterations, errors, "-o", color=color, ms=4, label=name)
        ax.annotate("%s: %.3g" % (name, errors[-1]), (iterations[-1], errors[-1]),
                    textcoords="offset points", xytext=(6, 6), fontsize=8, color=color)
    ax.set_title("convergence (weighted residual, GaussNewton + backtracking)")
    ax.set_xlabel("iteration")
    ax.set_ylabel("0.5 * ||e||^2")
    ax.grid(alpha=0.3, which="both")
    ax.legend()
    fig.tight_layout()
    path = os.path.join(OUT_DIR, "error_curves.png")
    fig.savefig(path, **SAVE_KWARGS)
    plt.close(fig)
    return path


def plot_preview():
    """README 顶部的预览图: 2d 轨迹 + 3d 环面, 前后对比。"""
    original_2d = load_poses(os.path.join(LOG_DIR, "original.txt"))
    optimized_2d = load_poses(os.path.join(LOG_DIR, "optimized.txt"))
    original_3d = load_poses(os.path.join(LOG_DIR, "original3d.txt"))
    optimized_3d = load_poses(os.path.join(LOG_DIR, "optimized3d.txt"))

    fig = plt.figure(figsize=(12, 4.6))

    ax = fig.add_subplot(1, 2, 1)
    ax.plot([p[1] for p in original_2d], [p[2] for p in original_2d], "--", color="tab:gray",
            lw=0.9, label="before")
    ax.plot([p[1] for p in optimized_2d], [p[2] for p in optimized_2d], "-", color="tab:red",
            lw=0.9, label="after")
    ax.set_title("2d pose graph: killian.g2o")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.axis("equal")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)

    ax = fig.add_subplot(1, 2, 2, projection="3d")
    ax.plot([p[1] for p in original_3d], [p[2] for p in original_3d], [p[3] for p in original_3d],
            "-", color="tab:gray", lw=0.5, alpha=0.55, label="before")
    ax.plot([p[1] for p in optimized_3d], [p[2] for p in optimized_3d],
            [p[3] for p in optimized_3d], "-", color="tab:red", lw=0.7, label="after")
    ax.set_title("3d pose graph: torus3d_guess.g2o")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.set_box_aspect((1.0, 1.0, 0.35))
    ax.legend(loc="upper left", fontsize=8)

    fig.tight_layout()
    path = os.path.join(OUT_DIR, "preview.png")
    fig.savefig(path, **SAVE_KWARGS)
    plt.close(fig)
    return path


def main():
    for path in (plot_preview(), plot_2d(), plot_3d(), plot_errors()):
        print("wrote", path)


if __name__ == "__main__":
    main()
