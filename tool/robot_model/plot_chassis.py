"""从五组对照的逐拍记录绘制同一时间窗的车速、合力和四轮力矩。"""

import argparse
from pathlib import Path

import matplotlib
import numpy as np
from matplotlib import font_manager

matplotlib.use("Agg")
from matplotlib import pyplot as plt


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trace", type=Path, help="力控组的 npz 文件")
    p.add_argument("--start", type=float, default=0)
    p.add_argument("--end", type=float)
    p.add_argument("--font", type=Path, help="可选的中文字体路径")
    args = p.parse_args()
    if args.font:
        font_manager.fontManager.addfont(args.font)
        plt.rcParams["font.family"] = font_manager.FontProperties(
            fname=args.font
        ).get_name()
    else:
        plt.rcParams["font.sans-serif"] = [
            "Microsoft YaHei",
            "Noto Sans CJK SC",
            "SimHei",
            "DejaVu Sans",
        ]
    plt.rcParams["axes.unicode_minus"] = False
    out = args.trace.parent / "plots"
    out.mkdir(exist_ok=True)
    name = args.trace.stem
    if "-P-" in name:
        p.error("P 组没有整车合力与轮侧修正记录")
    with np.load(args.trace) as data:
        start = round(args.start * 1000)
        end = len(data["velocity"]) if args.end is None else round(args.end * 1000)
        if start < 0 or end > len(data["velocity"]) or end - start < 20:
            p.error("请选择记录内至少 20 ms 的时间窗")
        block = 20
        n = (end - start) // block
        time = (start + np.arange(n) * block + (block - 1) / 2) / 1000

        def draw(key, title, labels, series):
            fig, axes = plt.subplots(len(labels), 1, figsize=(12, 7), sharex=True)
            fig.subplots_adjust(
                left=0.115, right=0.97, top=0.84, bottom=0.11, hspace=0.18
            )
            fig.suptitle(
                f"{title}    |    {name}", y=0.965, fontsize=16, color="#1a3450"
            )
            for i, (ax, label) in enumerate(zip(axes, labels)):
                for field, legend, color, style in series:
                    values = data[field][start : start + n * block, i].reshape(n, block)
                    ax.plot(
                        time,
                        values.mean(axis=1),
                        style,
                        lw=1.45,
                        label=legend,
                        color=color,
                    )
                ax.set_ylabel(label)
                ax.grid(color="#dde5eb", linewidth=0.7)
                ax.spines[["right", "top"]].set_visible(False)
                ax.margins(x=0, y=0.1)
            axes[-1].set_xlabel("仿真时间 (s)    ·    每 20 ms 取均值")
            fig.legend(
                *axes[0].get_legend_handles_labels(),
                loc="upper center",
                bbox_to_anchor=(0.5, 0.923),
                ncol=len(series),
                frameon=False,
            )
            fig.savefig(out / f"{name}-{key}.png", dpi=140)
            plt.close(fig)

        blue, orange, green = "#1466b8", "#cb5016", "#008572"
        draw(
            "velocity",
            "车体系速度",
            ["前向 (m/s)", "左向 (m/s)", "偏航 (rad/s)"],
            [("velocity", "实测", blue, "-"), ("command", "整形目标", orange, "--")],
        )
        draw(
            "wrench",
            "车体系合力与偏航力矩",
            ["前向 (N)", "左向 (N)", "偏航 (N·m)"],
            [
                ("contact", "轮地接触", green, "-"),
                ("allocated", "分配预测", blue, "-"),
                ("request", "外环请求", orange, "--"),
            ],
        )
        draw(
            "torque",
            "四轮驱动力矩",
            [f"{s} (N·m)" for s in ["左前", "左后", "右后", "右前"]],
            [
                ("torque", "最终下发", blue, "-"),
                ("forward", "动力学前馈", orange, "--"),
                ("correction", "轮侧修正", green, "-"),
            ],
        )


if __name__ == "__main__":
    main()
