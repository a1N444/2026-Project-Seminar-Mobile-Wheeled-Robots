import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from PIL import Image


def read_map():
    maps = Path(get_package_share_directory("nav_practice")) / "maps"
    info = yaml.safe_load((maps / "digits.yaml").read_text())
    image = np.array(Image.open(maps / info["image"]).convert("L"))
    x, y, _ = info["origin"]
    height, width = np.array(image.shape) * info["resolution"]
    return image, (x, x + width, y, y + height)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    image, bounds = read_map()
    fig, axes = plt.subplots(2, 3, figsize=(13, 9), layout="constrained")
    arrivals = []
    for number, ax in enumerate(axes.flat[:5], start=1):
        run = folder / f"run_{number}"
        result = json.loads((run / "result.json").read_text())
        arrivals.append(result["arrival_s"])
        track = np.genfromtxt(run / "track.csv", delimiter=",", names=True)
        goals = np.array(result["goals"])
        x, y = track["x_m"], track["y_m"]
        ax.imshow(image, cmap="gray", extent=bounds, interpolation="nearest")
        ax.set_xticks(range(-3, 4))
        ax.set_yticks(range(-3, 4))
        ax.plot(x, y, color="#087e82", linewidth=2.3, label="Траектория GT")
        ax.plot(
            np.r_[x[0], goals[:, 0]],
            np.r_[y[0], goals[:, 1]],
            "--",
            color="#be5225",
            linewidth=1.5,
            label="Заданный маршрут",
        )
        ax.scatter(
            goals[:, 0], goals[:, 1], s=40, color="#be5225", zorder=3, label="Цели"
        )
        ax.scatter(
            x[0], y[0], marker="*", s=120, color="#284d9e", zorder=4, label="Старт"
        )
        for index, (gx, gy, _) in enumerate(goals, start=1):
            offset = (
                10 if gx > 1.3 else -10 if gx < -1.3 else 0,
                11 if gy > 0.5 else -11 if gy < -0.5 else -5,
            )
            ax.annotate(
                str(index),
                (gx, gy),
                xytext=offset,
                textcoords="offset points",
                ha="center",
                va="center",
                fontweight="bold",
            )
        ax.set_aspect("equal")
        ax.set_xlabel("X, м")
        ax.set_ylabel("Y, м")
        ax.set_title(f"Проезд {number} · {result['duration_s']:.2f} с")

    legend = axes[1, 2]
    legend.axis("off")
    legend.legend(
        *axes[0, 0].get_legend_handles_labels(),
        loc="center left",
        fontsize=13,
        frameon=False,
        labelspacing=1.3,
    )
    fig.savefig(folder / "trajectories.png", dpi=170)
    plt.close(fig)
    for index, times in enumerate(zip(*arrivals), start=1):
        mean = "—" if None in times else f"{np.mean(times):.2f}"
        print(f"{index}: {mean} с")
