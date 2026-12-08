"""Generate an SVG from recorded headless ROS odometry (not a planned path)."""
import argparse
import csv
from pathlib import Path

from experiments.compare import CASES
from san_de9_autonom.world import ROBOT_RADIUS, WORLDS


def plot(source, output):
    panels = [('single', 'Single obstacle'), ('slalom', 'Slalom')]
    colors = {'contour': '#2563a6', 'sector': '#ca6321'}
    width, height = 900, 600
    svg = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="900" height="600" fill="white"/>',
        '<g font-family="sans-serif" fill="#222" font-size="13">',
        '<text x="35" y="28" font-size="19" font-weight="bold">Recorded ROS 2 odometry: obstacle avoidance</text>',
        '<text x="35" y="48">Same environment and target; metres, top-down view</text>',
    ]
    for panel_index, (world, label) in enumerate(panels):
        traces = {}
        for algorithm in colors:
            with (source/f'{world}_{algorithm}.csv').open() as stream:
                traces[algorithm] = [
                    (float(row['x_m']), float(row['y_m']))
                    for row in csv.DictReader(stream)
                ]
        gx, gy = dict(CASES)[world]
        # Fixed uniform scale in both axes; derive bounds from real data.
        xs = [0, gx] + [x for trace in traces.values() for x, _ in trace]
        ys = [0, gy] + [y for trace in traces.values() for _, y in trace]
        for x, y, radius in WORLDS[world]:
            xs.extend([x-radius, x+radius])
            ys.extend([y-radius, y+radius])
        xmin, xmax = min(xs)-0.25, max(xs)+0.25
        ymin, ymax = min(ys)-0.25, max(ys)+0.25
        scale = min(760/(xmax-xmin), 190/(ymax-ymin))
        top = 72+panel_index*244
        x0 = 85+(760-(xmax-xmin)*scale)/2
        y0 = top+25+(190-(ymax-ymin)*scale)/2
        def px(x):
            return x0+(x-xmin)*scale
        def py(y):
            return y0+(ymax-y)*scale
        svg.append(f'<text x="35" y="{top+12}" font-weight="bold">{label}</text>')
        svg.append(f'<rect x="{px(xmin):.2f}" y="{py(ymax):.2f}" width="{(xmax-xmin)*scale:.2f}" height="{(ymax-ymin)*scale:.2f}" fill="#f8fafc" stroke="#cbd5e1"/>')
        # Grid lines at integer metres.
        for x in range(int(xmin)-1, int(xmax)+2):
            if xmin <= x <= xmax:
                svg.append(f'<line x1="{px(x):.2f}" y1="{py(ymax):.2f}" x2="{px(x):.2f}" y2="{py(ymin):.2f}" stroke="#dce3eb"/>')
                svg.append(f'<text x="{px(x):.2f}" y="{py(ymin)+15:.2f}" font-size="10" text-anchor="middle">{x}</text>')
        for y in range(int(ymin)-1, int(ymax)+2):
            if ymin <= y <= ymax:
                svg.append(f'<line x1="{px(xmin):.2f}" y1="{py(y):.2f}" x2="{px(xmax):.2f}" y2="{py(y):.2f}" stroke="#dce3eb"/>')
                svg.append(f'<text x="{px(xmin)-6:.2f}" y="{py(y)+3:.2f}" font-size="10" text-anchor="end">{y}</text>')
        for x, y, radius in WORLDS[world]:
            svg.append(f'<circle cx="{px(x):.2f}" cy="{py(y):.2f}" r="{(radius+ROBOT_RADIUS)*scale:.2f}" fill="none" stroke="#94a3b8" stroke-dasharray="4 3"/>')
            svg.append(f'<circle cx="{px(x):.2f}" cy="{py(y):.2f}" r="{radius*scale:.2f}" fill="#64748b"/>')
        for algorithm, points in traces.items():
            coords = ' '.join(f'{px(x):.2f},{py(y):.2f}' for x,y in points)
            svg.append(f'<polyline points="{coords}" fill="none" stroke="{colors[algorithm]}" stroke-width="2.4" stroke-linejoin="round"/>')
        svg.append(f'<circle cx="{px(0):.2f}" cy="{py(0):.2f}" r="4" fill="#222"/>')
        svg.append(f'<circle cx="{px(gx):.2f}" cy="{py(gy):.2f}" r="5" fill="#1e8449"/>')
    svg.extend([
        '<line x1="35" y1="578" x2="65" y2="578" stroke="#2563a6" stroke-width="3"/><text x="72" y="582">Contour</text>',
        '<line x1="170" y1="578" x2="200" y2="578" stroke="#ca6321" stroke-width="3"/><text x="207" y="582">Sector</text>',
        '<circle cx="312" cy="578" r="6" fill="#64748b"/><text x="325" y="582">Obstacle</text>',
        '<line x1="420" y1="578" x2="448" y2="578" stroke="#94a3b8" stroke-dasharray="4 3"/><text x="456" y="582">Robot radius margin</text>',
        '<circle cx="636" cy="578" r="4" fill="#222"/><text x="646" y="582">Start</text>',
        '<circle cx="710" cy="578" r="5" fill="#1e8449"/><text x="720" y="582">Goal</text>',
        '</g></svg>',
    ])
    output.write_text('\n'.join(svg)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=Path('data/comparison/ros'))
    parser.add_argument('--output', type=Path, default=Path('img/algorithm-comparison.svg'))
    args = parser.parse_args()
    plot(args.source, args.output)
