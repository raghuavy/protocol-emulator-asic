# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
import bisect

import click
from reader import click_odb


@click.command()
@click_odb
def main(reader):
    import odb
    block, tech = reader.block, reader.db.getTech()
    grid = block.getGCellGrid()
    xs, ys = grid.getGridX(), grid.getGridY()

    def cells(lines, lo, hi):
        """How many rows or columns of the grid a box covers. The last one is wider than the others, because the die
        is not a multiple of a cell, so the size alone does not tell."""
        return bisect.bisect_left(lines, hi) - bisect.bisect_right(lines, lo) + 1

    across = {}
    for inst in block.getInsts():
        if not inst.getMaster().isBlock():
            continue
        m = inst.getBBox()                      # the grid cells that lie completely inside the macro
        x1, x2 = xs[bisect.bisect_left(xs, m.xMin())], xs[bisect.bisect_right(xs, m.xMax()) - 1]
        y1, y2 = ys[bisect.bisect_left(ys, m.yMin())], ys[bisect.bisect_right(ys, m.yMax()) - 1]
        for net in block.getNets():
            for g in net.getGuides():
                box = g.getBox()
                if min(box.xMax(), x2) > max(box.xMin(), x1) and min(box.yMax(), y2) > max(box.yMin(), y1):
                    across.setdefault(inst.getName(), set()).add(net.getName())
    for macro, nets in across.items():
        print("[ERROR] %d nets run across %s, where no layer is free: %s" % (len(nets), macro, " ".join(sorted(nets)[:20])))
    if across:
        raise SystemExit(1)

    top = max(g.getLayer().getRoutingLevel() for n in block.getNets() for g in n.getGuides())
    added = nets = 0
    for net in block.getNets():
        more = set()
        for g in net.getGuides():
            layer, box = g.getLayer(), g.getBox()
            level = layer.getRoutingLevel()
            if layer.getDirection() == "VERTICAL":
                cut = cells(xs, box.xMin(), box.xMax()) > 1
            else:
                cut = cells(ys, box.yMin(), box.yMax()) > 1
            if cut:
                more.add((level + 1 if level < top else level - 1, box.xMin(), box.yMin(), box.xMax(), box.yMax()))
        for level, x1, y1, x2, y2 in sorted(more):
            layer = tech.findRoutingLayer(level)
            odb.dbGuide_create(net, layer, layer, odb.Rect(x1, y1, x2, y2), False)
        added += len(more)
        nets += bool(more)
    print("[INFO] no net runs across a macro; %d guides in %d nets run across their layer: joined on the next layer" % (added, nets))


if __name__ == "__main__":
    main()
