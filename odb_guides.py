# Copyright (c) 2026 Avyukt Raghuvanshi
# SPDX-License-Identifier: Apache-2.0
import click
from reader import click_odb


@click.command()
@click_odb
def main(reader):
    import odb
    block, tech = reader.block, reader.db.getTech()
    grid = block.getGCellGrid()
    xs, ys = grid.getGridX(), grid.getGridY()
    px, py = xs[2] - xs[1], ys[2] - ys[1]
    top = max(g.getLayer().getRoutingLevel() for n in block.getNets() for g in n.getGuides())
    added = nets = 0
    for net in block.getNets():
        more = set()
        for g in net.getGuides():
            layer, box = g.getLayer(), g.getBox()
            level = layer.getRoutingLevel()
            across = box.xMax() - box.xMin() > px if layer.getDirection() == "VERTICAL" else box.yMax() - box.yMin() > py
            if across:
                more.add((level + 1 if level < top else level - 1, box.xMin(), box.yMin(), box.xMax(), box.yMax()))
        for level, x1, y1, x2, y2 in sorted(more):
            layer = tech.findRoutingLayer(level)
            odb.dbGuide_create(net, layer, layer, odb.Rect(x1, y1, x2, y2), False)
        added += len(more)
        nets += bool(more)
    print("[INFO] %d guides in %d nets run across their layer: joined on the next layer" % (added, nets))


if __name__ == "__main__":
    main()
