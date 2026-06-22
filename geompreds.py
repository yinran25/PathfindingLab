"""Robust-predicate compatibility module for the external ``tri`` library.

The upstream project imports ``orient2d`` and ``incircle`` from a top-level
``geompreds`` module. Fast floating-point evaluation is used normally; near a
degeneracy the calculation is repeated with Decimal arithmetic.
"""

from decimal import Decimal, localcontext


def _decimal(value):
    return Decimal(str(value))


def orient2d(pa, pb, pc):
    detleft = (pa[0] - pc[0]) * (pb[1] - pc[1])
    detright = (pa[1] - pc[1]) * (pb[0] - pc[0])
    det = detleft - detright
    scale = abs(detleft) + abs(detright) + 1.0
    if abs(det) > 1e-13 * scale:
        return det
    with localcontext() as context:
        context.prec = 50
        ax, ay = _decimal(pa[0]), _decimal(pa[1])
        bx, by = _decimal(pb[0]), _decimal(pb[1])
        cx, cy = _decimal(pc[0]), _decimal(pc[1])
        return float((ax - cx) * (by - cy) - (ay - cy) * (bx - cx))


def incircle(pa, pb, pc, pd):
    adx, ady = pa[0] - pd[0], pa[1] - pd[1]
    bdx, bdy = pb[0] - pd[0], pb[1] - pd[1]
    cdx, cdy = pc[0] - pd[0], pc[1] - pd[1]
    det = (
        (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy)
        + (bdx * bdx + bdy * bdy) * (cdx * ady - adx * cdy)
        + (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady)
    )
    scale = (
        abs(adx) + abs(ady) + abs(bdx) + abs(bdy) + abs(cdx) + abs(cdy) + 1.0
    ) ** 4
    if abs(det) > 1e-13 * scale:
        return det
    with localcontext() as context:
        context.prec = 60
        adx, ady = _decimal(pa[0]) - _decimal(pd[0]), _decimal(pa[1]) - _decimal(pd[1])
        bdx, bdy = _decimal(pb[0]) - _decimal(pd[0]), _decimal(pb[1]) - _decimal(pd[1])
        cdx, cdy = _decimal(pc[0]) - _decimal(pd[0]), _decimal(pc[1]) - _decimal(pd[1])
        result = (
            (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy)
            + (bdx * bdx + bdy * bdy) * (cdx * ady - adx * cdy)
            + (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady)
        )
        return float(result)
