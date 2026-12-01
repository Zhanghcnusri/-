"""Mirrored course for the 1v1 checkpoint trial, in calibrated field metres."""

from field_route import containing_bounds, within

MID_X = 2.19
SPEED = .20
PATH_MARGIN = .12
CHECKPOINTS = ((.68, .80), (1.30, 1.56), (.68, 2.28), (1.30, 2.92))
LANES = {13: ((.22, .22), (1.78, 3.50)),
         17: ((2.60, .22), (4.16, 3.50))}
PEER_BODY = {13: 17, 17: 13}

# The same four stations are used as attack zones in the 1v1 duel.  Keeping
# the zones indexed like the existing checkpoints lets the car-side route
# validator stay unchanged while the match layer assigns attack and defense
# roles.
DUEL_ZONE_NAMES = ('下侧通道', '下侧掩体', '上侧通道', '上侧掩体')


def duel_zones(body):
    """Return the calibrated station coordinates for one vehicle's lane."""
    return checkpoints(body)


def checkpoints(body):
    if body not in LANES:
        raise ValueError('没有该车辆的 JES 赛道')
    if body == 13:
        return CHECKPOINTS
    return tuple((round(2*MID_X-x, 2), y) for x, y in CHECKPOINTS)


def validate_positions(body, own, peers):
    peer = PEER_BODY[body]
    if not within(LANES[body], own):
        raise ValueError('本车定位点已超出 JES 赛道')
    if set(peers) != {peer} or not within(LANES[peer], peers[peer]):
        raise ValueError('对手定位点无效或已超出其 JES 赛道')


def planning_bounds(body, start):
    low, high = LANES[body]
    inset = (tuple(value+PATH_MARGIN for value in low), tuple(value-PATH_MARGIN for value in high))
    # A stopped vehicle near the edge can return inward without planning any
    # point closer to that edge than its current position.
    return containing_bounds(inset, (start,))
