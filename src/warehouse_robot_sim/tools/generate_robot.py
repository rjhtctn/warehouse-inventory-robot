"""Visual-only parts in the existing link frames. All dimensions are metres."""
from math import cos, pi, sin

from warehouse_mesh import Asset, PALETTE, ROOT, save

OUTPUT = ROOT.parent/'warehouse_robot_description'/'meshes'/'industrial'
PALETTE.update({
    'carbon': '0d131a', 'graphite': '242d37', 'gasket': '070b10',
    'satin': '768895', 'alloy': 'b5c2c7', 'ceramic': 'dee4e4',
    'amber': 'ffb609', 'signal': 'ef251a', 'optic': '105477',
    'led': '60ffe1', 'smoke': '11222c',
})


def shell(a, color, x, y, bottom, width, depth, height, cut, bevel=0):
    """Loft octagonal sections with a sloped shoulder around the perimeter."""
    def rim(z, inset):
        u, v = width/2-inset, depth/2-inset
        return [(x+i, y+j, z) for i, j in (
            (-u+cut, -v), (u-cut, -v), (u, -v+cut), (u, v-cut),
            (u-cut, v), (-u+cut, v), (-u, v-cut), (-u, -v+cut))]

    base = rim(bottom, 0)
    a.face(color, base[::-1])
    sections = [(bottom+height-bevel, 0)]
    if bevel:
        sections.append((bottom+height, bevel))
    for z, inset in sections:
        top = rim(z, inset)
        for i in range(8):
            a.face(color, [base[i-1], base[i], top[i], top[i-1]])
        base = top
    a.face(color, base)


def fastener(a, x, y, z):
    a.cylinder('graphite', x, y, z, .0047, .001)
    a.cylinder('alloy', x, y, z+.001, .0028, .001)


def chassis():
    a = Asset('body')
    shell(a, 'graphite', -.04, 0, -.06, .445, .291, .11, .032)
    shell(a, 'gasket', -.04, 0, -.047, .495, .310, .045, .036, .005)
    shell(a, 'graphite', -.04, 0, -.039, .496, .312, .023, .036)
    shell(a, 'amber', -.04, 0, -.001, .464, .305, .014, .031)
    shell(a, 'satin', -.04, 0, .013, .46, .30, .049, .03, .012)
    shell(a, 'carbon', -.085, 0, .062, .292, .244, .007, .023)
    shell(a, 'alloy', -.085, 0, .069, .290, .24, .031, .023, .011)
    # Ball caster socket and axle blocks join the running gear to the shell.
    a.cylinder('graphite', -.20, 0, -.086, .032, .054)
    a.cylinder('satin', -.20, 0, -.114, .035, .009)
    for side in (-1, 1):
        a.box('carbon', 0, side*.136, -.075, .084, .048, .057)
    # Removable equipment lid with inset service hatch and cooling slots.
    shell(a, 'graphite', -.093, 0, .100, .138, .183, .002, .011)
    shell(a, 'satin', -.093, 0, .102, .133, .178, .002, .011)
    for i in range(8):
        a.box('carbon', -.136+i*.012, 0, .1046, .005, .082, .0012, .19)
    for sign in (-1, 1):
        for x in (-.195, .028):
            fastener(a, x, sign*.087, .1004)
        # Fender sits above the tire swept volume (-10 mm at the crown).
        shell(a, 'carbon', 0, sign*.17, -.005, .177, .061, .061, .012, .009)
        shell(a, 'graphite', 0, sign*.171, .05, .16, .055, .018, .009, .006)
        a.box('amber', 0, sign*.201, .032, .102, .002, .008)
        a.box('carbon', -.166, sign*.151, .032, .132, .005, .037)
        for j in range(8):
            a.box('satin', -.212+j*.013, sign*.154, .032, .004, .002, .022, pitch=-.24)
        a.box('graphite', .13, sign*.151, .032, .054, .004, .03)
        a.box('led', .13, sign*.154, .032, .04, .003, .009)
        for x, direction in ((.19, 1), (-.27, -1)):
            a.box('carbon', x+direction*.001, sign*.081, .033, .005, .069, .031)
            a.box('led' if direction > 0 else 'signal', x+direction*.004,
                  sign*.081, .033, .003, .052, .012)
            a.box('amber', x+direction*.018, sign*.085, -.027, .003, .039, .012)
    a.box('carbon', .191, 0, .032, .006, .074, .026)
    for i in range(-3, 4):
        a.box('satin', .195, i*.009, .032, .003, .003, .018)
    a.box('carbon', -.271, 0, .031, .005, .075, .035)
    for y in (-.018, .018):
        a.box('wood', -.274, y, .031, .004, .021, .022)
    # Decorative mushroom stop and status strips have no control connection.
    for z, r, h, color in ((.103, .022, .006, 'carbon'), (.108, .021, .005, 'amber'),
                           (.115, .011, .010, 'graphite'), (.124, .017, .010, 'signal')):
        a.cylinder(color, -.194, 0, z, r, h)
    shell(a, 'graphite', .137, 0, .062, .097, .114, .039, .014, .009)
    a.cylinder('graphite', .04, 0, .082, .046, .042)
    a.cylinder('carbon', .04, 0, .103, .048, .014)
    a.cylinder('graphite', .04, 0, .132, .034, .05)
    a.cylinder('satin', .04, 0, .159, .037, .014)
    return a


def lidar():
    a = Asset('lidar_shell')
    # Keep every surface at beam height inside the 0.10 m near clip.
    for z, r, h, color in ((-.014, .04, .010, 'carbon'), (-.007, .039, .004, 'amber'),
                           (0, .032, .010, 'smoke'), (.008, .04, .006, 'carbon'),
                           (.014, .038, .006, 'graphite'), (.017, .029, .002, 'satin'),
                           (.018, .025, .002, 'graphite')):
        a.cylinder(color, 0, 0, z, r, h)
    a.box('led', 0, 0, .0192, .021, .004, .0005)
    return a


def camera():
    a = Asset('camera_shell')
    shell(a, 'carbon', -.004, 0, -.02, .032, .084, .042, .006, .003)
    a.box('smoke', .012, 0, 0, .002, .068, .032)
    for y in (-.025, .025):
        a.box('alloy', .014, y, 0, .003, .008, .008)
    for x, r, color in ((.014, .015, 'satin'), (.016, .013, 'gasket'),
                         (.018, .010, 'optic'), (.019, .006, 'carbon')):
        ring = [(r*cos(i*pi/8), r*sin(i*pi/8)) for i in range(16)]
        a.face(color, [(x, y, z) for y, z in ring])
        for i in range(16):
            a.face(color, [(x-.003, *ring[i-1]), (x-.003, *ring[i]),
                           (x, *ring[i]), (x, *ring[i-1])])
    a.box('paper', .0193, -.003, .004, .0004, .003, .002)
    return a


def wheel():
    a = Asset('wheel_trim')
    for z, r, h, color in ((0, .057, .002, 'carbon'), (.001, .049, .002, 'satin'),
                           (.002, .044, .002, 'graphite'), (.003, .021, .003, 'amber'),
                           (.005, .016, .002, 'carbon')):
        a.cylinder(color, 0, 0, z, r, h)
    for i in range(6):
        angle = pi*i/3
        fastener(a, .032*cos(angle), .032*sin(angle), .0034)
    return a


if __name__ == '__main__':
    OUTPUT.mkdir(parents=True, exist_ok=True)
    for part in (chassis(), lidar(), camera(), wheel()):
        save(part.mesh(), OUTPUT/(part.name+'.dae'))

