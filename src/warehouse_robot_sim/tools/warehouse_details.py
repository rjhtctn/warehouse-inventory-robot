"""Shared carton labelling and enamel number plates."""


def carton(a, x, y, bottom, w, d, h, tone):
    z = bottom + h/2
    a.box(tone, x, y, z, w, d, h)
    a.box('tape', x, y, bottom+h+.001, .045, d, .002)
    for side in (-1, 1):
        front = y+side*(d/2+.001)
        a.box('tape', x, front, bottom+h-.036, .045, .002, .072)
        a.box('paper', x-w*.23, front, z, .104, .002, .069)
        a.box('iron', x-w*.23, front+side*.0015, z, .076, .001, .021)


def bay_number(a, x, y, z, number, side):
    """Small two-digit enamel number plates on rack ends and dock shutters."""
    a.box('navy', x, y, z, .43, .032, .24)
    a.box('yellow', x+side*.171, y+side*.018, z, .032, .006, .20)
    segments = ('abcdef', 'bc', 'abged', 'abgcd', 'fgbc', 'afgcd', 'afgcde')
    for digit, offset in [(0, -.047), (number, .089)]:
        for code, dx, dz in [('a', 0, .078), ('g', 0, 0), ('d', 0, -.078),
                             ('b', .045, .039), ('c', .045, -.039),
                             ('e', -.045, -.039), ('f', -.045, .039)]:
            if code in segments[digit]:
                a.box('paper', x-side*(offset+dx), y+side*.019, z+dz,
                      .087 if dx == 0 else .017, .006, .017 if dx == 0 else .073)
