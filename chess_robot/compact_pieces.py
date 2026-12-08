"""Staunton-inspired geometry for the Gazebo test board."""

import math
import xml.etree.ElementTree as ET

# Rings are (height, radius, fore-aft offset) in millimeters.
PAWN = (
    (0, 7.5, 0), (2, 7.5, 0), (4, 6.4, 0), (6, 5.0, 0),
    (11, 4.0, 0), (15, 3.7, 0), (17, 5.0, 0), (18, 4.5, 0),
    (19, 5.7, 0), (21, 6.8, 0), (22.5, 6.4, 0), (24, 4.7, 0),
    (25, 2.3, 0),
)
PROFILES = {
    'pawn': PAWN,
    'rook': (
        (0, 8, 0), (2, 8, 0), (5, 6.6, 0), (8, 5.2, 0),
        (18, 4.5, 0), (21, 6.8, 0), (25, 6.8, 0), (28, 6.8, 0),
    ),
    'knight': (
        (0, 8.4, 0), (2, 8.4, 0), (5, 6.8, 0), (8, 5, 0),
        (13, 5.5, -1), (18, 4.8, -2), (20, 3.9, -1),
        (23, 5.3, 0), (26, 4.2, 2.5),
        (29, 2.9, 2), (31, 1.6, 0),
    ),
    'bishop': (
        (0, 8.3, 0), (2, 8.3, 0), (5, 7, 0), (8, 5.4, 0),
        (17, 3.9, 0), (21, 5.6, 0), (23, 4.2, 0), (25, 5.3, 0),
        (28, 5, 0), (31, 3.5, 0), (33, 1.5, 0), (34, 1, 0),
    ),
    'queen': (
        (0, 8.8, 0), (2, 8.8, 0), (5, 7.3, 0), (8, 5.6, 0),
        (20, 4, 0), (24, 5.7, 0), (27, 4.6, 0), (31, 6.2, 0),
        (34, 6.6, 0), (35, 3.0, 0), (36, 2.3, 0), (38, 1.5, 0),
    ),
    'king': (
        (0, 9, 0), (2, 9, 0), (5, 7.5, 0), (8, 5.7, 0),
        (22, 4.2, 0), (27, 6, 0), (30, 4.8, 0), (32, 5.7, 0),
        (34, 3, 0), (37, 2.6, 0), (40, 1.7, 0),
    ),
}

PAWN_HEIGHT_M = PAWN[-1][0] / 1000
PAWN_RADIUS_M = max(radius for _, radius, _ in PAWN) / 1000


def write_mesh(path, kind, *, sides=32):
    """Write a closed triangular mesh with one normal per face."""
    profile = PROFILES[kind]
    vertices = []
    faces = []
    for ring, (z, radius, offset) in enumerate(profile):
        for index in range(sides):
            theta = 2 * math.pi * index / sides
            height = z
            r = radius
            if ring == len(profile) - 1 and kind == 'rook' and index % (sides // 4) < sides // 8:
                height -= 2.5
            if ring == 8 and kind == 'queen':
                height += .5 * math.cos(8 * theta)
            if ring in (9, 10) and kind == 'king':
                r *= .65 + .35 * abs(math.cos(2 * theta))**8
            if kind == 'knight':
                y = .70 * r * math.sin(theta)
            else:
                y = r * math.sin(theta)
            vertices.append(((offset + r*math.cos(theta))/1000, y/1000, height/1000))
    vertices.extend(((0., 0., 0.), (profile[-1][2]/1000, 0., profile[-1][0]/1000)))
    for ring in range(len(profile) - 1):
        for index in range(sides):
            first = ring * sides + index + 1
            following = ring * sides + (index + 1) % sides + 1
            faces.extend(((first, following, following+sides),
                          (first, following+sides, first+sides)))
    last_ring = (len(profile) - 1) * sides
    bottom = len(profile) * sides + 1
    for index in range(sides):
        first, following = index + 1, (index + 1) % sides + 1
        faces.extend(((bottom, following, first),
                      (bottom+1, last_ring+first, last_ring+following)))
    lines = [f'v {x:.8f} {y:.8f} {z:.8f}' for x, y, z in vertices]
    # DART needs a normal for each imported vertex, even for collision meshes.
    for first, second, third in faces:
        a, b, c = (vertices[index - 1] for index in (first, second, third))
        ux, uy, uz = (end - start for start, end in zip(a, b))
        vx, vy, vz = (end - start for start, end in zip(a, c))
        normal = (uy*vz - uz*vy, uz*vx - ux*vz, ux*vy - uy*vx)
        length = math.hypot(*normal)
        lines.append('vn ' + ' '.join(f'{component / length:.8f}' for component in normal))
    for index, face in enumerate(faces, 1):
        lines.append('f ' + ' '.join(f'{vertex}//{index}' for vertex in face))
    path.write_text('\n'.join(lines) + '\n', encoding='ascii')


def apply_mesh(model, visual_path, collision_path, kind):
    body = model.find('link')
    body.find('pose').text = '0 0 0 0 0 0'
    for role, path in (('visual', visual_path), ('collision', collision_path)):
        geometry = body.find(f'{role}/geometry')
        geometry.clear()
        ET.SubElement(ET.SubElement(geometry, 'mesh'), 'uri').text = path.resolve().as_uri()

    # Use a bounding-cylinder inertia approximation. The contact surface is the mesh.
    height = PROFILES[kind][-1][0] / 1000
    radius = max(radius for _, radius, _ in PROFILES[kind]) / 1000
    inertial = body.find('inertial')
    ET.SubElement(inertial, 'pose').text = f'0 0 {height / 2} 0 0 0'
    mass = float(inertial.findtext('mass'))
    inertia = inertial.find('inertia')
    side = mass * (3 * radius**2 + height**2) / 12
    inertia.find('ixx').text = inertia.find('iyy').text = str(side)
    inertia.find('izz').text = str(mass * radius**2 / 2)
