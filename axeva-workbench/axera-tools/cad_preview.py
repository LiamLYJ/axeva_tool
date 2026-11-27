"""Build WebGL visuals from the pinned Axeva CAD. CAD assembly distances are in mm."""
from collections import Counter
from collections.abc import Iterator, Sequence
import hashlib
import json
import math
from pathlib import Path
import struct

from math3d import cross, fit_rotation, norm, rotate


def plate_stl(bounds: Sequence[float], holes: list[tuple[float, float, float]],
              bottom: float, top: float) -> bytes:
    """Tessellate PCB faces and drill walls in vertical strips; dimensions are mm."""
    x0, y0, x1, y1 = bounds
    cuts = {x0, x1}
    for x, y, radius in holes:
        if not (radius > 0 and x0 < x-radius < x+radius < x1 and y0 < y-radius < y+radius < y1):
            raise ValueError('PCB drill outside the board outline')
        cuts.update(x + radius * math.cos(math.pi*i/32) for i in range(33))
    faces = bytearray()

    def quad(a, b, c, d):
        for p, q, r in ((a, b, c), (a, c, d)):
            normal = cross([v-u for u, v in zip(p, q)], [v-u for u, v in zip(p, r)])
            length = norm(normal)
            if length > 1e-10:
                faces.extend(struct.pack('<12fH', *(v/length for v in normal), *p, *q, *r, 0))

    def wall(a, b):
        quad((*a, bottom), (*b, bottom), (*b, top), (*a, top))

    def surface(left, right, low, high):
        a, b = (left, low[0]), (right, low[1])
        c, d = (right, high[1]), (left, high[0])
        quad((*a, top), (*b, top), (*c, top), (*d, top))
        quad((*d, bottom), (*c, bottom), (*b, bottom), (*a, bottom))

    cuts = sorted(cuts)
    holes = sorted(holes, key=lambda hole: hole[1])
    for left, right in zip(cuts, cuts[1:]):
        previous = (y0, y0)
        for x, y, radius in holes:
            if not x-radius < (left+right)/2 < x+radius:
                continue
            dy = [math.sqrt(max(0., radius**2-(v-x)**2)) for v in (left, right)]
            lower, upper = [y-d for d in dy], [y+d for d in dy]
            if any(lo < prev-1e-8 for lo, prev in zip(lower, previous)):
                raise ValueError('Overlapping PCB drills')
            surface(left, right, previous, lower)
            wall((right, lower[1]), (left, lower[0]))
            wall((left, upper[0]), (right, upper[1]))
            previous = upper
        surface(left, right, previous, (y1, y1))
        wall((left, y0), (right, y0))
        wall((right, y1), (left, y1))
    wall((x1, y0), (x1, y1))
    wall((x0, y1), (x0, y0))
    return bytes(80) + struct.pack('<I', len(faces)//50) + faces


def backpack_references(layout: dict) -> Iterator[tuple[str, list[float], bytes]]:
    """Reproduce BuildBackpack's board outlines, plated drills and USB envelopes."""
    if (layout['units'] != 'mm' or layout['board_rotation_deg'] != 0
            or layout['uno_rotation_deg'] != 180 or layout['uno_step_import']):
        raise ValueError('Unsupported backpack CAD layout')
    cx, cy = layout['board_center_pcb_xy']
    dx, dy = layout['board_offset_xy']
    w, h = layout['board_width']/2, layout['board_height']/2
    holes = [(p['pcb_xy'][0]-cx+dx, p['pcb_xy'][1]-cy+dy, p['pcb_hole_diameter']/2)
             for p in layout['board_mount_holes']]
    z = layout['board_support_height']
    top = z + layout['board_thickness_reference_only']
    yield 'AX650N DEMO PCB', [.17, .54, .32], plate_stl((dx-w, dy-h, dx+w, dy+h), holes, z, top)

    ux, uy = layout['uno_board_center_step_xy']
    ox, oy = layout['uno_board_offset_xy']

    def uno_xy(x, y):
        return ux+ox-x, 2*layout['uno_pair_mid_y']-uy+oy+y

    x0, x1 = layout['uno_board_x_range_step']
    y0, y1 = layout['uno_board_y_range_step']
    bounds = (*uno_xy(x1, y0), *uno_xy(x0, y1))
    holes = [(*uno_xy(x, y), 1.5) for x, y in layout['uno_mount_holes_step_xy']]
    z = layout['uno_board_plane_z']
    yield 'Arduino Uno Q PCB', [.16, .42, .66], plate_stl(bounds, holes, z-layout['uno_board_thickness'], z)

    for item in layout['usb_accessory_envelopes']:
        x = item['pcb_xy'][0]-cx+dx
        w = item['width']/2
        bounds = (x-w, dy-cy, x+w, dy-cy+item['length'])
        name = f"{item['name']} {item['footprint']} envelope"
        yield name, [.32, .37, .43], plate_stl(bounds, [], top, top+item['thickness_reference'])


def read_assembly(cad: Path) -> tuple[dict, dict[str, bytes]]:
    """Serve each unique STL once; instances carry their rigid transforms in metres."""
    assembly = json.loads((cad/'fusion/assembly_manifest.json').read_bytes())
    counts = {int(key): qty for key, qty in assembly['print_counts'].items()}
    if assembly['units'] != 'mm' or Counter(i['part_id'] for i in assembly['instances']) != counts:
        raise ValueError('Invalid CAD assembly units or instance quantities')
    assets, meshes, visuals = {}, {}, []
    fingerprint = hashlib.sha256()

    def add(key, name, source, transform, color, scale=.001):
        if key not in meshes:
            data = source.read_bytes() if isinstance(source, Path) else source
            count = int.from_bytes(data[80:84], 'little')
            if not count or len(data) != 84 + 50*count:
                raise ValueError(f'Invalid binary CAD STL: {name}')
            assets[key] = data
            meshes[key] = dict(url='/api/cad-mesh/'+key, scale=[scale]*3)
            fingerprint.update(hashlib.sha256(data).digest())
        axes = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
        columns = list(zip(*(row[:3] for row in transform[:3])))
        quat, _ = fit_rotation(list(zip(axes, columns)))
        for axis, column in zip(axes, columns):
            if any(abs(a-b) > 2e-5 for a, b in zip(rotate(quat, axis), column)):
                raise ValueError(f'Non-rigid CAD transform: {name}')
        pos = [row[3]*.001 for row in transform[:3]]
        visuals.append(dict(mesh=key, pos=pos, quat=quat, color=[*color, 1], body=name))

    for part in assembly['instances']:
        body = part['body']
        if body == 'unplaced':
            continue
        key = f"part_{part['part_id']:02d}"
        if body in ('neck', 'neck_pitch', 'jaw_soft', 'yaw_roll_motion'):
            color = [.94, .66, .40]
        elif body.startswith('ankle'):
            color = [.39, .66, .72]
        elif body == 'trunk_base':
            color = [.79, .82, .78]
        else:
            color = [.70, .77, .84]
        add(key, f"{key}_{part['mesh_match']}_{body}",
            cad/'reference/print_parts/individual'/(key+'.stl'), part['transform'], color)
    battery = next((p for p in assembly['torso_reference'] if p['mesh'] == 'np_f970'), None)
    if battery is None:
        raise ValueError('Missing NP-F970 battery placement in CAD assembly')
    add('np_f970', 'NP-F970 battery', cad/'reference/microduck_torso/np_f970.stl',
        battery['transform'], [.32, .36, .40], scale=1.)
    backpack = cad/'fusion/backpack'
    mount = json.loads((backpack/'validation.json').read_bytes())['mount_transform_mm']
    add('backpack', 'Backpack mounting plate', backpack/'Axeva_Backpack_Box.stl', mount, [.88, .66, .33])
    for i, (name, color, mesh) in enumerate(backpack_references(json.loads((backpack/'layout.json').read_bytes()))):
        add(f'backpack_ref_{i}', name, mesh, mount, color)
    archive = cad/'fusion/Axeva_Printed_Assembly.f3d'
    archive_hash = hashlib.sha256(archive.read_bytes()).hexdigest()
    fingerprint.update(json.dumps([archive_hash, meshes, visuals], allow_nan=False).encode())
    return dict(meshes=meshes, visuals=visuals, cad_source=archive.name,
                cad_archive_sha256=archive_hash, visual_sha256=fingerprint.hexdigest()), assets
