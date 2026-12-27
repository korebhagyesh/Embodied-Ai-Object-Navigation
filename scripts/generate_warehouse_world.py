from pathlib import Path
import xml.etree.ElementTree as ET


def element(parent, tag, value=None, **attributes):
    child = ET.SubElement(parent, tag, attributes)

    if value is not None:
        child.text = str(value)

    return child


def vector(values):
    return ' '.join(str(v) for v in values)


def static_model(world, name, pose):
    model = element(world, 'model', name=name)
    element(model, 'static', 'true')
    element(model, 'pose', vector(pose))

    return model


def add_box(model, name, size, position, color):

    link = element(model, 'link', name=name)

    element(
        link,
        'pose',
        vector((*position, 0, 0, 0))
    )

    # Physical collision geometry
    collision = element(link, 'collision', name='collision')
    geometry = element(collision, 'geometry')
    box = element(geometry, 'box')
    element(box, 'size', vector(size))

    # Visual geometry
    visual = element(link, 'visual', name='visual')
    geometry = element(visual, 'geometry')
    box = element(geometry, 'box')
    element(box, 'size', vector(size))

    material = element(visual, 'material')

    element(material, 'ambient', vector(color))
    element(material, 'diffuse', vector(color))
    element(material, 'specular', '0.05 0.05 0.05 1')


def create_rack(world, name, x, y):

    rack = static_model(
        world,
        name,
        (x, y, 0, 0, 0, 0)
    )

    steel = (0.25, 0.30, 0.35, 1)
    shelf_color = (0.65, 0.65, 0.68, 1)
    cargo_color = (0.65, 0.40, 0.18, 1)

    # Four vertical steel supports
    for i, px in enumerate([-1.55, 1.55]):
        for j, py in enumerate([-0.41, 0.41]):

            add_box(
                rack,
                f'post_{i}_{j}',
                (0.08, 0.08, 1.40),
                (px, py, 0.70),
                steel
            )

    # Three horizontal shelf levels
    for i, z in enumerate([0.08, 0.65, 1.22]):

        add_box(
            rack,
            f'shelf_{i}',
            (3.40, 1.0, 0.10),
            (0, 0, z),
            shelf_color
        )

    # Cargo boxes on the lower and middle shelves
    for level, z in enumerate([0.33, 0.90]):

        for i, px in enumerate([-1.05, 0, 1.05]):

            add_box(
                rack,
                f'cargo_{level}_{i}',
                (0.85, 0.75, 0.40),
                (px, 0, z),
                cargo_color
            )


def main():

    sdf = ET.Element('sdf', version='1.9')
    world = element(sdf, 'world', name='warehouse')

    element(world, 'gravity', '0 0 -9.81')

    # Gazebo simulation systems
    plugins = [
        ('gz-sim-physics-system', 'Physics'),
        ('gz-sim-user-commands-system', 'UserCommands'),
        ('gz-sim-scene-broadcaster-system', 'SceneBroadcaster'),
        ('gz-sim-sensors-system', 'Sensors')
    ]

    for filename, name in plugins:

        plugin = element(
            world,
            'plugin',
            filename=filename,
            name=f'gz::sim::systems::{name}'
        )

        if name == 'Sensors':
            element(plugin, 'render_engine', 'ogre2')

    # Scene lighting
    scene = element(world, 'scene')
    element(scene, 'ambient', '0.6 0.6 0.6 1')
    element(scene, 'background', '0.8 0.8 0.8 1')

    sun = element(
        world,
        'light',
        name='sun',
        type='directional'
    )

    element(sun, 'pose', '0 0 8 0 0 0')
    element(sun, 'cast_shadows', 'true')
    element(sun, 'diffuse', '0.8 0.8 0.8 1')
    element(sun, 'specular', '0.1 0.1 0.1 1')
    element(sun, 'direction', '-0.5 0.1 -0.9')

    # Concrete warehouse floor
    ground = static_model(
        world,
        'ground',
        (0, 0, 0, 0, 0, 0)
    )

    add_box(
        ground,
        'floor',
        (12.4, 10.4, 0.10),
        (0, 0, -0.05),
        (0.60, 0.62, 0.65, 1)
    )

    # Perimeter walls
    walls = [
        ('north_wall', (12.2, 0.15, 2.50), (0, 5, 1.25)),
        ('south_wall', (12.2, 0.15, 2.50), (0, -5, 1.25)),
        ('east_wall', (0.15, 10.0, 2.50), (6, 0, 1.25)),
        ('west_wall', (0.15, 10.0, 2.50), (-6, 0, 1.25))
    ]

    for name, size, position in walls:

        wall = static_model(
            world,
            name,
            (0, 0, 0, 0, 0, 0)
        )

        add_box(
            wall,
            'wall',
            size,
            position,
            (0.85, 0.85, 0.82, 1)
        )

    # Storage racks
    create_rack(world, 'rack_a', -2.75, 2.40)
    create_rack(world, 'rack_b', 2.75, 2.40)
    create_rack(world, 'rack_c', -2.75, -2.40)
    create_rack(world, 'rack_d', 2.75, -2.40)

    # Additional warehouse obstacles
    for i, y in enumerate([-1.0, 1.0]):

        cargo = static_model(
            world,
            f'pallet_cargo_{i}',
            (4.8, y, 0, 0, 0, 0)
        )

        add_box(
            cargo,
            'cargo',
            (0.80, 0.80, 0.65),
            (0, 0, 0.325),
            (0.70, 0.45, 0.20, 1)
        )

    # Save the generated warehouse world
    project_root = Path(__file__).resolve().parents[1]

    output_file = (
        project_root
        / 'src'
        / 'amr_basics'
        / 'worlds'
        / 'warehouse.sdf'
    )

    tree = ET.ElementTree(sdf)
    ET.indent(tree, space='  ')

    tree.write(
        output_file,
        encoding='utf-8',
        xml_declaration=True
    )

    print(f'Warehouse world created: {output_file}')


if __name__ == '__main__':
    main()