from pathlib import Path
import argparse
import cv2
import xml.etree.ElementTree as ET

parser = argparse.ArgumentParser()
parser.add_argument(
    "--scenario",
    choices=["normal", "misplaced"],
    default="normal"
)
args = parser.parse_args()

root = Path(__file__).resolve().parents[1]
world = root / "src/amr_basics/worlds/warehouse.sdf"

parser_xml = ET.XMLParser(
    target=ET.TreeBuilder(insert_comments=True)
)
tree = ET.parse(world, parser=parser_xml)

dictionary = cv2.aruco.getPredefinedDictionary(
    cv2.aruco.DICT_4X4_50
)

assignments = {
    "rack_a": 1,
    "rack_b": 2,
    "rack_c": 3,
    "rack_d": 4
}

if args.scenario == "misplaced":
    assignments["rack_a"] = 3
    assignments["rack_c"] = 1

def add_visual(link, name, pose, size, white):
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = pose
    ET.SubElement(visual, "cast_shadows").text = "false"

    geometry = ET.SubElement(visual, "geometry")
    box = ET.SubElement(geometry, "box")
    ET.SubElement(box, "size").text = size

    material = ET.SubElement(visual, "material")
    color = "1 1 1 1" if white else "0 0 0 1"

    ET.SubElement(material, "ambient").text = color
    ET.SubElement(material, "diffuse").text = color
    ET.SubElement(material, "emissive").text = color
    ET.SubElement(material, "specular").text = "0 0 0 1"

models = tree.getroot().findall(".//world/model")

for rack_name, marker_id in assignments.items():
    rack = next(m for m in models if m.get("name") == rack_name)
    cargo = rack.find("link[@name='cargo_0_1']")

    if cargo is None:
        raise RuntimeError(f"Cargo not found: {rack_name}")

    for visual in list(cargo.findall("visual")):
        if visual.get("name", "").startswith("inventory_marker_"):
            cargo.remove(visual)

    rack_y = float(rack.findtext("pose").split()[1])
    face = -1 if rack_y > 0 else 1

    depth = float(
        cargo.findtext("visual/geometry/box/size").split()[1]
    )

    marker = cv2.aruco.drawMarker(
        dictionary, marker_id, 60
    )

    cell = 0.04
    back_y = face * (depth / 2 + 0.002)
    front_y = face * (depth / 2 + 0.0045)

    add_visual(
        cargo,
        "inventory_marker_background",
        f"0 {back_y} 0 0 0 0",
        "0.32 0.002 0.32",
        True
    )

    for row in range(6):
        for col in range(6):
            if marker[row * 10 + 5, col * 10 + 5] == 0:
                x = -face * (col - 2.5) * cell
                z = (2.5 - row) * cell

                add_visual(
                    cargo,
                    f"inventory_marker_{row}_{col}",
                    f"{x} {front_y} {z} 0 0 0",
                    "0.0401 0.002 0.0401",
                    False
                )

    print(f"{rack_name}: marker ID {marker_id} installed")

ET.indent(tree, space="  ")
tree.write(world, encoding="utf-8", xml_declaration=True)

print("Scenario:", args.scenario)
print("Warehouse inventory markers created successfully.")
