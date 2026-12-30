from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np
from matplotlib.path import Path as Polygon
import yaml


MODEL = Path(
    "/opt/ros/humble/share/turtlebot3_gazebo"
    "/models/turtlebot3_world"
)

OUTPUT = Path("src/my_cool_project/maps")

RESOLUTION = 0.01
SCAN_HEIGHT = 0.182

NS = {
    "c": "http://www.collada.org/2005/11/COLLADASchema"
}


def load_mesh_vertices(uri):
    filename = MODEL / "meshes" / Path(uri).name
    root = ET.parse(filename).getroot()

    unit = float(
        root.find("c:asset/c:unit", NS).get("meter")
    )

    position = root.find(
        './/c:vertices/c:input[@semantic="POSITION"]',
        NS
    )

    source_id = position.get("source")[1:]

    source = root.find(
        f'.//c:source[@id="{source_id}"]',
        NS
    )

    vertices = np.fromstring(
        source.find("c:float_array", NS).text,
        sep=" "
    ).reshape(-1, 3)

    return vertices * unit


def transform_xy(points, pose):
    x, y, z, roll, pitch, yaw = pose

    if abs(roll) > 1e-8 or abs(pitch) > 1e-8:
        raise ValueError("Non-horizontal mesh pose unsupported")

    c = math.cos(yaw)
    s = math.sin(yaw)

    rotation = np.array([
        [c, -s],
        [s, c]
    ])

    return points @ rotation.T + np.array([x, y])


def order_polygon(points):
    center = points.mean(axis=0)

    angles = np.arctan2(
        points[:, 1] - center[1],
        points[:, 0] - center[0]
    )

    return points[np.argsort(angles)]


def inside_polygon(points, samples):
    polygon = order_polygon(points)
    polygon = np.vstack([polygon, polygon[0]])

    return Polygon(polygon).contains_points(samples)


root = ET.parse(MODEL / "model.sdf").getroot()

cylinders = []
obstacles = []

inner_wall = None
outer_wall = None

for collision in root.findall(".//collision"):

    pose = np.fromstring(
        collision.findtext("pose", "0 0 0 0 0 0"),
        sep=" "
    )

    geometry = collision.find("geometry")
    cylinder = geometry.find("cylinder")
    mesh = geometry.find("mesh")

    if cylinder is not None:

        radius = float(cylinder.findtext("radius"))
        length = float(cylinder.findtext("length"))

        if abs(SCAN_HEIGHT - pose[2]) <= length / 2:
            cylinders.append(
                (pose[0], pose[1], radius)
            )

    elif mesh is not None:

        vertices = load_mesh_vertices(
            mesh.findtext("uri")
        )

        scale = np.fromstring(
            mesh.findtext("scale", "1 1 1"),
            sep=" "
        )

        vertices *= scale

        z_min = vertices[:, 2].min() + pose[2]
        z_max = vertices[:, 2].max() + pose[2]

        if not z_min <= SCAN_HEIGHT <= z_max:
            continue

        xy = np.unique(
            np.round(vertices[:, :2], 5),
            axis=0
        )

        if Path(mesh.findtext("uri")).name == "wall.dae":

            # The installed wall mesh has an inner
            # and outer hexagonal boundary.
            distances = np.linalg.norm(xy, axis=1)
            order = np.argsort(distances)

            if len(xy) != 12:
                raise ValueError(
                    "Unexpected wall mesh geometry"
                )

            inner_wall = transform_xy(
                xy[order[:6]], pose
            )

            outer_wall = transform_xy(
                xy[order[6:]], pose
            )

        else:
            obstacles.append(transform_xy(xy, pose))


if inner_wall is None or outer_wall is None:
    raise RuntimeError("Wall geometry not found")

# Establish grid bounds in Gazebo world coordinates.
minimum = np.floor(
    (outer_wall.min(axis=0) - 0.1) / RESOLUTION
) * RESOLUTION

maximum = np.ceil(
    (outer_wall.max(axis=0) + 0.1) / RESOLUTION
) * RESOLUTION

width, height = np.rint(
    (maximum - minimum) / RESOLUTION
).astype(int)

xs = minimum[0] + (
    np.arange(width) + 0.5
) * RESOLUTION

ys = minimum[1] + (
    np.arange(height) + 0.5
) * RESOLUTION

X, Y = np.meshgrid(xs, ys)

samples = np.column_stack(
    [X.ravel(), Y.ravel()]
)

# 205 = unknown, 254 = free, 0 = occupied.
grid = np.full(
    (height, width), 205, dtype=np.uint8
)

inside = inside_polygon(
    inner_wall, samples
).reshape(height, width)

outside = inside_polygon(
    outer_wall, samples
).reshape(height, width)

grid[inside] = 254
grid[outside & ~inside] = 0

# Rasterize cylindrical collision geometry.
for x, y, radius in cylinders:

    occupied = (
        (X - x)**2 + (Y - y)**2 <= radius**2
    )

    grid[occupied] = 0

# Rasterize remaining mesh collision geometry.
for obstacle in obstacles:

    occupied = inside_polygon(
        obstacle, samples
    ).reshape(height, width)

    grid[occupied] = 0

OUTPUT.mkdir(parents=True, exist_ok=True)

image_path = OUTPUT / "my_map_1cm_world.pgm"
yaml_path = OUTPUT / "my_map_1cm_world.yaml"

# PGM images start at the upper-left corner.
with image_path.open("wb") as file:
    file.write(f"P5\n{width} {height}\n255\n".encode())
    file.write(grid[::-1].tobytes())

config = {
    "image": image_path.name,
    "mode": "trinary",
    "resolution": RESOLUTION,
    "origin": [
        float(minimum[0]),
        float(minimum[1]),
        0.0
    ],
    "negate": 0,
    "occupied_thresh": 0.65,
    "free_thresh": 0.25
}

yaml_path.write_text(
    yaml.safe_dump(config, sort_keys=False)
)

print("World-aligned map created:", yaml_path)
print("Dimensions:", width, "x", height)
print("Resolution:", RESOLUTION, "m")
print("Detected cylinders:", len(cylinders))
print("Occupied cells:", np.count_nonzero(grid == 0))
