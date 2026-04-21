import math
import re

CONE_URI = "file:///home/ws/meshes/construction_cone.dae"
CONE_SCALE = "4 4 4"
CONE_Z = 0.01

# --- Slalom parameters ---
NUM_SLALOM_CONES = 6       # number of cones to weave through (between wp1 and wp2)
SLALOM_SPACING = 2.5       # distance between each slalom cone along the path
SLALOM_OFFSET = 1.5        # how far left/right each cone alternates from the centre line

# --- Waypoint parameters ---
# These are the main orange marker cones the robot must visit in order.
# Spaced well apart so there's room to navigate between them.
WAYPOINTS = [
    (0.0,  4.0),   # Waypoint 1 — straight ahead from spawn
    (4.0,  4.0),   # Waypoint 2 — to the right (slalom runs between wp1 and wp2)
    (4.0, -1.0),   # Waypoint 3
    (0.0, -1.0),   # Waypoint 4 — forms a rough loop back toward start
]

def cone_sdf(name, x, y):
    return f"""
        <model name="{name}">
            <static>true</static>
            <pose>{x:.2f} {y:.2f} {CONE_Z} 0 0 0</pose>
            <link name="link">
                <visual name="visual">
                    <geometry>
                        <mesh>
                            <uri>{CONE_URI}</uri>
                            <scale>{CONE_SCALE}</scale>
                        </mesh>
                    </geometry>
                    <material>
                        <ambient>1 0.3 0 1</ambient>
                        <diffuse>1 0.3 0 1</diffuse>
                        <specular>0.1 0.1 0.1 1</specular>
                        <emissive>0 0 0 1</emissive>
                    </material>
                </visual>
                <collision name="collision">
                    <geometry>
                        <cylinder>
                            <radius>0.15</radius>
                            <length>0.5</length>
                        </cylinder>
                    </geometry>
                </collision>
            </link>
        </model>"""

def generate_slalom(wp1, wp2, num_cones, spacing, offset):
    """
    Place cones in a slalom pattern along the straight line between wp1 and wp2.
    Cones alternate left and right of the centre line.
    The first and last cone are the waypoint markers themselves, so slalom
    cones are placed in between, starting one 'spacing' step in from wp1.
    """
    x1, y1 = wp1
    x2, y2 = wp2

    # Unit vector along the path
    dx = x2 - x1
    dy = y2 - y1
    length = math.sqrt(dx**2 + dy**2)
    ux = dx / length
    uy = dy / length

    # Perpendicular unit vector (left side)
    px = -uy
    py = ux

    positions = []
    for i in range(num_cones):
        # Step along the path, starting one spacing in from wp1
        t = (i + 1) * spacing
        cx = x1 + ux * t
        cy = y1 + uy * t

        # Alternate left and right
        side = 1 if i % 2 == 0 else -1
        cx += px * offset * side
        cy += py * offset * side

        positions.append((cx, cy))

    return positions


SDF_PATH = "/home/ws/worlds/basic_urdf.sdf"

with open(SDF_PATH, "r") as f:
    world = f.read()

# Remove any previously generated cones
world = re.sub(r'\s*<model name="gen_cone_\d+".*?</model>', '', world, flags=re.DOTALL)
world = re.sub(r'\s*<model name="waypoint_cone_\d+".*?</model>', '', world, flags=re.DOTALL)
world = re.sub(r'\s*<model name="slalom_cone_\d+".*?</model>', '', world, flags=re.DOTALL)

all_sdf = []

# 1. Place waypoint marker cones
for i, (x, y) in enumerate(WAYPOINTS):
    all_sdf.append(cone_sdf(f"waypoint_cone_{i}", x, y))
    print(f"Waypoint {i+1}: ({x:.1f}, {y:.1f})")

# 2. Place slalom cones between waypoint 1 and waypoint 2
slalom_positions = generate_slalom(
    WAYPOINTS[0], WAYPOINTS[1],
    num_cones=NUM_SLALOM_CONES,
    spacing=SLALOM_SPACING,
    offset=SLALOM_OFFSET
)
for i, (x, y) in enumerate(slalom_positions):
    all_sdf.append(cone_sdf(f"slalom_cone_{i}", x, y))
    print(f"Slalom cone {i+1}: ({x:.1f}, {y:.1f})")

cones = "\n".join(all_sdf)
world = world.replace("    </world>", f"{cones}\n    </world>")

with open(SDF_PATH, "w") as f:
    f.write(world)

print(f"\nDone — placed {len(WAYPOINTS)} waypoint cones and {len(slalom_positions)} slalom cones")
print(f"Waypoint order: {' → '.join(f'WP{i+1}' for i in range(len(WAYPOINTS)))} → Start")