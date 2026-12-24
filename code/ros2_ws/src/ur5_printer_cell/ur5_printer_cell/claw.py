"""Parallel-jaw tool and plate tabs for scripted Gazebo playback."""
from .scene import add_box

# Offsets in the walkthrough's downward-tool convention. Jaw pads fit around
# the same 35 mm width on the grip tab and the sample part blocks.
OPEN = 0.035
CLOSED = 0.0215
TAB_SIZE = (0.034, 0.035, 0.010)
TAB_OFFSET = (-0.145, 0., 0.0055)
TOOL_BOXES = {
    'claw_collar': ((0., 0., -0.006), (0.046, 0.046, 0.012), (0.54, 0.57, 0.60, 1)),
    'claw_palm': ((0., 0., -0.025), (0.062, 0.085, 0.027), (0.14, 0.17, 0.19, 1)),
    'claw_left_finger': ((-0.013, 1., -0.055), (0.030, 0.008, 0.034), (0.62, 0.65, 0.67, 1)),
    'claw_right_finger': ((-0.013, -1., -0.055), (0.030, 0.008, 0.034), (0.62, 0.65, 0.67, 1)),
    'claw_left_pad': ((-0.017, 1., -0.069), (0.030, 0.008, 0.017), (0.08, 0.64, 0.64, 1)),
    'claw_right_pad': ((-0.017, -1., -0.069), (0.030, 0.008, 0.017), (0.08, 0.64, 0.64, 1)),
}


def model_poses(tool, jaw, plates):
    poses = {
        name: (tool[0]+x, tool[1]+y*jaw, tool[2]+z, 0., 0., 0., 1.)
        for name, ((x, y, z), _, _) in TOOL_BOXES.items()
    }
    for plate, centre in plates.items():
        poses[f'claw_tab_{plate}'] = (*[a+b for a, b in zip(centre, TAB_OFFSET)], 0., 0., 0., 1.)
    return poses


def add_to_world(world):
    proxy = world.find("model[@name='gripper_proxy']")
    if proxy is not None:
        world.remove(proxy)
    for name, (_, size, colour) in TOOL_BOXES.items():
        add_box(world, name, (0, 0, -5), size, colour, collision=False)
    for plate in 'AB':
        add_box(world, f'claw_tab_{plate}', (0, 0, -5), TAB_SIZE,
                (0.48, 0.52, 0.56, 1), collision=False)
