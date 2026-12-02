"""Nano ROS endpoints for WebSocket control and automation using the V4 fleet transport."""
from h7_robot_bringup.h7_bridge_adapter import H7BridgeAdapter
from h7_robot_bringup.runner import run
from rcl_interfaces.msg import ParameterDescriptor
from .follow import FollowBridge
from .bridge import Surface, FleetLink
from .selection import MODEL_NAMES, Underwater


class FleetBridge(H7BridgeAdapter):
    action_type = FollowBridge
    boat_type = Surface
    link_type = FleetLink

    def under_type(self):
        selected = self.declare_parameter('under_model', 'auto', ParameterDescriptor(read_only=True)).value
        if selected not in MODEL_NAMES:
            raise ValueError(f'unknown under_model {selected!r}; select one of {tuple(MODEL_NAMES)}')
        return Underwater(selected)


def main(args=None):
    run(FleetBridge, args)
