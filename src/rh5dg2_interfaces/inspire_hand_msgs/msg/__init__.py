"""Map legacy message names to the RH5DG2 SDK generated message classes.

These are aliases, not new ROS message definitions. Consequently, rclpy still
uses the native ``rh5dg2_interfaces/msg/*1`` type support and communicates
directly with the C++ SDK driver.
"""

from rh5dg2_interfaces.msg import GetAngleAct1 as GetAngleAct
from rh5dg2_interfaces.msg import GetCurrentAct1 as GetCurrentAct
from rh5dg2_interfaces.msg import GetForceAct1 as GetForceAct
from rh5dg2_interfaces.msg import SetAngle1 as SetAngle
from rh5dg2_interfaces.msg import SetCurrent1 as SetCurrent
from rh5dg2_interfaces.msg import SetForce1 as SetForce
from rh5dg2_interfaces.msg import SetSpeed1 as SetSpeed
from rh5dg2_interfaces.msg import TouchData1 as TouchData


# The legacy xrocs callback reads ``plam_data``. Keep the typo as a read-only
# compatibility property while retaining ``palm_data`` as the ROS wire field.
if not hasattr(TouchData, "plam_data"):
    TouchData.plam_data = property(lambda self: self.palm_data)


__all__ = [
    "GetAngleAct",
    "GetCurrentAct",
    "GetForceAct",
    "SetAngle",
    "SetCurrent",
    "SetForce",
    "SetSpeed",
    "TouchData",
]

