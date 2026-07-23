# generated from rosidl_generator_py/resource/_idl.py.em
# with input from msgs:msg/JointState.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_JointState(type):
    """Metaclass of message 'JointState'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('msgs')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'msgs.msg.JointState')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__joint_state
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__joint_state
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__joint_state
            cls._TYPE_SUPPORT = module.type_support_msg__msg__joint_state
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__joint_state

            from msgs.msg import ArmJoints
            if ArmJoints.__class__._TYPE_SUPPORT is None:
                ArmJoints.__class__.__import_type_support__()

            from msgs.msg import BodyJoints
            if BodyJoints.__class__._TYPE_SUPPORT is None:
                BodyJoints.__class__.__import_type_support__()

            from msgs.msg import HandJoints
            if HandJoints.__class__._TYPE_SUPPORT is None:
                HandJoints.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class JointState(metaclass=Metaclass_JointState):
    """Message class 'JointState'."""

    __slots__ = [
        '_body',
        '_left_arm',
        '_right_arm',
        '_left_hand',
        '_right_hand',
    ]

    _fields_and_field_types = {
        'body': 'msgs/BodyJoints',
        'left_arm': 'msgs/ArmJoints',
        'right_arm': 'msgs/ArmJoints',
        'left_hand': 'msgs/HandJoints',
        'right_hand': 'msgs/HandJoints',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['msgs', 'msg'], 'BodyJoints'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['msgs', 'msg'], 'ArmJoints'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['msgs', 'msg'], 'ArmJoints'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['msgs', 'msg'], 'HandJoints'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['msgs', 'msg'], 'HandJoints'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from msgs.msg import BodyJoints
        self.body = kwargs.get('body', BodyJoints())
        from msgs.msg import ArmJoints
        self.left_arm = kwargs.get('left_arm', ArmJoints())
        from msgs.msg import ArmJoints
        self.right_arm = kwargs.get('right_arm', ArmJoints())
        from msgs.msg import HandJoints
        self.left_hand = kwargs.get('left_hand', HandJoints())
        from msgs.msg import HandJoints
        self.right_hand = kwargs.get('right_hand', HandJoints())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.body != other.body:
            return False
        if self.left_arm != other.left_arm:
            return False
        if self.right_arm != other.right_arm:
            return False
        if self.left_hand != other.left_hand:
            return False
        if self.right_hand != other.right_hand:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def body(self):
        """Message field 'body'."""
        return self._body

    @body.setter
    def body(self, value):
        if __debug__:
            from msgs.msg import BodyJoints
            assert \
                isinstance(value, BodyJoints), \
                "The 'body' field must be a sub message of type 'BodyJoints'"
        self._body = value

    @builtins.property
    def left_arm(self):
        """Message field 'left_arm'."""
        return self._left_arm

    @left_arm.setter
    def left_arm(self, value):
        if __debug__:
            from msgs.msg import ArmJoints
            assert \
                isinstance(value, ArmJoints), \
                "The 'left_arm' field must be a sub message of type 'ArmJoints'"
        self._left_arm = value

    @builtins.property
    def right_arm(self):
        """Message field 'right_arm'."""
        return self._right_arm

    @right_arm.setter
    def right_arm(self, value):
        if __debug__:
            from msgs.msg import ArmJoints
            assert \
                isinstance(value, ArmJoints), \
                "The 'right_arm' field must be a sub message of type 'ArmJoints'"
        self._right_arm = value

    @builtins.property
    def left_hand(self):
        """Message field 'left_hand'."""
        return self._left_hand

    @left_hand.setter
    def left_hand(self, value):
        if __debug__:
            from msgs.msg import HandJoints
            assert \
                isinstance(value, HandJoints), \
                "The 'left_hand' field must be a sub message of type 'HandJoints'"
        self._left_hand = value

    @builtins.property
    def right_hand(self):
        """Message field 'right_hand'."""
        return self._right_hand

    @right_hand.setter
    def right_hand(self, value):
        if __debug__:
            from msgs.msg import HandJoints
            assert \
                isinstance(value, HandJoints), \
                "The 'right_hand' field must be a sub message of type 'HandJoints'"
        self._right_hand = value
