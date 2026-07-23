# generated from rosidl_generator_py/resource/_idl.py.em
# with input from msgs:msg/ArmJoints.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_ArmJoints(type):
    """Metaclass of message 'ArmJoints'."""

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
                'msgs.msg.ArmJoints')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__arm_joints
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__arm_joints
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__arm_joints
            cls._TYPE_SUPPORT = module.type_support_msg__msg__arm_joints
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__arm_joints

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class ArmJoints(metaclass=Metaclass_ArmJoints):
    """Message class 'ArmJoints'."""

    __slots__ = [
        '_shoulder_pitch',
        '_shoulder_roll',
        '_shoulder_yaw',
        '_elbow_pitch',
        '_elbow_yaw',
        '_wrist_pitch',
        '_wrist_roll',
    ]

    _fields_and_field_types = {
        'shoulder_pitch': 'float',
        'shoulder_roll': 'float',
        'shoulder_yaw': 'float',
        'elbow_pitch': 'float',
        'elbow_yaw': 'float',
        'wrist_pitch': 'float',
        'wrist_roll': 'float',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        self.shoulder_pitch = kwargs.get('shoulder_pitch', float())
        self.shoulder_roll = kwargs.get('shoulder_roll', float())
        self.shoulder_yaw = kwargs.get('shoulder_yaw', float())
        self.elbow_pitch = kwargs.get('elbow_pitch', float())
        self.elbow_yaw = kwargs.get('elbow_yaw', float())
        self.wrist_pitch = kwargs.get('wrist_pitch', float())
        self.wrist_roll = kwargs.get('wrist_roll', float())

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
        if self.shoulder_pitch != other.shoulder_pitch:
            return False
        if self.shoulder_roll != other.shoulder_roll:
            return False
        if self.shoulder_yaw != other.shoulder_yaw:
            return False
        if self.elbow_pitch != other.elbow_pitch:
            return False
        if self.elbow_yaw != other.elbow_yaw:
            return False
        if self.wrist_pitch != other.wrist_pitch:
            return False
        if self.wrist_roll != other.wrist_roll:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def shoulder_pitch(self):
        """Message field 'shoulder_pitch'."""
        return self._shoulder_pitch

    @shoulder_pitch.setter
    def shoulder_pitch(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'shoulder_pitch' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'shoulder_pitch' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._shoulder_pitch = value

    @builtins.property
    def shoulder_roll(self):
        """Message field 'shoulder_roll'."""
        return self._shoulder_roll

    @shoulder_roll.setter
    def shoulder_roll(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'shoulder_roll' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'shoulder_roll' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._shoulder_roll = value

    @builtins.property
    def shoulder_yaw(self):
        """Message field 'shoulder_yaw'."""
        return self._shoulder_yaw

    @shoulder_yaw.setter
    def shoulder_yaw(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'shoulder_yaw' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'shoulder_yaw' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._shoulder_yaw = value

    @builtins.property
    def elbow_pitch(self):
        """Message field 'elbow_pitch'."""
        return self._elbow_pitch

    @elbow_pitch.setter
    def elbow_pitch(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'elbow_pitch' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'elbow_pitch' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._elbow_pitch = value

    @builtins.property
    def elbow_yaw(self):
        """Message field 'elbow_yaw'."""
        return self._elbow_yaw

    @elbow_yaw.setter
    def elbow_yaw(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'elbow_yaw' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'elbow_yaw' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._elbow_yaw = value

    @builtins.property
    def wrist_pitch(self):
        """Message field 'wrist_pitch'."""
        return self._wrist_pitch

    @wrist_pitch.setter
    def wrist_pitch(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'wrist_pitch' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'wrist_pitch' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._wrist_pitch = value

    @builtins.property
    def wrist_roll(self):
        """Message field 'wrist_roll'."""
        return self._wrist_roll

    @wrist_roll.setter
    def wrist_roll(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'wrist_roll' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'wrist_roll' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._wrist_roll = value
