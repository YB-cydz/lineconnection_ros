# generated from rosidl_generator_py/resource/_idl.py.em
# with input from msgs:msg/BodyJoints.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_BodyJoints(type):
    """Metaclass of message 'BodyJoints'."""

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
                'msgs.msg.BodyJoints')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__body_joints
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__body_joints
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__body_joints
            cls._TYPE_SUPPORT = module.type_support_msg__msg__body_joints
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__body_joints

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class BodyJoints(metaclass=Metaclass_BodyJoints):
    """Message class 'BodyJoints'."""

    __slots__ = [
        '_first_leg_pitch',
        '_second_leg_pitch',
        '_waist_pitch',
        '_waist_yaw',
        '_head_yaw',
        '_head_pitch',
        '_head_roll',
    ]

    _fields_and_field_types = {
        'first_leg_pitch': 'float',
        'second_leg_pitch': 'float',
        'waist_pitch': 'float',
        'waist_yaw': 'float',
        'head_yaw': 'float',
        'head_pitch': 'float',
        'head_roll': 'float',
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
        self.first_leg_pitch = kwargs.get('first_leg_pitch', float())
        self.second_leg_pitch = kwargs.get('second_leg_pitch', float())
        self.waist_pitch = kwargs.get('waist_pitch', float())
        self.waist_yaw = kwargs.get('waist_yaw', float())
        self.head_yaw = kwargs.get('head_yaw', float())
        self.head_pitch = kwargs.get('head_pitch', float())
        self.head_roll = kwargs.get('head_roll', float())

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
        if self.first_leg_pitch != other.first_leg_pitch:
            return False
        if self.second_leg_pitch != other.second_leg_pitch:
            return False
        if self.waist_pitch != other.waist_pitch:
            return False
        if self.waist_yaw != other.waist_yaw:
            return False
        if self.head_yaw != other.head_yaw:
            return False
        if self.head_pitch != other.head_pitch:
            return False
        if self.head_roll != other.head_roll:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def first_leg_pitch(self):
        """Message field 'first_leg_pitch'."""
        return self._first_leg_pitch

    @first_leg_pitch.setter
    def first_leg_pitch(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'first_leg_pitch' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'first_leg_pitch' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._first_leg_pitch = value

    @builtins.property
    def second_leg_pitch(self):
        """Message field 'second_leg_pitch'."""
        return self._second_leg_pitch

    @second_leg_pitch.setter
    def second_leg_pitch(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'second_leg_pitch' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'second_leg_pitch' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._second_leg_pitch = value

    @builtins.property
    def waist_pitch(self):
        """Message field 'waist_pitch'."""
        return self._waist_pitch

    @waist_pitch.setter
    def waist_pitch(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'waist_pitch' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'waist_pitch' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._waist_pitch = value

    @builtins.property
    def waist_yaw(self):
        """Message field 'waist_yaw'."""
        return self._waist_yaw

    @waist_yaw.setter
    def waist_yaw(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'waist_yaw' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'waist_yaw' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._waist_yaw = value

    @builtins.property
    def head_yaw(self):
        """Message field 'head_yaw'."""
        return self._head_yaw

    @head_yaw.setter
    def head_yaw(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'head_yaw' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'head_yaw' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._head_yaw = value

    @builtins.property
    def head_pitch(self):
        """Message field 'head_pitch'."""
        return self._head_pitch

    @head_pitch.setter
    def head_pitch(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'head_pitch' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'head_pitch' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._head_pitch = value

    @builtins.property
    def head_roll(self):
        """Message field 'head_roll'."""
        return self._head_roll

    @head_roll.setter
    def head_roll(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'head_roll' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'head_roll' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._head_roll = value
