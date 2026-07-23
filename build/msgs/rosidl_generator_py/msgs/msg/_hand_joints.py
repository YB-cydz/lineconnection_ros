# generated from rosidl_generator_py/resource/_idl.py.em
# with input from msgs:msg/HandJoints.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_HandJoints(type):
    """Metaclass of message 'HandJoints'."""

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
                'msgs.msg.HandJoints')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__hand_joints
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__hand_joints
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__hand_joints
            cls._TYPE_SUPPORT = module.type_support_msg__msg__hand_joints
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__hand_joints

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class HandJoints(metaclass=Metaclass_HandJoints):
    """Message class 'HandJoints'."""

    __slots__ = [
        '_thumb_1',
        '_thumb_2',
        '_thumb_3',
        '_thumb_4',
        '_index_1',
        '_index_2',
        '_middle_1',
        '_middle_2',
        '_ring_1',
        '_ring_2',
        '_little_1',
        '_little_2',
    ]

    _fields_and_field_types = {
        'thumb_1': 'float',
        'thumb_2': 'float',
        'thumb_3': 'float',
        'thumb_4': 'float',
        'index_1': 'float',
        'index_2': 'float',
        'middle_1': 'float',
        'middle_2': 'float',
        'ring_1': 'float',
        'ring_2': 'float',
        'little_1': 'float',
        'little_2': 'float',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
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
        self.thumb_1 = kwargs.get('thumb_1', float())
        self.thumb_2 = kwargs.get('thumb_2', float())
        self.thumb_3 = kwargs.get('thumb_3', float())
        self.thumb_4 = kwargs.get('thumb_4', float())
        self.index_1 = kwargs.get('index_1', float())
        self.index_2 = kwargs.get('index_2', float())
        self.middle_1 = kwargs.get('middle_1', float())
        self.middle_2 = kwargs.get('middle_2', float())
        self.ring_1 = kwargs.get('ring_1', float())
        self.ring_2 = kwargs.get('ring_2', float())
        self.little_1 = kwargs.get('little_1', float())
        self.little_2 = kwargs.get('little_2', float())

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
        if self.thumb_1 != other.thumb_1:
            return False
        if self.thumb_2 != other.thumb_2:
            return False
        if self.thumb_3 != other.thumb_3:
            return False
        if self.thumb_4 != other.thumb_4:
            return False
        if self.index_1 != other.index_1:
            return False
        if self.index_2 != other.index_2:
            return False
        if self.middle_1 != other.middle_1:
            return False
        if self.middle_2 != other.middle_2:
            return False
        if self.ring_1 != other.ring_1:
            return False
        if self.ring_2 != other.ring_2:
            return False
        if self.little_1 != other.little_1:
            return False
        if self.little_2 != other.little_2:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def thumb_1(self):
        """Message field 'thumb_1'."""
        return self._thumb_1

    @thumb_1.setter
    def thumb_1(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'thumb_1' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'thumb_1' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._thumb_1 = value

    @builtins.property
    def thumb_2(self):
        """Message field 'thumb_2'."""
        return self._thumb_2

    @thumb_2.setter
    def thumb_2(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'thumb_2' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'thumb_2' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._thumb_2 = value

    @builtins.property
    def thumb_3(self):
        """Message field 'thumb_3'."""
        return self._thumb_3

    @thumb_3.setter
    def thumb_3(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'thumb_3' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'thumb_3' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._thumb_3 = value

    @builtins.property
    def thumb_4(self):
        """Message field 'thumb_4'."""
        return self._thumb_4

    @thumb_4.setter
    def thumb_4(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'thumb_4' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'thumb_4' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._thumb_4 = value

    @builtins.property
    def index_1(self):
        """Message field 'index_1'."""
        return self._index_1

    @index_1.setter
    def index_1(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'index_1' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'index_1' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._index_1 = value

    @builtins.property
    def index_2(self):
        """Message field 'index_2'."""
        return self._index_2

    @index_2.setter
    def index_2(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'index_2' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'index_2' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._index_2 = value

    @builtins.property
    def middle_1(self):
        """Message field 'middle_1'."""
        return self._middle_1

    @middle_1.setter
    def middle_1(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'middle_1' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'middle_1' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._middle_1 = value

    @builtins.property
    def middle_2(self):
        """Message field 'middle_2'."""
        return self._middle_2

    @middle_2.setter
    def middle_2(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'middle_2' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'middle_2' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._middle_2 = value

    @builtins.property
    def ring_1(self):
        """Message field 'ring_1'."""
        return self._ring_1

    @ring_1.setter
    def ring_1(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'ring_1' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'ring_1' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._ring_1 = value

    @builtins.property
    def ring_2(self):
        """Message field 'ring_2'."""
        return self._ring_2

    @ring_2.setter
    def ring_2(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'ring_2' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'ring_2' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._ring_2 = value

    @builtins.property
    def little_1(self):
        """Message field 'little_1'."""
        return self._little_1

    @little_1.setter
    def little_1(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'little_1' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'little_1' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._little_1 = value

    @builtins.property
    def little_2(self):
        """Message field 'little_2'."""
        return self._little_2

    @little_2.setter
    def little_2(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'little_2' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'little_2' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._little_2 = value
