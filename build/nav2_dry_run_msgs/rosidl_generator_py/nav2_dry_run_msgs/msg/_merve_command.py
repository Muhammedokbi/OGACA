# generated from rosidl_generator_py/resource/_idl.py.em
# with input from nav2_dry_run_msgs:msg/MerveCommand.idl
# generated code does not contain a copyright notice

# This is being done at the module level and not on the instance level to avoid looking
# for the same variable multiple times on each instance. This variable is not supposed to
# change during runtime so it makes sense to only look for it once.
from os import getenv

ros_python_check_fields = getenv('ROS_PYTHON_CHECK_FIELDS', default='')


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_MerveCommand(type):
    """Metaclass of message 'MerveCommand'."""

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
            module = import_type_support('nav2_dry_run_msgs')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'nav2_dry_run_msgs.msg.MerveCommand')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__merve_command
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__merve_command
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__merve_command
            cls._TYPE_SUPPORT = module.type_support_msg__msg__merve_command
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__merve_command

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class MerveCommand(metaclass=Metaclass_MerveCommand):
    """Message class 'MerveCommand'."""

    __slots__ = [
        '_header',
        '_state',
        '_has_command',
        '_ackermann_valid',
        '_direction',
        '_speed_mps',
        '_steering_direction',
        '_steering_angle_deg',
        '_yaw_direction',
        '_yaw_rate_deg_s',
        '_turn_radius_m',
        '_linear_x_mps',
        '_angular_z_radps',
        '_summary',
        '_check_fields',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'state': 'string',
        'has_command': 'boolean',
        'ackermann_valid': 'boolean',
        'direction': 'string',
        'speed_mps': 'double',
        'steering_direction': 'string',
        'steering_angle_deg': 'double',
        'yaw_direction': 'string',
        'yaw_rate_deg_s': 'double',
        'turn_radius_m': 'double',
        'linear_x_mps': 'double',
        'angular_z_radps': 'double',
        'summary': 'string',
    }

    # This attribute is used to store an rosidl_parser.definition variable
    # related to the data type of each of the components the message.
    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.BasicType('double'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
    )

    def __init__(self, **kwargs):
        if 'check_fields' in kwargs:
            self._check_fields = kwargs['check_fields']
        else:
            self._check_fields = ros_python_check_fields == '1'
        if self._check_fields:
            assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
                'Invalid arguments passed to constructor: %s' % \
                ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.state = kwargs.get('state', str())
        self.has_command = kwargs.get('has_command', bool())
        self.ackermann_valid = kwargs.get('ackermann_valid', bool())
        self.direction = kwargs.get('direction', str())
        self.speed_mps = kwargs.get('speed_mps', float())
        self.steering_direction = kwargs.get('steering_direction', str())
        self.steering_angle_deg = kwargs.get('steering_angle_deg', float())
        self.yaw_direction = kwargs.get('yaw_direction', str())
        self.yaw_rate_deg_s = kwargs.get('yaw_rate_deg_s', float())
        self.turn_radius_m = kwargs.get('turn_radius_m', float())
        self.linear_x_mps = kwargs.get('linear_x_mps', float())
        self.angular_z_radps = kwargs.get('angular_z_radps', float())
        self.summary = kwargs.get('summary', str())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.get_fields_and_field_types().keys(), self.SLOT_TYPES):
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
                    if self._check_fields:
                        assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.header != other.header:
            return False
        if self.state != other.state:
            return False
        if self.has_command != other.has_command:
            return False
        if self.ackermann_valid != other.ackermann_valid:
            return False
        if self.direction != other.direction:
            return False
        if self.speed_mps != other.speed_mps:
            return False
        if self.steering_direction != other.steering_direction:
            return False
        if self.steering_angle_deg != other.steering_angle_deg:
            return False
        if self.yaw_direction != other.yaw_direction:
            return False
        if self.yaw_rate_deg_s != other.yaw_rate_deg_s:
            return False
        if self.turn_radius_m != other.turn_radius_m:
            return False
        if self.linear_x_mps != other.linear_x_mps:
            return False
        if self.angular_z_radps != other.angular_z_radps:
            return False
        if self.summary != other.summary:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def header(self):
        """Message field 'header'."""
        return self._header

    @header.setter
    def header(self, value):
        if self._check_fields:
            from std_msgs.msg import Header
            assert \
                isinstance(value, Header), \
                "The 'header' field must be a sub message of type 'Header'"
        self._header = value

    @builtins.property
    def state(self):
        """Message field 'state'."""
        return self._state

    @state.setter
    def state(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'state' field must be of type 'str'"
        self._state = value

    @builtins.property
    def has_command(self):
        """Message field 'has_command'."""
        return self._has_command

    @has_command.setter
    def has_command(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'has_command' field must be of type 'bool'"
        self._has_command = value

    @builtins.property
    def ackermann_valid(self):
        """Message field 'ackermann_valid'."""
        return self._ackermann_valid

    @ackermann_valid.setter
    def ackermann_valid(self, value):
        if self._check_fields:
            assert \
                isinstance(value, bool), \
                "The 'ackermann_valid' field must be of type 'bool'"
        self._ackermann_valid = value

    @builtins.property
    def direction(self):
        """Message field 'direction'."""
        return self._direction

    @direction.setter
    def direction(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'direction' field must be of type 'str'"
        self._direction = value

    @builtins.property
    def speed_mps(self):
        """Message field 'speed_mps'."""
        return self._speed_mps

    @speed_mps.setter
    def speed_mps(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'speed_mps' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'speed_mps' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._speed_mps = value

    @builtins.property
    def steering_direction(self):
        """Message field 'steering_direction'."""
        return self._steering_direction

    @steering_direction.setter
    def steering_direction(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'steering_direction' field must be of type 'str'"
        self._steering_direction = value

    @builtins.property
    def steering_angle_deg(self):
        """Message field 'steering_angle_deg'."""
        return self._steering_angle_deg

    @steering_angle_deg.setter
    def steering_angle_deg(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'steering_angle_deg' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'steering_angle_deg' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._steering_angle_deg = value

    @builtins.property
    def yaw_direction(self):
        """Message field 'yaw_direction'."""
        return self._yaw_direction

    @yaw_direction.setter
    def yaw_direction(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'yaw_direction' field must be of type 'str'"
        self._yaw_direction = value

    @builtins.property
    def yaw_rate_deg_s(self):
        """Message field 'yaw_rate_deg_s'."""
        return self._yaw_rate_deg_s

    @yaw_rate_deg_s.setter
    def yaw_rate_deg_s(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'yaw_rate_deg_s' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'yaw_rate_deg_s' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._yaw_rate_deg_s = value

    @builtins.property
    def turn_radius_m(self):
        """Message field 'turn_radius_m'."""
        return self._turn_radius_m

    @turn_radius_m.setter
    def turn_radius_m(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'turn_radius_m' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'turn_radius_m' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._turn_radius_m = value

    @builtins.property
    def linear_x_mps(self):
        """Message field 'linear_x_mps'."""
        return self._linear_x_mps

    @linear_x_mps.setter
    def linear_x_mps(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'linear_x_mps' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'linear_x_mps' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._linear_x_mps = value

    @builtins.property
    def angular_z_radps(self):
        """Message field 'angular_z_radps'."""
        return self._angular_z_radps

    @angular_z_radps.setter
    def angular_z_radps(self, value):
        if self._check_fields:
            assert \
                isinstance(value, float), \
                "The 'angular_z_radps' field must be of type 'float'"
            assert not (value < -1.7976931348623157e+308 or value > 1.7976931348623157e+308) or math.isinf(value), \
                "The 'angular_z_radps' field must be a double in [-1.7976931348623157e+308, 1.7976931348623157e+308]"
        self._angular_z_radps = value

    @builtins.property
    def summary(self):
        """Message field 'summary'."""
        return self._summary

    @summary.setter
    def summary(self, value):
        if self._check_fields:
            assert \
                isinstance(value, str), \
                "The 'summary' field must be of type 'str'"
        self._summary = value
