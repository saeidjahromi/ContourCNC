"""Session positioning before Home; no persistent or controller settings writes."""
import copy

def jogging_config(config,position,homed_axes):
    result=copy.deepcopy(config)
    for axis in range(3):
        if not homed_axes[axis] or not config.soft_limits_enabled:
            # Before Home there is no absolute travel reference. Retain a
            # finite one-gesture target; release/lease deceleration is unchanged.
            travel=config.maximum[axis]-config.minimum[axis]
            result.minimum[axis]=max(-2147483000/config.steps_per_mm[axis],position[axis]-travel)
            result.maximum[axis]=min(2147483000/config.steps_per_mm[axis],position[axis]+travel)
    result.validate()
    return result

def home_in_place(coords,config,counts,axes):
    if len(counts)!=8 or any(type(v) is not int for v in counts):
        raise ValueError('Home requires fresh controller position counters')
    for axis in axes:
        if axis not in (0,1,2): raise ValueError('Choose X, Y or Z')
        if not config.minimum[axis]<=0<=config.maximum[axis]:
            raise ValueError('Machine zero must lie inside the configured travel')
    for axis in axes:
        coords.reference[axis]=counts[axis]/config.steps_per_mm[axis]
        coords.machine[axis]=0.
        coords.homed_axes[axis]=True
    coords.referenced=all(coords.homed_axes)
