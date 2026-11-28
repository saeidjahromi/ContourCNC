"""Manual moves use the same grblHAL planner and travel checks as a file."""
from .planner import PlanError,WORDS,normalize,plan


def command_source(command,feed):
    code,_=normalize(command)
    if not code.strip():raise PlanError('Enter a movement command, for example G0 X100 Y50')
    if len(code.splitlines())>8:raise PlanError('Use a G-code file for more than eight command lines')
    if any(key in 'MTSH' for key,_ in WORDS.findall(code)):
        raise PlanError('Manual commands control movement. Use the spindle controls and Tool settings for spindle or tool changes.')
    return f'G21G90G17G94G49\nF{feed:g}\n'+command+'\n'


def plan_command(command,config,initial,offset,feed,*,stop_event=None):
    return plan(command_source(command,feed),config,initial,offset,100,stop_event=stop_event,planning_timeout=20)
