"""Held keyboard directions and bounded vector targets; grblHAL owns motion."""
import hashlib, math, time, uuid
from PySide6 import QtCore as C, QtWidgets as W
from .execution import JogControl
from .model import data_directory
from .planner import MotionPlan, PlanError, config_signature, program_input


def jog_target(config,initial,axis,sign,feed):
    """Make a single straight target at the inward-rounded soft limit.

    Unlike file previews this does not generate the entire travel beforehand.
    The existing live grblHAL engine plans acceleration and release deceleration;
    the execution layer validates every emitted slot before transmission.
    """
    config.validate()
    if axis not in (0,1,2) or sign not in (-1,1): raise PlanError('Invalid jog direction')
    if not config.enabled_axes[axis]: raise PlanError(f'{"XYZ"[axis]} motor is disabled in Motor settings')
    if len(initial)!=3 or any(not math.isfinite(v) for v in initial): raise PlanError('Invalid jog position')
    if isinstance(feed,bool) or not math.isfinite(feed) or feed<=0: raise PlanError('Invalid jog feed')
    start=tuple(round(initial[i]*config.steps_per_mm[i])/config.steps_per_mm[i] for i in range(3))
    if any(not config.minimum[i]<=start[i]<=config.maximum[i] for i in range(3)):
        raise PlanError('Jog start is outside the machine soft limits; review the reference')
    steps=config.steps_per_mm[axis]
    boundary=config.maximum[axis] if sign>0 else config.minimum[axis]
    target_count=math.floor(boundary*steps) if sign>0 else math.ceil(boundary*steps)
    end=list(start); end[axis]=target_count/steps
    if sign*(end[axis]-start[axis])<.5/steps: raise PlanError(f'{"XYZ"[axis]} soft limit reached')
    feed=min(feed,config.max_feed[axis])
    source=f'G21 G90 G17 G94 G49\nM5\nG1 {"XYZ"[axis]}{end[axis]:.9f} F{feed:.6f}\nM5\n'
    prepared,_=program_input(source,(0.,0.,0.),tool_lengths=config.tool_lengths)
    # No preview file is created or read for this generated, single-axis move.
    path=data_directory()/'plans'/('jog-'+uuid.uuid4().hex+'.ctplan')
    return MotionPlan(path,0,start,tuple(end),[start,tuple(end)],[0,0],
        tuple(min(a,b) for a,b in zip(start,end)),tuple(max(a,b) for a,b in zip(start,end)),
        hashlib.sha256(source.encode()).hexdigest(),(0.,0.,0.),100,False,source,
        config_signature=config_signature(config),prepared_code=prepared)


def vector_jog_target(config,initial,directions,feed):
    """Equal-component diagonal at the requested path feed, ending at first limit."""
    if len(directions)!=3 or any(type(v) is not int or v not in (-1,0,1) for v in directions):
        raise PlanError('Invalid jog directions')
    active=[a for a,v in enumerate(directions) if v]
    if not active:raise PlanError('No jog direction selected')
    if len(active)==1:return jog_target(config,initial,active[0],directions[active[0]],feed)
    # Reuse all single-axis checks and inward rounding, without changing offsets.
    targets=[jog_target(config,initial,a,directions[a],feed) for a in active]
    start=targets[0].start
    distance=min(abs(target.end[a]-start[a]) for a,target in zip(active,targets))
    end=list(start)
    for a in active:
        steps=math.floor(distance*config.steps_per_mm[a]+1e-8)
        if steps<1:raise PlanError(f'{"XYZ"[a]} soft limit reached')
        end[a]+=directions[a]*steps/config.steps_per_mm[a]
    length=math.dist(start,end)
    feed=min(feed,*(config.max_feed[a]*length/abs(end[a]-start[a]) for a in active))
    source='G21 G90 G17 G94 G49\nM5\nG1 '+ ' '.join(f'{"XYZ"[a]}{end[a]:.9f}' for a in active)+f' F{feed:.6f}\nM5\n'
    prepared,_=program_input(source,(0.,0.,0.),tool_lengths=config.tool_lengths)
    return MotionPlan(targets[0].path,0,start,tuple(end),[start,tuple(end)],[0,0],
        tuple(min(a,b) for a,b in zip(start,end)),tuple(max(a,b) for a,b in zip(start,end)),
        hashlib.sha256(source.encode()).hexdigest(),(0.,0.,0.),100,False,source,
        config_signature=config_signature(config),prepared_code=prepared)


class KeyboardJogger(C.QObject):
    KEYS={C.Qt.Key_Left:(0,-1),C.Qt.Key_Right:(0,1),C.Qt.Key_Down:(1,-1),
          C.Qt.Key_Up:(1,1),C.Qt.Key_PageDown:(2,-1),C.Qt.Key_PageUp:(2,1)}

    def __init__(self,window,toggle,can_start,start,stop,start_vector=None):
        super().__init__(window)
        self.window=window; self.toggle=toggle; self.can_start=can_start; self.start=start; self.stop=stop
        self.control=None; self.key=None; self.down=set()
        self.start_vector=start_vector; self.direction=None; self.pending=None; self.transition=False
        self.last_heartbeat=time.monotonic()
        self.app=W.QApplication.instance(); self.app.installEventFilter(self)
        self.app.focusChanged.connect(self.focus_changed)
        self.timer=C.QTimer(self); self.timer.setInterval(40); self.timer.timeout.connect(self.heartbeat); self.timer.start()
        toggle.toggled.connect(self.toggled)

    def toggled(self,on):
        if not on: self.release()
        else: self.window.setFocus(C.Qt.OtherFocusReason)

    def context_ready(self):
        return (self.toggle.isChecked() and self.window.isActiveWindow()
                and self.app.activeModalWidget() is None and self.app.activePopupWidget() is None)

    def editing(self,widget):
        return isinstance(widget,(W.QLineEdit,W.QAbstractSpinBox,W.QComboBox,W.QTextEdit,
                                  W.QPlainTextEdit,W.QAbstractItemView))

    def focus_changed(self,old,new):
        if (self.control is not None or self.pending is not None or self.down) and (self.editing(new) or new is None or new.window() is not self.window): self.release()

    def release(self):
        if self.control is not None: self.control.release()
        self.key=None; self.down.clear(); self.pending=None; self.transition=False

    def reset(self):
        self.release(); self.toggle.setChecked(False)

    def heartbeat(self):
        now=time.monotonic();expired=now-self.last_heartbeat>=.25;self.last_heartbeat=now
        if expired:self.release();return
        if not self.context_ready() or self.editing(self.app.focusWidget()):self.release();return
        if self.control is None:
            if self.pending is not None and self.can_start():
                direction=self.directions();self.pending=None
                if any(direction):self.begin(direction)
            return
        if self.control.released:
            if not self.transition:self.release()
        elif self.key is None:self.release()
        else:self.control.keep_alive()

    def directions(self):
        values=[0,0,0]
        for key in self.down:
            axis,sign=self.KEYS[key];values[axis]+=sign
        return tuple(values)

    def changed(self):
        direction=self.directions()
        if self.control is not None:
            if self.transition or direction!=self.direction:
                # Finish planned deceleration before replacing the vector. No
                # unfinished pulse queue or guessed endpoint is ever reused.
                self.control.release();self.pending=direction if any(direction) else None
                self.transition=True
        else:
            # Releases in the idle handoff gap replace/cancel the pending
            # vector too. Never replay a direction that is no longer held.
            waiting=self.pending is not None
            self.pending=direction if waiting and any(direction) else None
            if any(direction) and self.can_start():self.pending=None;self.begin(direction)

    def begin(self,direction):
        # can_start gates this on an explicitly enabled idle window. The start
        # callback clears an earlier Stop for this new gesture, as mouse jogs do.
        if not self.down:return
        control=JogControl(self.window.stop_event)
        self.control=control;self.direction=direction;self.transition=False
        self.key=next(iter(self.down),None)
        if self.start_vector:started=self.start_vector(direction,control)
        else:
            axis=next(a for a,v in enumerate(direction) if v)
            started=self.start(axis,direction[axis],control)
        if not started:self.release();self.finished(control)

    def eventFilter(self,watched,event):
        kind=event.type()
        if kind==C.QEvent.ApplicationDeactivate or (kind in (C.QEvent.WindowDeactivate,C.QEvent.WindowBlocked,C.QEvent.Close) and watched is self.window):
            self.release(); self.down.clear()
        if kind not in (C.QEvent.KeyPress,C.QEvent.KeyRelease): return False
        key=event.key()
        if key==C.Qt.Key_Escape and kind==C.QEvent.KeyPress and (self.control is not None or self.pending is not None or self.down) and self.context_ready():
            self.release(); self.stop(); return True
        if key not in self.KEYS: return False
        if kind==C.QEvent.KeyRelease:
            if event.isAutoRepeat(): return self.toggle.isChecked() and self.context_ready()
            owned=key in self.down; self.down.discard(key)
            if owned and self.start_vector:self.changed()
            elif key==self.key:self.release()
            return owned
        if not self.context_ready() or self.editing(watched) or self.editing(self.app.focusWidget()): return False
        if event.isAutoRepeat() or key in self.down: return True
        if event.modifiers()!=C.Qt.NoModifier:return True
        self.down.add(key)
        if self.start_vector:self.changed();return True
        if self.control is not None or not self.can_start():return True
        self.begin(self.directions())
        return True

    def finished(self,control):
        if self.control is control:
            fresh=time.monotonic()-self.last_heartbeat<.25
            pending=self.pending if self.transition and fresh and control.phase=='Complete' and not control.stop.is_set() else None
            if not fresh:self.down.clear()
            self.control=None;self.key=None;self.direction=None;self.transition=False;self.pending=pending

    def close(self):
        self.reset(); self.timer.stop(); self.app.removeEventFilter(self)
        self.app.focusChanged.disconnect(self.focus_changed)
