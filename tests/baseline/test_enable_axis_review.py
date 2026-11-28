"""Axis-count review diagnostics, with fake/native mock transports only."""
from dataclasses import replace
import pytest

from contourcnc.enable_control import ConfigurationReviewRequired
from contourcnc.pokeys import PoKeysError
from test_enable_control import prepared,perform
from test_enable_projection import native,expectation,perform as native_perform


@pytest.mark.parametrize('axes',[3,6])
def test_valid_changed_axis_count_requires_review_without_writes(prepared,axes):
    backend,transport,expected,stop=prepared
    transport.axes=axes
    before=transport.positions.copy()
    with pytest.raises(ConfigurationReviewRequired,match='^Controller configuration needs review before Enable:') as failure:
        perform(prepared)
    assert f'controller reports {axes} configured axis slots' in str(failure.value)
    assert 'saved review expects 8' in str(failure.value)
    assert 'Open Motor settings and Save' in str(failure.value)
    assert transport.positions==before
    assert all(call[0]=='status' for call in transport.calls)
    assert not backend.armed and not backend.faulted


@pytest.mark.parametrize('axes',[None,'8',8.0,True,0,2,9])
def test_malformed_or_unsupported_axis_count_is_distinct(prepared,axes):
    backend,transport,expected,stop=prepared
    transport.axes=axes
    with pytest.raises(PoKeysError,match='invalid configured-axis count') as failure:
        perform(prepared)
    assert not isinstance(failure.value,ConfigurationReviewRequired)
    assert all(call[0]=='status' for call in transport.calls)


@pytest.mark.parametrize('positions',[
    None,{},'not counters',[0]*3,[0]*7,[0]*9,
    [0,0,0,0,0,0,0,True],[0,0,0,0,0,0,0,1.5],
    [0,0,0,0,0,0,0,0x80000000],[0,0,0,0,0,0,0,-0x80000001],
])
def test_invalid_counters_are_not_misclassified_as_review(prepared,monkeypatch,positions):
    backend,transport,expected,stop=prepared
    original=transport.status
    monkeypatch.setattr(transport,'status',lambda:{**original(),'axes':6,'positions':positions})
    with pytest.raises(PoKeysError,match='invalid position counters') as failure:
        perform(prepared)
    assert not isinstance(failure.value,ConfigurationReviewRequired)
    assert all(call[0]=='status' for call in transport.calls)


def test_slot_change_after_preparation_is_not_a_read_only_review_rejection(prepared):
    backend,transport,expected,stop=prepared
    def change_on_next_status():
        transport.hooks['status']=lambda:setattr(transport,'axes',6)
    transport.hooks['prepare']=change_on_next_status
    with pytest.raises(PoKeysError,match='axis slot count changed during preparation') as failure:
        perform(prepared)
    assert not isinstance(failure.value,ConfigurationReviewRequired)
    assert any(call[0]=='disarm' for call in transport.calls)
    assert not any(call[0]=='arm' for call in transport.calls)


@pytest.mark.parametrize('axes',[3,6])
def test_native_changed_slots_enable_only_after_explicit_fresh_review(native,axes):
    backend,sdk=native
    fresh=backend.configuration()
    approved=backend.prepare_configuration(expectation(fresh,spindle=True))
    previous=expectation(approved)
    sdk.pkm_axes(axes)
    before=backend.status()['positions']
    writes=sdk.pkm_writes()
    with pytest.raises(ConfigurationReviewRequired,match=f'controller reports {axes}'):
        native_perform(backend,previous,before[:3])
    assert sdk.pkm_writes()==writes and sdk.pkm_submits()==0
    assert not backend.armed
    current=backend.configuration()
    reviewed=expectation(current)  # Test explicitly approves this new exact snapshot.
    result=native_perform(backend,reviewed,before[:3])
    assert result['axes']==axes and result['positions']==before and len(before)==8
    assert result['positions'][7]==456 and result['axis_enabled_mask']==7
    assert backend.commissioning==reviewed and not reviewed.spindle_verified
    assert sdk.pkm_max_enable_mask()==7 and sdk.pkm_submits()==0


def test_new_slot_count_with_old_fingerprint_does_not_bypass_review(native):
    backend,sdk=native
    fresh=backend.configuration()
    approved=backend.prepare_configuration(expectation(fresh,spindle=True))
    previous=expectation(approved)
    sdk.pkm_axes(6)
    before=backend.status()['positions']; writes=sdk.pkm_writes()
    with pytest.raises(ConfigurationReviewRequired):
        native_perform(backend,replace(previous,axes=6),before[:3])
    assert sdk.pkm_writes()==writes and sdk.pkm_submits()==0 and not backend.armed
