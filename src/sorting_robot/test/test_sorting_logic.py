# Copyright 2024, All rights reserved.
#
# Licensed under the Apache License, Version 2.0

"""Unit tests for FSM state transitions."""

import pytest

from sorting_robot.control.sorting_logic_node import State


class TestFSMStates:
    """Tests for FSM state definitions."""

    def test_state_values(self) -> None:
        """Test that state values match SortingState message constants."""
        assert State.IDLE == 0
        assert State.WAITING_FOR_PRODUCT == 1
        assert State.CLASSIFYING == 2
        assert State.PICKING == 3
        assert State.PLACING == 4
        assert State.RETURNING_HOME == 5
        assert State.ERROR == 6

    def test_state_names(self) -> None:
        """Test that state names are accessible."""
        assert State(0).name == 'IDLE'
        assert State(2).name == 'CLASSIFYING'
        assert State(6).name == 'ERROR'

    def test_all_states_defined(self) -> None:
        """Test that all expected states exist."""
        expected = {
            'IDLE', 'WAITING_FOR_PRODUCT', 'CLASSIFYING',
            'PICKING', 'PLACING', 'RETURNING_HOME', 'ERROR',
        }
        actual = {s.name for s in State}
        assert actual == expected
